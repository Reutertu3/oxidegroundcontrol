use std::time::{Duration, Instant};

use eframe::egui::{self, Align2, Color32, Pos2, RichText, Sense, Shape, Stroke, Vec2};

use super::theme::{self, Icon};
use super::units;
use super::{Action, App};
use crate::manager::{VehicleCmd, VehicleCtx};
use crate::vehicle::{Message, Vehicle};
use mavlink::dialects::ardupilotmega::MavCmd;
use serde::{Deserialize, Serialize};

/// How long the newest message stays in a hidden messages card.
const MESSAGE_TTL: Duration = Duration::from_secs(20);
const MESSAGES_WIDTH: f32 = 460.0;
const MESSAGES_HEIGHT: f32 = 180.0;
/// The expanded message list takes this part of the window height.
const MESSAGES_EXPANDED: f32 = 0.6;
const VIDEO_WIDTH: f32 = 320.0;
const INSTRUMENT_WIDTH: f32 = 232.0;
const COMMAND_WIDTH: f32 = 240.0;
/// The camera and gimbal controls in the Fly view.
pub(super) struct Camera {
    collapsed: bool,
    recording: bool,
    pitch: f32,
    yaw: f32,
}

impl Default for Camera {
    fn default() -> Self {
        Self {
            collapsed: true,
            recording: false,
            pitch: 0.0,
            yaw: 0.0,
        }
    }
}

/// How the attitude instrument looks. The right-click menu on the instrument changes it.
#[derive(Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Instruments {
    pub large: bool,
    pub compass: CompassPlace,
    pub roll_scale: bool,
    pub pitch_numbers: bool,
    /// Move between the attitude messages (refer to `ShownAttitude`).
    pub smooth: bool,
}

/// The time constant of the drawn attitude. It hides the step when a message corrects the prediction.
const SMOOTHING: f32 = 0.1;
/// The longest time that the instruments move on with the last rates. A slow link sends ATTITUDE at 2 Hz.
const MAX_PREDICTION: f32 = 0.5;

/// The attitude as drawn. Between the messages it moves on with the rates of the last message, and it follows
/// the vehicle with a short lag. Thus the instruments move smoothly also on a slow link.
#[derive(Default)]
pub struct ShownAttitude {
    roll: f32,
    pitch: f32,
    heading: f32,
    at: Option<Instant>,
}

impl ShownAttitude {
    /// Moves towards the predicted vehicle attitude. Returns true while the drawn attitude still moves.
    fn follow(&mut self, v: &Vehicle, now: Instant) -> bool {
        let ahead = v.attitude_at.map_or(0.0, |t| {
            now.saturating_duration_since(t).as_secs_f32().min(MAX_PREDICTION)
        });
        let [roll, pitch, heading] = v.attitude_rates.map(|r| r * ahead);
        let roll = v.roll_deg + roll;
        let pitch = (v.pitch_deg + pitch).clamp(-90.0, 90.0);
        let heading = v.heading_deg + heading;
        // The first frame, or the first after a pause, starts at the vehicle attitude.
        let dt = self.at.map_or(f32::INFINITY, |t| (now - t).as_secs_f32());
        self.at = Some(now);
        let k = 1.0 - (-dt / SMOOTHING).exp();
        let turn = (heading - self.heading + 180.0).rem_euclid(360.0) - 180.0;
        let rest = [roll - self.roll, pitch - self.pitch, turn];
        self.roll += rest[0] * k;
        self.pitch += rest[1] * k;
        self.heading = (self.heading + turn * k).rem_euclid(360.0);
        let predicting = ahead < MAX_PREDICTION && v.attitude_rates.iter().any(|r| r.abs() > 0.1);
        predicting || rest.iter().any(|d| (d * (1.0 - k)).abs() > 0.05)
    }
}

impl Default for Instruments {
    fn default() -> Self {
        Self {
            large: false,
            compass: CompassPlace::Off,
            roll_scale: true,
            pitch_numbers: true,
            smooth: true,
        }
    }
}

#[derive(Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub enum CompassPlace {
    #[default]
    Off,
    Below,
    Beside,
}

const ATTITUDE_HEIGHT: f32 = 150.0;
const LARGE_WIDTH: f32 = 320.0;
const LARGE_HEIGHT: f32 = 220.0;
/// Roll scale marks in degrees, on each side of the top.
const ROLL_MARKS: [f32; 6] = [0.0, 10.0, 20.0, 30.0, 45.0, 60.0];

const SKY: Color32 = Color32::from_rgb(40, 110, 190);
const GROUND: Color32 = Color32::from_rgb(120, 85, 50);

impl App {
    pub(super) fn fly(&mut self, ctx: &egui::Context, s: &VehicleCtx) {
        let v = &s.vehicle;
        let top = theme::content_top(ctx);

        theme::card(ctx, "instruments", Align2::LEFT_TOP, [theme::EDGE, top], |ui| {
            let o = &mut self.instruments;
            let size = if o.large {
                Vec2::new(LARGE_WIDTH, LARGE_HEIGHT)
            } else {
                Vec2::new(INSTRUMENT_WIDTH, ATTITUDE_HEIGHT)
            };
            let width = match o.compass {
                CompassPlace::Beside => size.x + theme::SPACE_2 + size.y,
                _ => size.x,
            };
            ui.set_width(width);
            let menu = |r: egui::Response, o: &mut Instruments| {
                r.on_hover_text("Right-click to change the instrument")
                    .context_menu(|ui| instrument_menu(ui, o));
            };
            let a = &mut self.shown_attitude;
            if !o.smooth {
                *a = ShownAttitude::default();
                (a.roll, a.pitch, a.heading) = (v.roll_deg, v.pitch_deg, v.heading_deg);
            } else if a.follow(v, Instant::now()) {
                ui.ctx().request_repaint();
            }
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = theme::SPACE_2;
                menu(attitude_indicator(ui, a.roll, a.pitch, size, o), o);
                if o.compass == CompassPlace::Beside {
                    menu(compass(ui, a.heading, size.y), o);
                }
            });
            if o.compass == CompassPlace::Below {
                ui.add_space(theme::SPACE_2);
                ui.vertical_centered(|ui| menu(compass(ui, a.heading, size.x.min(LARGE_HEIGHT)), o));
            }
            ui.add_space(theme::SPACE_2);
            egui::Grid::new("readouts")
                .num_columns(2)
                .min_col_width((width - theme::SPACE_4) / 2.0)
                .spacing([theme::SPACE_4, theme::SPACE_3])
                .show(ui, |ui| {
                    theme::readout(ui, "Altitude", theme::big(units::distance(v.alt_rel_m, 1, false)));
                    theme::readout(ui, "Ground speed", theme::big(units::speed(v.ground_speed, false)));
                    ui.end_row();
                    theme::readout(ui, "Climb", theme::big(units::speed(v.climb_rate, true)));
                    theme::readout(ui, "Heading", theme::big(format!("{:03.0}°", v.heading_deg)));
                    ui.end_row();
                });
        });

        // The vehicle commands are MAVLink. A Betaflight board flies from its transmitter only.
        if v.firmware != crate::vehicle::Firmware::Betaflight {
            theme::card(ctx, "actions", Align2::RIGHT_TOP, [-theme::EDGE, top], |ui| {
                ui.set_width(COMMAND_WIDTH);
                let connected = v.connected();
                let arm = if v.armed { Action::Disarm } else { Action::Arm };
                ui.horizontal(|ui| {
                    ui.label("Takeoff alt").on_hover_text("Takeoff altitude");
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.add(units::distance_field(&mut self.takeoff_alt).range(1.0..=500.0));
                    });
                });
                ui.columns(2, |c| {
                    self.action_button(&mut c[0], arm, connected);
                    self.action_button(&mut c[1], Action::Takeoff, connected && v.armed);
                    self.action_button(&mut c[0], Action::Land, connected);
                    self.action_button(&mut c[1], Action::ReturnHome, connected);
                });
                self.action_button(ui, Action::StartMission, connected && !s.vehicle_mission.is_empty());
                ui.separator();
                self.camera_section(ui, v);
            });
        } else if let (false, Some(problems)) = (v.armed, &v.betaflight_arming) {
            // A Betaflight board arms from the transmitter: show why it does not.
            theme::card(ctx, "bf_arming", Align2::RIGHT_TOP, [-theme::EDGE, top], |ui| {
                ui.set_width(COMMAND_WIDTH);
                if problems.is_empty() {
                    ui.label(RichText::new("Ready to arm").color(theme::engaged()));
                } else {
                    ui.label(RichText::new("Not ready to arm").strong().color(theme::caution()));
                    for p in problems {
                        ui.label(p);
                    }
                }
            });
        }

        self.messages_card(ctx, v);
        self.video_card(ctx);
    }

    /// The vehicle messages. Hidden, the card keeps only its title and the newest message for a short time,
    /// so that a warning is never hidden.
    fn messages_card(&mut self, ctx: &egui::Context, v: &Vehicle) {
        if v.messages.is_empty() || self.messages_detached {
            return;
        }
        let collapsed = &mut self.messages_collapsed;
        let detached = &mut self.messages_detached;
        let expanded = &mut self.messages_expanded;
        let times = &mut self.message_times;
        let height = if *expanded {
            ctx.content_rect().height() * MESSAGES_EXPANDED
        } else {
            MESSAGES_HEIGHT
        };
        theme::card(
            ctx,
            "messages",
            Align2::LEFT_BOTTOM,
            [theme::EDGE, -theme::EDGE],
            |ui| {
                ui.set_width(MESSAGES_WIDTH);
                ui.horizontal(|ui| {
                    ui.label("Messages");
                    ui.label(theme::caption(v.messages.len().to_string()));
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.spacing_mut().item_spacing.x = theme::SPACE_1;
                        hide_button(ui, collapsed);
                        if !*collapsed {
                            let (icon, name) = if *expanded {
                                (Icon::Shrink, "Make the panel small")
                            } else {
                                (Icon::Expand, "Make the panel large")
                            };
                            if theme::icon_button(ui, icon, name).clicked() {
                                *expanded = !*expanded;
                            }
                            if theme::icon_button(ui, Icon::Detach, "Show the messages in their own window").clicked() {
                                *detached = true;
                            }
                            ui.toggle_value(times, "Time");
                        }
                    });
                });
                let times = *times;
                if *collapsed {
                    if let Some(m) = v.messages.back().filter(|m| m.at.elapsed() < MESSAGE_TTL) {
                        let fade = 1.0 - (m.at.elapsed().as_secs_f32() / MESSAGE_TTL.as_secs_f32()).powi(3);
                        message_label(ui, m, fade.max(0.2), times);
                        ui.ctx().request_repaint_after(Duration::from_millis(500));
                    }
                    return;
                }
                egui::ScrollArea::vertical()
                    .max_height(height)
                    // The card is anchored to the bottom edge and would otherwise keep the height of a short list.
                    .min_scrolled_height(height)
                    .stick_to_bottom(true)
                    .scroll_bar_visibility(egui::scroll_area::ScrollBarVisibility::AlwaysVisible)
                    .auto_shrink([false, true])
                    .show(ui, |ui| {
                        ui.spacing_mut().item_spacing.y = theme::SPACE_1;
                        for m in &v.messages {
                            message_label(ui, m, 1.0, times);
                        }
                    });
            },
        );
    }

    /// The messages in their own window of the system, in every view. Attach, or closing the window, puts them back
    /// into the panel.
    pub(super) fn messages_window(&mut self, ctx: &egui::Context, v: &Vehicle) {
        if !self.messages_detached {
            return;
        }
        let times = &mut self.message_times;
        let mut attach = false;
        let builder = egui::ViewportBuilder::default()
            .with_title("Messages - Oxide")
            .with_inner_size([640.0, 400.0])
            .with_min_inner_size([320.0, 160.0]);
        ctx.show_viewport_immediate(egui::ViewportId::from_hash_of("messages"), builder, |ctx, _| {
            attach = ctx.input(|i| i.viewport().close_requested());
            egui::CentralPanel::default().show(ctx, |ui| {
                ui.horizontal(|ui| {
                    ui.label("Messages");
                    ui.label(theme::caption(v.messages.len().to_string()));
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.spacing_mut().item_spacing.x = theme::SPACE_1;
                        if theme::icon_button(ui, Icon::Attach, "Back to the panel").clicked() {
                            attach = true;
                        }
                        ui.toggle_value(times, "Time");
                    });
                });
                let times = *times;
                egui::ScrollArea::vertical()
                    .stick_to_bottom(true)
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        ui.spacing_mut().item_spacing.y = theme::SPACE_1;
                        for m in &v.messages {
                            message_label(ui, m, 1.0, times);
                        }
                    });
            });
        });
        if attach {
            self.messages_detached = false;
        }
    }

    fn video_card(&mut self, ctx: &egui::Context) {
        if self.video_detached {
            return;
        }
        if self.video_maximized {
            return self.video_maximized(ctx);
        }
        let screen = ctx.content_rect();
        let width = if self.video_expanded && !self.video_collapsed {
            screen.width() * 0.6
        } else {
            VIDEO_WIDTH
        };
        let video = &mut self.video;
        let expanded = &mut self.video_expanded;
        let maximized = &mut self.video_maximized;
        let collapsed = &mut self.video_collapsed;
        let detached = &mut self.video_detached;
        let show_info = self.video_info;
        theme::card(ctx, "video", Align2::RIGHT_BOTTOM, [-theme::EDGE, -theme::EDGE], |ui| {
            ui.set_width(width);
            ui.horizontal(|ui| {
                ui.label("Video");
                start_stop_button(ui, video);
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.spacing_mut().item_spacing.x = theme::SPACE_1;
                    if *collapsed {
                        if theme::icon_button(ui, Icon::Restore, "Show the video").clicked() {
                            *collapsed = false;
                        }
                        return;
                    }
                    if theme::icon_button(ui, Icon::Maximize, "Fill the window with the video").clicked() {
                        *maximized = true;
                    }
                    if theme::icon_button(ui, Icon::Minimize, "Keep only the title of this panel").clicked() {
                        *collapsed = true;
                    }
                    let (icon, name) = if *expanded {
                        (Icon::Shrink, "Make the panel small")
                    } else {
                        (Icon::Expand, "Make the panel large")
                    };
                    if theme::icon_button(ui, icon, name).clicked() {
                        *expanded = !*expanded;
                    }
                    if theme::icon_button(ui, Icon::Detach, "Show the video in its own window").clicked() {
                        *detached = true;
                    }
                });
            });
            if *collapsed {
                return;
            }
            if let Some(texture) = video.texture(ui.ctx(), width) {
                let size = texture.size_vec2();
                let height = width * size.y / size.x.max(1.0);
                ui.add(
                    egui::Image::new(texture)
                        .fit_to_exact_size(Vec2::new(width, height))
                        .corner_radius(theme::RADIUS_CONTROL),
                );
            } else {
                let (rect, _) = ui.allocate_exact_size(Vec2::new(width, width * 9.0 / 16.0), Sense::hover());
                let fill = ui.visuals().extreme_bg_color;
                ui.painter().rect_filled(rect, theme::RADIUS_CONTROL, fill);
                video_placeholder(ui, rect, video);
            }
            if show_info && video.info.any() {
                video_info(ui, video);
            }
        });
    }

    /// The video over the whole window, with its aspect ratio. Restore or Esc go back to the card.
    fn video_maximized(&mut self, ctx: &egui::Context) {
        if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            self.video_maximized = false;
            return;
        }
        let screen = ctx.content_rect();
        let show_info = self.video_info;
        let video = &mut self.video;
        let maximized = &mut self.video_maximized;
        egui::Area::new(egui::Id::unique("video_maximized"))
            .order(egui::Order::Foreground)
            .fixed_pos(screen.min)
            .show(ctx, |ui| {
                // Clicks must not go through to the map.
                let (rect, _) = ui.allocate_exact_size(screen.size(), Sense::click_and_drag());
                video_fill(ui, rect, video, show_info);
                video_controls(ui, rect, |ui| {
                    if theme::icon_button(ui, Icon::Restore, "Back to the panel (Esc)").clicked() {
                        *maximized = false;
                    }
                    start_stop_button(ui, video);
                });
            });
    }

    /// The video in its own window of the system. Attach, or closing the window, puts it back into the panel.
    /// It is drawn in every view: a viewport that is not shown in a frame closes.
    pub(super) fn video_window(&mut self, ctx: &egui::Context) {
        if !self.video_detached {
            return;
        }
        let show_info = self.video_info;
        let video = &mut self.video;
        let mut attach = false;
        let builder = egui::ViewportBuilder::default()
            .with_title("Video - Oxide")
            .with_inner_size([960.0, 540.0])
            .with_min_inner_size([320.0, 180.0]);
        ctx.show_viewport_immediate(egui::ViewportId::from_hash_of("video"), builder, |ctx, _| {
            attach = ctx.input(|i| i.viewport().close_requested());
            egui::CentralPanel::default().frame(egui::Frame::NONE).show(ctx, |ui| {
                let rect = ui.max_rect();
                video_fill(ui, rect, video, show_info);
                video_controls(ui, rect, |ui| {
                    if theme::icon_button(ui, Icon::Attach, "Back to the panel").clicked() {
                        attach = true;
                    }
                    start_stop_button(ui, video);
                });
            });
        });
        if attach {
            self.video_detached = false;
        }
    }
}

/// The picture with its aspect ratio on `field`, or the status text, and the info line at the bottom left.
fn video_fill(ui: &mut egui::Ui, rect: egui::Rect, video: &mut crate::video::Video, show_info: bool) {
    ui.painter().rect_filled(rect, 0.0, ui.visuals().extreme_bg_color);
    let aspect = video.size().map_or(16.0 / 9.0, |[w, h]| w as f32 / h.max(1) as f32);
    if let Some(texture) = video.texture(ui.ctx(), rect.width().min(rect.height() * aspect)) {
        let size = texture.size_vec2();
        let scale = (rect.width() / size.x.max(1.0)).min(rect.height() / size.y.max(1.0));
        let uv = egui::Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0, 1.0));
        let picture = egui::Rect::from_center_size(rect.center(), size * scale);
        ui.painter().image(texture.id(), picture, uv, Color32::WHITE);
    } else {
        video_placeholder(ui, rect, video);
    }
    if show_info && video.info.any() {
        let line = egui::Rect::from_min_max(
            Pos2::new(
                rect.min.x + theme::EDGE,
                rect.max.y - theme::EDGE - 2.0 * theme::SPACE_6,
            ),
            rect.max - Vec2::splat(theme::EDGE),
        );
        ui.scope_builder(
            egui::UiBuilder::new()
                .max_rect(line)
                .layout(egui::Layout::bottom_up(egui::Align::Min)),
            |ui| {
                egui::Frame::new()
                    .fill(theme::surface().gamma_multiply(0.8))
                    .corner_radius(theme::RADIUS_CONTROL)
                    .inner_margin(egui::Margin::symmetric(theme::SPACE_2 as i8, theme::SPACE_1 as i8))
                    .show(ui, |ui| video_info(ui, video));
            },
        );
    }
}

/// Codec and size, frame rate, bit rate and the OpenIPC link values, each a caption. Signal and loss have the
/// colour of their quality.
fn video_info(ui: &mut egui::Ui, video: &crate::video::Video) {
    use super::radio::quality_color;
    use crate::radio::{Quality, Scale};
    let info = &video.info;
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing.x = theme::SPACE_3;
        let item = |ui: &mut egui::Ui, text: String, color: Option<Color32>, hint: &str| {
            let text = theme::caption(text);
            ui.label(color.map_or(text.clone(), |c| text.color(c)))
                .on_hover_text(hint);
        };
        if let Some(codec) = info.codec {
            let name = match codec {
                crate::rtp::Codec::H264 => "H.264",
                crate::rtp::Codec::H265 => "H.265",
            };
            let size = video.size().map(|[w, h]| format!(" {w} × {h}")).unwrap_or_default();
            item(ui, format!("{name}{size}"), None, "Codec and picture size");
        }
        item(ui, format!("{:.0} fps", info.fps), None, "Pictures decoded per second");
        if info.mbps > 0.0 {
            item(ui, format!("{:.1} Mbit/s", info.mbps), None, "Bit rate of the video");
        }
        if let Some(s) = info.signal {
            let band = Scale::Dbm.signal_band();
            let color = quality_color(band.quality(f32::from(s)));
            item(
                ui,
                format!("{s} dBm"),
                Some(color),
                &format!("Signal of the camera. {}", band.text()),
            );
        }
        if let Some(loss) = info.loss {
            let color = quality_color(Quality::of_loss(loss));
            item(
                ui,
                format!("Loss {loss:.1} %"),
                Some(color),
                "Video data that FEC could not put back. Good: 2 % or less. Weak: 2 to 10 %. Bad: more than 10 %.",
            );
            item(
                ui,
                format!("FEC {}/s", info.recovered),
                None,
                "Fragments that FEC put back in the last second",
            );
        }
    });
}

/// Buttons over the video, `EDGE` from its top right corner.
fn video_controls(ui: &mut egui::Ui, rect: egui::Rect, add: impl FnOnce(&mut egui::Ui)) {
    let bar = egui::Rect::from_min_size(
        rect.min + Vec2::splat(theme::EDGE),
        Vec2::new(rect.width() - 2.0 * theme::EDGE, theme::ICON_BUTTON),
    );
    ui.scope_builder(
        egui::UiBuilder::new()
            .max_rect(bar)
            .layout(egui::Layout::right_to_left(egui::Align::Center)),
        |ui| {
            ui.spacing_mut().item_spacing.x = theme::SPACE_1;
            add(ui);
        },
    );
}

impl App {
    /// The autopilot forwards these commands to its camera and gimbal (MAVLink camera and gimbal protocol v2).
    fn camera_section(&mut self, ui: &mut egui::Ui, v: &Vehicle) {
        let connected = v.connected();
        let camera = v.camera.as_ref();
        let open = !self.camera.collapsed;
        let hint = if open {
            "Hide the camera controls"
        } else {
            "Show the camera controls"
        };
        if theme::clickable_readouts(ui, open, hint, |ui| {
            ui.set_width(ui.available_width());
            ui.label(camera.map_or("Camera", |c| c.name.as_str()));
        }) {
            self.camera.collapsed = open;
        }
        if self.camera.collapsed {
            return;
        }
        if let Some(c) = camera {
            let mut state = match c.recording_s {
                Some(s) => format!("● REC {}:{:02}", s as u32 / 60, s as u32 % 60),
                None => format!("{} photos", c.images),
            };
            if let Some(mib) = c.free_mib {
                state += &format!("   {:.1} GB free", mib / 1024.0);
            }
            let color = if c.recording_s.is_some() {
                theme::warning()
            } else {
                theme::muted()
            };
            ui.label(theme::data(state).size(theme::TYPE_CAPTION).color(color));
            self.camera.recording = c.recording_s.is_some();
        }
        let nan = f32::NAN;
        let mut send = None;
        ui.add_enabled_ui(connected, |ui| {
            ui.columns(2, |c| {
                if c[0]
                    .add_sized(
                        [c[0].available_width(), theme::CONTROL_HEIGHT],
                        egui::Button::new("Photo"),
                    )
                    .clicked()
                {
                    send = Some((MavCmd::MAV_CMD_IMAGE_START_CAPTURE, [0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0]));
                }
                let (label, cmd) = if self.camera.recording {
                    ("Stop video", MavCmd::MAV_CMD_VIDEO_STOP_CAPTURE)
                } else {
                    ("Record", MavCmd::MAV_CMD_VIDEO_START_CAPTURE)
                };
                if c[1]
                    .add_sized(
                        [c[1].available_width(), theme::CONTROL_HEIGHT],
                        egui::Button::new(label),
                    )
                    .clicked()
                {
                    self.camera.recording = !self.camera.recording;
                    send = Some((cmd, [0.0; 7]));
                }
            });
            ui.add_space(theme::SPACE_2);
            let mut aim = false;
            // Room for the value box beside the slider.
            ui.spacing_mut().slider_width = ui.available_width() - 64.0;
            for (i, (label, value, range)) in [
                ("Gimbal pitch", &mut self.camera.pitch, -90.0..=30.0),
                ("Gimbal yaw", &mut self.camera.yaw, -180.0..=180.0),
            ]
            .into_iter()
            .enumerate()
            {
                let actual = v
                    .gimbal
                    .map_or(String::new(), |g| format!("   now {:.0}°", [g.0, g.1][i]));
                ui.label(theme::caption(format!("{label}{actual}")));
                let r = ui.add(
                    egui::Slider::new(value, range)
                        .suffix("°")
                        .step_by(1.0)
                        .trailing_fill(true),
                );
                // Send once when the drag ends, not for each frame of the drag.
                aim |= r.drag_stopped() || (r.changed() && !r.dragged());
            }
            ui.columns(2, |c| {
                if c[0]
                    .add_sized(
                        [c[0].available_width(), theme::CONTROL_HEIGHT],
                        egui::Button::new("Centre"),
                    )
                    .clicked()
                {
                    (self.camera.pitch, self.camera.yaw, aim) = (0.0, 0.0, true);
                }
                if c[1]
                    .add_sized(
                        [c[1].available_width(), theme::CONTROL_HEIGHT],
                        egui::Button::new("Down"),
                    )
                    .clicked()
                {
                    (self.camera.pitch, self.camera.yaw, aim) = (-90.0, 0.0, true);
                }
            });
            if aim {
                let p = [self.camera.pitch, self.camera.yaw, nan, nan, 0.0, 0.0, 0.0];
                send = Some((MavCmd::MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW, p));
            }
        });
        if let Some((cmd, params)) = send {
            self.cmd(VehicleCmd::Command(cmd, params));
        }
    }
}

/// Start or Stop of the video link.
pub(super) fn start_stop_button(ui: &mut egui::Ui, video: &mut crate::video::Video) {
    video.poll();
    let (icon, name) = match (video.stopped, video.asks_password()) {
        (true, true) => (Icon::Play, "Start the video (administrator password)"),
        (true, false) => (Icon::Play, "Start the video"),
        (false, _) => (Icon::Stop, "Stop the video"),
    };
    if theme::icon_button(ui, icon, name).clicked() {
        video.start_stop(ui.ctx());
    }
}

fn video_placeholder(ui: &egui::Ui, rect: egui::Rect, video: &crate::video::Video) {
    let text = video.error.as_deref().unwrap_or(&video.status);
    let galley = ui.painter().layout(
        text.to_owned(),
        egui::FontId::proportional(theme::TYPE_CAPTION),
        theme::muted(),
        rect.width() - 2.0 * theme::SPACE_4,
    );
    ui.painter()
        .galley(rect.center() - galley.size() / 2.0, galley, theme::muted());
}

fn hide_button(ui: &mut egui::Ui, collapsed: &mut bool) {
    let (icon, name) = if *collapsed {
        (Icon::Restore, "Show the content of this panel")
    } else {
        (Icon::Minimize, "Keep only the title of this panel")
    };
    if theme::icon_button(ui, icon, name).clicked() {
        *collapsed = !*collapsed;
    }
}

/// A message in the colour of its level. Warnings and errors also get a tinted row and their level word.
fn message_label(ui: &mut egui::Ui, m: &Message, opacity: f32, time: bool) {
    let color = theme::severity_color(m.severity).gamma_multiply(opacity);
    let Some(word) = theme::severity_word(m.severity) else {
        ui.horizontal_top(|ui| {
            message_time(ui, m, opacity, time);
            ui.add(egui::Label::new(RichText::new(&m.text).color(color)).wrap());
        });
        return;
    };
    egui::Frame::new()
        .fill(color.gamma_multiply(0.15))
        .corner_radius(theme::RADIUS_CONTROL)
        .inner_margin(egui::Margin::symmetric(theme::SPACE_2 as i8, theme::SPACE_1 as i8))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.horizontal_top(|ui| {
                message_time(ui, m, opacity, time);
                ui.add(
                    egui::Label::new(
                        RichText::new(format!("{}{word}  {}", theme::severity_prefix(m.severity), m.text))
                            .color(color)
                            .strong(),
                    )
                    .wrap(),
                );
            });
        });
}

fn message_time(ui: &mut egui::Ui, m: &Message, opacity: f32, time: bool) {
    if time {
        let text = m.local.format("%H:%M:%S").to_string();
        ui.label(RichText::new(text).color(theme::muted().gamma_multiply(opacity)));
    }
}

/// Keeps the part of `poly` on the side of the line through `point` that `normal` points to.
fn clip_half_plane(poly: &[Pos2], point: Pos2, normal: Vec2) -> Vec<Pos2> {
    let side = |p: Pos2| (p - point).dot(normal);
    let mut out = Vec::new();
    for (i, &a) in poly.iter().enumerate() {
        let b = poly[(i + 1) % poly.len()];
        let (da, db) = (side(a), side(b));
        if da >= 0.0 {
            out.push(a);
        }
        if (da >= 0.0) != (db >= 0.0) {
            out.push(a + (b - a) * (da / (da - db)));
        }
    }
    out
}

fn instrument_menu(ui: &mut egui::Ui, o: &mut Instruments) {
    ui.label(theme::caption("Size"));
    ui.radio_value(&mut o.large, false, "Normal");
    ui.radio_value(&mut o.large, true, "Large");
    ui.separator();
    ui.label(theme::caption("Compass"));
    ui.radio_value(&mut o.compass, CompassPlace::Off, "Off");
    ui.radio_value(&mut o.compass, CompassPlace::Below, "Below the attitude");
    ui.radio_value(&mut o.compass, CompassPlace::Beside, "Beside the attitude");
    ui.separator();
    ui.checkbox(&mut o.roll_scale, "Roll scale");
    ui.checkbox(&mut o.pitch_numbers, "Pitch numbers");
    ui.checkbox(&mut o.smooth, "Smooth movement")
        .on_hover_text("Moves the instruments between the messages of a slow link");
}

/// Text centred on `at`, turned by `angle` radians.
fn rotated_text(painter: &egui::Painter, at: Pos2, text: String, size: f32, color: Color32, angle: f32) {
    let galley = painter.layout_no_wrap(text, egui::FontId::monospace(size), color);
    let offset = egui::emath::Rot2::from_angle(angle) * (galley.size() / 2.0);
    painter.add(egui::epaint::TextShape::new(at - offset, galley, color).with_angle(angle));
}

/// A white line with a dark edge, readable over sky and ground.
fn outlined(painter: &egui::Painter, points: [Pos2; 2], width: f32) {
    painter.line_segment(points, Stroke::new(width + 2.0, Color32::BLACK));
    painter.line_segment(points, Stroke::new(width, Color32::WHITE));
}

fn attitude_indicator(ui: &mut egui::Ui, roll_deg: f32, pitch_deg: f32, size: Vec2, o: &Instruments) -> egui::Response {
    let (rect, response) = ui.allocate_exact_size(size, Sense::click());
    let painter = ui.painter_at(rect);
    let center = rect.center();
    let px_per_deg = rect.height() / 80.0;
    let roll_radius = rect.height() / 2.0 - theme::SPACE_1;
    // The ladder stays inside the roll marks, or inside the case without them.
    let window = if o.roll_scale {
        roll_radius - theme::SPACE_3 - theme::SPACE_1
    } else {
        f32::INFINITY
    };
    // Rolling right tilts the horizon counter-clockwise on screen.
    let angle = -roll_deg.to_radians();
    let along = Vec2::angled(angle);
    let up = Vec2::new(along.y, -along.x);
    let horizon = center - up * (pitch_deg * px_per_deg);

    painter.rect_filled(rect, theme::RADIUS_CONTROL, SKY);
    let corners = [
        rect.left_top(),
        rect.right_top(),
        rect.right_bottom(),
        rect.left_bottom(),
    ];
    let ground = clip_half_plane(&corners, horizon, -up);
    if ground.len() >= 3 {
        painter.add(Shape::convex_polygon(ground, GROUND, Stroke::NONE));
    }
    painter.line_segment(
        [horizon - along * size.x, horizon + along * size.x],
        Stroke::new(2.0, Color32::WHITE),
    );

    let ladder = Color32::from_white_alpha(200);
    let inside = |p: Pos2| (p - center).length() < window;
    for step in (-9..=9).filter(|i| *i != 0).map(|i| i as f32 * 5.0) {
        let c = horizon + up * (step * px_per_deg);
        let half = if step % 10.0 == 0.0 { 20.0 } else { 8.0 };
        let ends = [c - along * half, c + along * half];
        if !ends.iter().all(|&p| inside(p)) {
            continue;
        }
        painter.line_segment(ends, Stroke::new(1.0, ladder));
        if o.pitch_numbers && step % 10.0 == 0.0 {
            for side in [-1.0, 1.0] {
                let at = c + along * (side * (half + theme::SPACE_3));
                if inside(at) {
                    rotated_text(&painter, at, format!("{step:.0}"), theme::TYPE_CAPTION, ladder, angle);
                }
            }
        }
    }

    if o.roll_scale {
        // Marks fixed to the case; the pointer turns with the horizon and points to the sky.
        let radius = roll_radius;
        let at = |deg: f32, r: f32| center + Vec2::angled((deg - 90.0).to_radians()) * r;
        for mark in ROLL_MARKS {
            let long = if mark % 30.0 == 0.0 {
                theme::SPACE_3
            } else {
                theme::SPACE_2
            };
            for side in [-1.0, 1.0] {
                let deg = side * mark;
                outlined(&painter, [at(deg, radius), at(deg, radius - long)], 1.5);
            }
        }
        let tip = at(-roll_deg, radius - theme::SPACE_3 - 1.0);
        let base = at(-roll_deg, radius - theme::SPACE_3 - 9.0);
        let side = (tip - base).rot90().normalized() * 5.0;
        painter.add(Shape::convex_polygon(
            vec![tip, base + side, base - side],
            Color32::WHITE,
            Stroke::new(1.0, Color32::BLACK),
        ));
    }

    // The aircraft symbol: white with a dark edge, readable over sky and ground.
    for (width, color) in [(5.0, Color32::BLACK), (3.0, Color32::WHITE)] {
        let wing = Stroke::new(width, color);
        painter.line_segment([center - Vec2::new(46.0, 0.0), center - Vec2::new(16.0, 0.0)], wing);
        painter.line_segment([center + Vec2::new(16.0, 0.0), center + Vec2::new(46.0, 0.0)], wing);
        painter.circle_filled(center, width - 0.5, color);
    }
    painter.rect_stroke(
        rect,
        theme::RADIUS_CONTROL,
        Stroke::new(1.0, theme::hairline()),
        egui::StrokeKind::Inside,
    );
    response
}

/// North up; the arrow shows the heading of the vehicle.
fn compass(ui: &mut egui::Ui, heading_deg: f32, side: f32) -> egui::Response {
    let (rect, response) = ui.allocate_exact_size(Vec2::splat(side), Sense::click());
    let painter = ui.painter_at(rect);
    let center = rect.center();
    let radius = side / 2.0 - 1.0;
    painter.circle(
        center,
        radius,
        ui.visuals().extreme_bg_color,
        Stroke::new(1.0, theme::hairline()),
    );
    let at = |deg: f32, r: f32| center + Vec2::angled((deg - 90.0).to_radians()) * r;
    for deg in (0..360).step_by(15) {
        let deg = deg as f32;
        let long = if deg % 45.0 == 0.0 {
            theme::SPACE_2
        } else {
            theme::SPACE_1
        };
        painter.line_segment(
            [at(deg, radius - 3.0), at(deg, radius - 3.0 - long)],
            Stroke::new(1.0, theme::muted()),
        );
    }
    let font = egui::FontId::proportional(theme::TYPE_BODY);
    for (deg, name) in [(0.0, "N"), (90.0, "E"), (180.0, "S"), (270.0, "W")] {
        let color = if name == "N" { theme::text() } else { theme::muted() };
        painter.text(at(deg, radius - 22.0), Align2::CENTER_CENTER, name, font.clone(), color);
    }
    let arrow = |r: f32, offset: f32| at(heading_deg + offset, r);
    let length = radius * 0.55;
    painter.add(Shape::convex_polygon(
        vec![
            arrow(length, 0.0),
            arrow(length * 0.7, 140.0),
            center,
            arrow(length * 0.7, 220.0),
        ],
        theme::command(),
        Stroke::NONE,
    ));
    rotated_text(
        &painter,
        center + Vec2::new(0.0, radius * 0.55),
        format!("{:03.0}°", heading_deg.rem_euclid(360.0)),
        theme::TYPE_CAPTION,
        theme::text(),
        0.0,
    );
    response
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn shown_attitude_moves_on_between_messages_and_turns_through_north() {
        let now = Instant::now();
        let mut v = Vehicle {
            heading_deg: 350.0,
            attitude_rates: [0.0, 0.0, 40.0],
            attitude_at: Some(now),
            ..Default::default()
        };
        let mut a = ShownAttitude::default();
        assert!(a.follow(&v, now));
        assert_eq!(a.heading, 350.0);
        // 0.4 s later, with no new message, the heading moved on through north to near 6°.
        let mut t = now;
        for _ in 0..40 {
            t += Duration::from_millis(10);
            a.follow(&v, t);
        }
        assert!(a.heading > 1.0 && a.heading < 7.0, "heading {}", a.heading);
        // A new message without rates: the drawn heading settles on it.
        v.attitude_rates = [0.0; 3];
        v.heading_deg = 10.0;
        assert!(!a.follow(&v, t + Duration::from_secs(3)));
        assert!((a.heading - 10.0).abs() < 0.01);
    }

    #[test]
    fn half_plane_clip_cuts_square_in_half() {
        let sq = [
            Pos2::new(0.0, 0.0),
            Pos2::new(2.0, 0.0),
            Pos2::new(2.0, 2.0),
            Pos2::new(0.0, 2.0),
        ];
        let lower = clip_half_plane(&sq, Pos2::new(1.0, 1.0), Vec2::new(0.0, 1.0));
        assert_eq!(lower.len(), 4);
        assert!(lower.iter().all(|p| p.y >= 1.0));
    }
}
