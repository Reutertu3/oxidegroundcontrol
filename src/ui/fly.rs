use std::time::Duration;

use eframe::egui::{self, Align2, Color32, Pos2, RichText, Sense, Shape, Stroke, Vec2};

use super::{Action, App};
use super::{theme, units};
use crate::manager::{VehicleCmd, VehicleCtx};
use crate::vehicle::{Message, Vehicle};
use mavlink::dialects::ardupilotmega::MavCmd;

/// How long the newest message stays in a hidden messages card.
const MESSAGE_TTL: Duration = Duration::from_secs(20);
const MESSAGES_WIDTH: f32 = 460.0;
const MESSAGES_HEIGHT: f32 = 180.0;
const VIDEO_WIDTH: f32 = 320.0;
const INSTRUMENT_WIDTH: f32 = 232.0;
const COMMAND_WIDTH: f32 = 200.0;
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

const SKY: Color32 = Color32::from_rgb(40, 110, 190);
const GROUND: Color32 = Color32::from_rgb(120, 85, 50);

impl App {
    pub(super) fn fly(&mut self, ctx: &egui::Context, s: &VehicleCtx) {
        let v = &s.vehicle;
        let top = theme::CONTENT_TOP;

        theme::card(ctx, "instruments", Align2::LEFT_TOP, [theme::EDGE, top], |ui| {
            ui.set_width(INSTRUMENT_WIDTH);
            attitude_indicator(ui, v.roll_deg, v.pitch_deg, Vec2::new(INSTRUMENT_WIDTH, 150.0));
            ui.add_space(theme::SPACE_2);
            egui::Grid::new("readouts")
                .num_columns(2)
                .min_col_width((INSTRUMENT_WIDTH - theme::SPACE_4) / 2.0)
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

        theme::card(ctx, "actions", Align2::RIGHT_TOP, [-theme::EDGE, top], |ui| {
            ui.set_width(COMMAND_WIDTH);
            let connected = v.connected();
            if v.armed {
                self.action_button(ui, Action::Disarm, connected);
            } else {
                self.action_button(ui, Action::Arm, connected);
            }
            ui.add_space(theme::SPACE_2);
            ui.horizontal(|ui| {
                ui.label("Takeoff altitude");
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.add(units::distance_field(&mut self.takeoff_alt).range(1.0..=500.0));
                });
            });
            self.action_button(ui, Action::Takeoff, connected && v.armed);
            ui.add_space(theme::SPACE_2);
            self.action_button(ui, Action::Land, connected);
            self.action_button(ui, Action::ReturnHome, connected);
            ui.add_space(theme::SPACE_2);
            self.action_button(ui, Action::StartMission, connected && !s.vehicle_mission.is_empty());
            ui.separator();
            self.camera_section(ui, v);
        });

        self.messages_card(ctx, v);
        self.video_card(ctx);
    }

    /// The vehicle messages. Hidden, the card keeps only its title and the newest message for a short time,
    /// so that a warning is never hidden.
    fn messages_card(&mut self, ctx: &egui::Context, v: &Vehicle) {
        if v.messages.is_empty() {
            return;
        }
        let collapsed = &mut self.messages_collapsed;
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
                        hide_button(ui, collapsed);
                    });
                });
                if *collapsed {
                    if let Some(m) = v.messages.back().filter(|m| m.at.elapsed() < MESSAGE_TTL) {
                        let fade = 1.0 - (m.at.elapsed().as_secs_f32() / MESSAGE_TTL.as_secs_f32()).powi(3);
                        message_label(ui, m, fade.max(0.2));
                        ui.ctx().request_repaint_after(Duration::from_millis(500));
                    }
                    return;
                }
                egui::ScrollArea::vertical()
                    .max_height(MESSAGES_HEIGHT)
                    .stick_to_bottom(true)
                    .auto_shrink([false, true])
                    .show(ui, |ui| {
                        ui.spacing_mut().item_spacing.y = theme::SPACE_1;
                        for m in &v.messages {
                            message_label(ui, m, 1.0);
                        }
                    });
            },
        );
    }

    fn video_card(&mut self, ctx: &egui::Context) {
        let screen = ctx.content_rect();
        let width = if self.video_expanded && !self.video_collapsed {
            screen.width() * 0.6
        } else {
            VIDEO_WIDTH
        };
        let video = &mut self.video;
        let expanded = &mut self.video_expanded;
        let collapsed = &mut self.video_collapsed;
        theme::card(ctx, "video", Align2::RIGHT_BOTTOM, [-theme::EDGE, -theme::EDGE], |ui| {
            ui.set_width(width);
            ui.horizontal(|ui| {
                ui.label("Video");
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    hide_button(ui, collapsed);
                    if !*collapsed {
                        let label = if *expanded { "Shrink" } else { "Expand" };
                        if ui.button(label).clicked() {
                            *expanded = !*expanded;
                        }
                    }
                });
            });
            if *collapsed {
                return;
            }
            if let Some(texture) = video.texture(ui.ctx()) {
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
                let text = video.error.as_deref().unwrap_or("No video on UDP 5600");
                ui.painter().text(
                    rect.center(),
                    Align2::CENTER_CENTER,
                    text,
                    egui::FontId::proportional(theme::TYPE_CAPTION),
                    theme::muted(),
                );
            }
        });
    }
}

impl App {
    /// The autopilot forwards these commands to its camera and gimbal (MAVLink camera and gimbal protocol v2).
    fn camera_section(&mut self, ui: &mut egui::Ui, v: &Vehicle) {
        let connected = v.connected();
        let camera = v.camera.as_ref();
        ui.horizontal(|ui| {
            ui.label(camera.map_or("Camera", |c| c.name.as_str()));
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                hide_button(ui, &mut self.camera.collapsed);
            });
        });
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

fn hide_button(ui: &mut egui::Ui, collapsed: &mut bool) {
    let (label, hint) = if *collapsed {
        ("Show", "Show the content of this panel")
    } else {
        ("Hide", "Keep only the title of this panel")
    };
    if ui.button(label).on_hover_text(hint).clicked() {
        *collapsed = !*collapsed;
    }
}

fn message_label(ui: &mut egui::Ui, m: &Message, opacity: f32) {
    let color = theme::severity_color(m.severity).gamma_multiply(opacity);
    ui.label(RichText::new(format!("{}{}", theme::severity_prefix(m.severity), m.text)).color(color));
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

fn attitude_indicator(ui: &mut egui::Ui, roll_deg: f32, pitch_deg: f32, size: Vec2) {
    let (rect, _) = ui.allocate_exact_size(size, Sense::hover());
    let painter = ui.painter_at(rect);
    let center = rect.center();
    let px_per_deg = rect.height() / 60.0;
    // Rolling right tilts the horizon counter-clockwise on screen.
    let along = Vec2::angled(-roll_deg.to_radians());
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

    for step in [-20.0f32, -10.0, 10.0, 20.0] {
        let c = horizon + up * (step * px_per_deg);
        let half = if step.abs() == 10.0 { 24.0 } else { 36.0 };
        painter.line_segment(
            [c - along * half, c + along * half],
            Stroke::new(1.0, Color32::from_white_alpha(180)),
        );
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
}

#[cfg(test)]
mod tests {
    use super::*;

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
