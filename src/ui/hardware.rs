//! Setup tabs for power, motors, the gamepad and onboard logs.

use std::collections::BTreeSet;
use std::time::{Duration, Instant};

use eframe::egui::{self, Align2, RichText};
use mavlink::dialects::ardupilotmega::MavCmd;

use super::setup::{Options, ParamRows};
use super::{App, theme};
use crate::joystick::{self, ButtonAction};
use crate::manager::{Command, Shared, VehicleCmd, VehicleCtx};
use crate::vehicle::Firmware;

/// Wide enough for the warning in three lines.
const ERASE_DIALOG_WIDTH: f32 = 420.0;

const POWER: ParamRows = &[
    (
        "BATT_MONITOR",
        "Battery monitor",
        "",
        Some(&[
            (0.0, "Disabled"),
            (3.0, "Analog voltage"),
            (4.0, "Analog voltage and current"),
            (7.0, "SMBus"),
            (8.0, "DroneCAN"),
            (9.0, "ESC telemetry"),
        ]),
    ),
    ("BATT_CAPACITY", "Capacity", "mAh", None),
    ("BATT_ARM_VOLT", "Minimum voltage to arm", "V", None),
    ("BATT_VOLT_MULT", "Voltage multiplier", "", None),
    ("BATT_AMP_PERVLT", "Amps per volt", "A/V", None),
    ("BATT_AMP_OFFSET", "Current offset", "V", None),
    (
        "BAT1_SOURCE",
        "Battery monitor",
        "",
        Some(&[
            (-1.0, "Disabled"),
            (0.0, "Power module"),
            (1.0, "External"),
            (2.0, "ESC telemetry"),
        ]),
    ),
    ("BAT1_N_CELLS", "Cells in series", "", None),
    ("BAT1_V_CHARGED", "Full cell voltage", "V", None),
    ("BAT1_V_EMPTY", "Empty cell voltage", "V", None),
    ("BAT1_CAPACITY", "Capacity", "mAh", None),
    ("BAT1_V_DIV", "Voltage divider", "", None),
    ("BAT1_A_PER_V", "Amps per volt", "A/V", None),
    ("BAT1_R_INTERNAL", "Internal resistance", "Ω", None),
    ("BAT_N_CELLS", "Cells in series", "", None),
    ("BAT_V_CHARGED", "Full cell voltage", "V", None),
    ("BAT_V_EMPTY", "Empty cell voltage", "V", None),
    ("BAT_CAPACITY", "Capacity", "mAh", None),
    ("BAT_V_DIV", "Voltage divider", "", None),
    ("BAT_A_PER_V", "Amps per volt", "A/V", None),
];

const DIVIDERS: [&str; 3] = ["BATT_VOLT_MULT", "BAT1_V_DIV", "BAT_V_DIV"];
const AMPS_PER_VOLT: [&str; 3] = ["BATT_AMP_PERVLT", "BAT1_A_PER_V", "BAT_A_PER_V"];

const PX4_STICK_INPUT: Options = &[
    (0.0, "Radio only"),
    (1.0, "Gamepad only"),
    (2.0, "Radio and gamepad, switch on loss"),
    (3.0, "Radio or gamepad, first one wins"),
    (4.0, "No stick input"),
];

/// The scale (voltage divider or amps per volt) that makes the reported value match a measurement.
fn corrected_scale(scale: f64, reported: f64, measured: f64) -> Option<f64> {
    (reported > 0.1 && measured > 0.1 && scale > 0.0).then(|| scale * measured / reported)
}

/// "YYYY-MM-DD HH:MM" in UTC from Unix seconds.
pub(super) fn utc_date(secs: u32) -> String {
    let days = (secs / 86_400) as i64;
    let rem = secs % 86_400;
    // Civil-from-days (Howard Hinnant), valid for every u32 timestamp.
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = doy - (153 * mp + 2) / 5 + 1;
    let month = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = yoe + era * 400 + i64::from(month <= 2);
    format!("{year:04}-{month:02}-{day:02} {:02}:{:02}", rem / 3600, rem % 3600 / 60)
}

fn human_size(bytes: u32) -> String {
    match bytes {
        b if b >= 1 << 20 => format!("{:.1} MB", b as f64 / (1 << 20) as f64),
        b => format!("{:.0} kB", b as f64 / 1024.0),
    }
}

impl App {
    pub(super) fn power_tab(&mut self, ui: &mut egui::Ui, s: &VehicleCtx) {
        self.param_table(ui, s, "power", POWER);
        let volts = s.vehicle.battery_v;
        let mut measured = self.measured_volts;
        self.scale_calibration(ui, s, "Voltage", &DIVIDERS, volts, &mut measured, "V");
        self.measured_volts = measured;
        let mut measured = self.measured_amps;
        self.scale_calibration(
            ui,
            s,
            "Current",
            &AMPS_PER_VOLT,
            s.vehicle.battery_a,
            &mut measured,
            "A",
        );
        self.measured_amps = measured;
        self.esc_calibration(ui, s);
    }

    /// PX4 runs the calibration on a command. ArduPilot runs it at the next power-up when ESC_CALIBRATION is 3.
    fn esc_calibration(&mut self, ui: &mut egui::Ui, s: &VehicleCtx) {
        let v = &s.vehicle;
        let ardupilot_param = ["ESC_CALIBRATION", "Q_ESC_CAL"]
            .into_iter()
            .find_map(|n| s.params.params.get(n).map(|p| (n, p.value)));
        if v.firmware == Firmware::ArduPilot && ardupilot_param.is_none() {
            return;
        }
        ui.add_space(theme::SPACE_2);
        theme::title(ui, "ESC calibration");
        ui.label(RichText::new("⚠ Remove all propellers before you calibrate the ESCs.").color(theme::warning()));
        ui.checkbox(&mut self.props_off, "The propellers are removed");
        let ready = self.props_off && v.connected() && !v.armed;
        match ardupilot_param {
            Some((name, value)) => {
                let pending = value == 3.0;
                if ui
                    .add_enabled(ready && !pending, egui::Button::new("Calibrate"))
                    .on_hover_text(format!("Sets {name} to 3"))
                    .clicked()
                {
                    self.cmd(VehicleCmd::SetParam(name.into(), 3.0));
                }
                if pending {
                    for step in [
                        "1. Disconnect USB and the battery, so that the flight controller stops.",
                        "2. Connect the battery. If the vehicle has a safety switch, push it until it is solid red.",
                        "3. Wait for a tone, two beeps, one beep for each battery cell, then one long beep.",
                        "4. Disconnect the battery, then start the vehicle as usual.",
                    ] {
                        ui.label(step);
                    }
                }
            }
            None => {
                ui.label(theme::caption(
                    "Disconnect the battery, keep USB connected, then push Calibrate. Connect the battery when the \
                     vehicle tells you to.",
                ));
                if ui.add_enabled(ready, egui::Button::new("Calibrate")).clicked() {
                    let p = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0];
                    self.cmd(VehicleCmd::Command(MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION, p));
                }
                if let Some(m) = v.messages.back() {
                    ui.label(
                        RichText::new(format!(
                            "{}{}",
                            theme::severity_prefix(m.severity),
                            m.text.trim_start_matches("[cal] ")
                        ))
                        .color(theme::severity_color(m.severity)),
                    );
                }
            }
        }
    }

    /// A measurement on a meter corrects the first of `names` that the vehicle has.
    #[allow(clippy::too_many_arguments)]
    fn scale_calibration(
        &mut self,
        ui: &mut egui::Ui,
        s: &VehicleCtx,
        what: &str,
        names: &[&'static str],
        reported: Option<f32>,
        measured: &mut f32,
        unit: &str,
    ) {
        let Some((name, scale)) = names
            .iter()
            .find_map(|n| s.params.params.get(*n).map(|p| (*n, p.value)))
        else {
            return;
        };
        ui.add_space(theme::SPACE_2);
        theme::title(ui, &format!("{what} calibration"));
        let reported = reported.unwrap_or(0.0) as f64;
        let lower = what.to_lowercase();
        egui::Grid::new(what)
            .num_columns(2)
            .spacing([theme::SPACE_6, theme::SPACE_2])
            .show(ui, |ui| {
                ui.label(format!("{what} from the vehicle"));
                ui.label(theme::data(format!("{reported:.2} {unit}")));
                ui.end_row();
                ui.label(format!("{what} on your meter"));
                ui.add(
                    egui::DragValue::new(measured)
                        .speed(0.01)
                        .suffix(format!(" {unit}"))
                        .range(0.0..=200.0),
                );
                ui.end_row();
            });
        let fixed = corrected_scale(scale, reported, *measured as f64);
        let button = egui::Button::new(format!("Set {name}"));
        if ui
            .add_enabled(fixed.is_some(), button)
            .on_hover_text(format!("Measure the {lower} with a meter first"))
            .clicked()
            && let Some(value) = fixed
        {
            self.cmd(VehicleCmd::SetParam(name.into(), value));
        }
    }

    pub(super) fn motors_tab(&mut self, ui: &mut egui::Ui, s: &VehicleCtx) {
        ui.label(RichText::new("⚠ Remove all propellers before you test the motors.").color(theme::warning()));
        ui.checkbox(&mut self.props_off, "The propellers are removed");
        ui.add_space(theme::SPACE_2);
        egui::Grid::new("motor_settings")
            .num_columns(2)
            .spacing([theme::SPACE_6, theme::SPACE_2])
            .show(ui, |ui| {
                ui.label("Throttle");
                ui.add(
                    egui::DragValue::new(&mut self.motor_throttle)
                        .range(1.0..=100.0)
                        .suffix(" %"),
                );
                ui.end_row();
                ui.label("Duration");
                ui.add(
                    egui::DragValue::new(&mut self.motor_seconds)
                        .range(1.0..=10.0)
                        .suffix(" s"),
                );
                ui.end_row();
            });
        ui.add_space(theme::SPACE_2);
        let now = Instant::now();
        // ArduPilot reports armed while a motor test runs.
        let testing = self.motor_until.is_some_and(|t| now < t);
        let ready = self.props_off && (testing || !s.vehicle.armed);
        // A fixed height, so that the warning does not move the rows.
        ui.allocate_ui(egui::vec2(ui.available_width(), theme::CONTROL_HEIGHT), |ui| {
            if s.vehicle.armed && !testing {
                ui.label(RichText::new("⚠ Disarm the vehicle to test motors.").color(theme::caution()));
            }
        });
        let param = |n: &str| s.params.params.get(n).map(|p| p.value);
        let rotors = rotors(s.vehicle.firmware == Firmware::Px4, param, Self::motor_count(s));
        // ArduCopter changes the motor of a running test, but keeps the last output of the motor before. Thus only
        // the turning motor has enabled controls, and each stop sends zero throttle to it.
        let running = self
            .motor_running
            .filter(|_| self.motor_until.is_some_and(|t| now + ARMED_AFTER_TEST < t));
        self.motor_levels.resize(rotors.len(), 0.0);
        if !ready {
            self.motor_levels.fill(0.0);
            if let Some(r) = running {
                self.motor_stop(r);
            }
        }
        let free = |i: usize| ready && running.is_none_or(|r| r == i);
        let mut live = self.motor_levels.iter().position(|l| *l > 0.0);
        ui.horizontal_top(|ui| {
            ui.spacing_mut().slider_width = theme::MOTOR_SLIDER;
            egui::Grid::new("motors")
                .num_columns(4)
                .spacing([theme::SPACE_4, theme::SPACE_2])
                .show(ui, |ui| {
                    for (i, r) in rotors.iter().enumerate() {
                        ui.label(theme::data(&r.name));
                        ui.label(theme::caption(r.motor.map_or(String::new(), |m| format!("Motor {m}"))));
                        if ui.add_enabled(free(i), egui::Button::new("Test")).clicked() {
                            self.motor_levels.fill(0.0);
                            live = None;
                            self.motor_test(i, self.motor_throttle, self.motor_seconds);
                        }
                        let slider = egui::Slider::new(&mut self.motor_levels[i], 0.0..=100.0)
                            .suffix(" %")
                            .fixed_decimals(0);
                        if ui.add_enabled(free(i), slider).changed() {
                            if self.motor_levels[i] > 0.0 {
                                live = Some(i);
                                self.motor_sent = None;
                            } else {
                                live = None;
                                self.motor_stop(i);
                            }
                        }
                        ui.end_row();
                    }
                });
            ui.add_space(theme::SPACE_6);
            motor_diagram(ui, &rotors, live);
        });
        if ui
            .add_enabled(live.is_some() || running.is_some(), egui::Button::new("Stop"))
            .clicked()
        {
            self.motor_levels.fill(0.0);
            if let Some(r) = live.or(running) {
                self.motor_stop(r);
            }
            live = None;
        }
        ui.label(theme::caption(
            "A slider turns its motor while the slider is above zero and this tab is open. One motor turns at a \
             time: stop it to test the next motor.",
        ));
        if let Some(i) = live
            && self.motor_sent.is_none_or(|t| now - t >= MOTOR_RESEND)
        {
            self.motor_test(i, self.motor_levels[i], MOTOR_LIVE_TIMEOUT.as_secs_f32());
        }
        if live.is_some() || testing {
            ui.ctx().request_repaint_after(MOTOR_RESEND / 2);
        }
    }

    /// Zero throttle stops the motor at once. Without it, the motor turns until its test times out.
    fn motor_stop(&mut self, index: usize) {
        self.motor_test(index, 0.0, MOTOR_LIVE_TIMEOUT.as_secs_f32());
    }

    /// Turns the motor at `index` in test order for `seconds`.
    fn motor_test(&mut self, index: usize, throttle: f32, seconds: f32) {
        let now = Instant::now();
        self.motor_sent = Some(now);
        self.motor_running = (throttle > 0.0).then_some(index);
        self.motor_until = Some(now + Duration::from_secs_f32(seconds) + ARMED_AFTER_TEST);
        // Percent throttle. ArduCopter ignores the order (param 6) and always uses the test order.
        let p = [(index + 1) as f32, 0.0, throttle, seconds, 0.0, 0.0, 0.0];
        self.cmd(VehicleCmd::Command(MavCmd::MAV_CMD_DO_MOTOR_TEST, p));
    }

    pub(super) fn joystick_tab(&mut self, ui: &mut egui::Ui, sh: &Shared, s: &VehicleCtx) {
        let Some((name, sticks)) = &sh.gamepad else {
            ui.label(theme::caption("No gamepad. Connect one by USB or Bluetooth."));
            return;
        };
        ui.label(name.as_str());
        ui.add_space(theme::SPACE_2);
        egui::Grid::new("sticks")
            .num_columns(3)
            .spacing([theme::SPACE_3, theme::SPACE_2])
            .show(ui, |ui| {
                for (label, v) in [
                    ("Throttle", sticks.throttle),
                    ("Yaw", sticks.yaw),
                    ("Pitch", sticks.pitch),
                    ("Roll", sticks.roll),
                ] {
                    ui.label(label);
                    ui.add(
                        theme::bar((v + 1.0) / 2.0)
                            .desired_width(280.0)
                            .desired_height(theme::SPACE_2)
                            .fill(theme::muted()),
                    );
                    ui.label(theme::data(format!("{v:+.2}")));
                    ui.end_row();
                }
            });
        ui.label(theme::caption("Mode 2: throttle and yaw on the left stick."));
        ui.add_space(theme::SPACE_2);
        let system = s.vehicle.target.map(|t| t.system);
        let mut on = system.is_some() && sh.joystick_target == system;
        if ui
            .add_enabled(system.is_some(), egui::Checkbox::new(&mut on, "Fly with this gamepad"))
            .changed()
        {
            self.manager.send(Command::Joystick(if on { system } else { None }));
        }
        self.button_table(ui, sticks.buttons, s);
        if s.vehicle.firmware == Firmware::Px4 {
            ui.add_space(theme::SPACE_2);
            egui::Grid::new("stick_input")
                .num_columns(2)
                .spacing([theme::SPACE_6, theme::SPACE_2])
                .show(ui, |ui| {
                    self.param_row(ui, s, "COM_RC_IN_MODE", "Stick input", "", Some(PX4_STICK_INPUT));
                });
        }
    }

    /// Each button with its live state and its action. The actions work while "Fly with this gamepad" is on.
    fn button_table(&mut self, ui: &mut egui::Ui, pressed: u16, s: &VehicleCtx) {
        ui.add_space(theme::SPACE_4);
        theme::title(ui, "Buttons");
        ui.label(theme::caption(
            "A button acts only while this gamepad flies the vehicle.",
        ));
        ui.add_space(theme::SPACE_1);
        self.button_actions
            .resize(joystick::BUTTONS.len(), ButtonAction::Nothing);
        let modes = s.vehicle.modes();
        let mut changed = false;
        egui::Grid::new("buttons")
            .num_columns(3)
            .spacing([theme::SPACE_3, theme::SPACE_2])
            .show(ui, |ui| {
                for (i, (_, name)) in joystick::BUTTONS.iter().enumerate() {
                    ui.label(*name);
                    if pressed & 1 << i != 0 {
                        theme::chip(ui, "PRESSED", theme::engaged());
                    } else {
                        ui.label("");
                    }
                    let action = &mut self.button_actions[i];
                    egui::ComboBox::from_id_salt(("button", i))
                        .selected_text(action.label())
                        .width(200.0)
                        .show_ui(ui, |ui| {
                            let fixed = ButtonAction::FIXED.into_iter();
                            let modes = modes.iter().map(|(n, _)| ButtonAction::Mode(n.to_string()));
                            for a in fixed.chain(modes) {
                                let label = a.label();
                                changed |= ui.selectable_value(action, a, label).changed();
                            }
                        });
                    ui.end_row();
                }
            });
        if changed {
            self.manager.send(Command::JoystickButtons(self.button_actions.clone()));
        }
    }

    /// The question before all logs are erased. ArduPilot erases them in the background and does not tell when it is
    /// done.
    fn erase_logs_modal(&mut self, ctx: &egui::Context, count: usize) {
        let modal = egui::Modal::new(egui::Id::unique("erase_logs")).show(ctx, |ui| {
            ui.set_width(ERASE_DIALOG_WIDTH);
            theme::title(ui, "Erase all logs?");
            ui.add_space(theme::SPACE_2);
            ui.label(format!(
                "This erases all {count} logs on the vehicle. You cannot get them back."
            ));
            ui.add_space(theme::SPACE_2);
            ui.label(
                RichText::new(
                    "⚠ The erase can take a minute or more, and you cannot stop it. Keep the vehicle powered \
                     and connected until it is done.",
                )
                .color(theme::caution()),
            );
            ui.add_space(theme::SPACE_4);
            ui.horizontal(|ui| {
                if ui.add(theme::primary("Erase all logs")).clicked() {
                    self.cmd(VehicleCmd::EraseLogs);
                    self.erase_logs_dialog = false;
                }
                if ui.button("Cancel").clicked() {
                    self.erase_logs_dialog = false;
                }
            });
        });
        if modal.should_close() {
            self.erase_logs_dialog = false;
        }
    }

    pub(super) fn logs_tab(&mut self, ui: &mut egui::Ui, s: &VehicleCtx) {
        let logs = &s.logs;
        let busy = logs.download.is_some();
        self.log_selected.retain(|id| logs.entries.contains_key(id));
        // The first visit to the tab lists the logs; later lists are on request.
        if self.logs_listed_for != self.active && logs.entries.is_empty() && logs.listing.is_none() && !busy {
            self.logs_listed_for = self.active;
            self.cmd(VehicleCmd::ListLogs);
        }
        ui.horizontal(|ui| {
            if ui.add_enabled(!busy, egui::Button::new("Refresh list")).clicked() {
                self.cmd(VehicleCmd::ListLogs);
            }
            let n = self.log_selected.len();
            let download = egui::Button::new(format!("Download {n} selected…"));
            if ui.add_enabled(!busy && n > 0, download).clicked() {
                self.save_logs(s, self.log_selected.iter().copied().collect());
            }
            if logs.listing.is_some() {
                ui.spinner();
            }
            if ui
                .add_enabled(self.review.is_none(), egui::Button::new("Review a log file…"))
                .on_hover_text("Opens the flight review of a downloaded log in the web browser.")
                .clicked()
            {
                self.review_dialog(ui.ctx());
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.set_max_width(200.0);
                let enabled = !busy && !s.vehicle.armed && !logs.entries.is_empty();
                let button = egui::Button::new("Erase all logs…")
                    .min_size(egui::vec2(ui.available_width(), theme::COMMAND_HEIGHT));
                if ui.add_enabled(enabled, button).clicked() {
                    self.erase_logs_dialog = true;
                }
            });
        });
        if self.erase_logs_dialog {
            self.erase_logs_modal(ui.ctx(), logs.entries.len());
        }
        if let Some(d) = &logs.download {
            ui.horizontal(|ui| {
                ui.add(theme::bar(d.progress()).desired_width(320.0).show_percentage());
                if ui.button("Cancel").clicked() {
                    self.cmd(VehicleCmd::CancelLog);
                }
            });
            let more = match logs.queue.len() {
                0 => String::new(),
                n => format!(", {n} more after it"),
            };
            ui.label(theme::caption(format!("Log {} to {}{more}", d.id, d.path.display())));
        }
        match &logs.result {
            Some(Ok(note)) => {
                ui.label(RichText::new(note).color(theme::engaged()));
            }
            Some(Err(why)) => {
                ui.label(RichText::new(format!("⚠ {why}")).color(theme::warning()));
            }
            None => {}
        }
        if logs.entries.is_empty() && logs.listing.is_none() {
            ui.label(theme::caption("No logs listed. Press Refresh list."));
            return;
        }
        ui.add_space(theme::SPACE_2);
        let mut single = None;
        egui::Grid::new("logs")
            .num_columns(5)
            .spacing([theme::SPACE_6, theme::SPACE_2])
            .striped(true)
            .show(ui, |ui| {
                let mut all = self.log_selected.len() == logs.entries.len();
                if ui.add_enabled(!busy, egui::Checkbox::without_text(&mut all)).changed() {
                    self.log_selected = if all {
                        logs.entries.keys().copied().collect()
                    } else {
                        BTreeSet::new()
                    };
                }
                for header in ["Log", "Date (UTC)", "Size", ""] {
                    ui.label(theme::caption(header));
                }
                ui.end_row();
                for e in logs.entries.values().rev() {
                    let mut on = self.log_selected.contains(&e.id);
                    if ui.add_enabled(!busy, egui::Checkbox::without_text(&mut on)).changed() {
                        if on {
                            self.log_selected.insert(e.id);
                        } else {
                            self.log_selected.remove(&e.id);
                        }
                    }
                    ui.label(theme::data(e.id.to_string()));
                    ui.label(theme::data(if e.time_utc == 0 {
                        "—".into()
                    } else {
                        utc_date(e.time_utc)
                    }));
                    ui.label(theme::data(human_size(e.size)));
                    if ui.add_enabled(!busy, egui::Button::new("Download…")).clicked() {
                        single = Some(e.id);
                    }
                    ui.end_row();
                }
            });
        if let Some(id) = single {
            self.save_logs(s, vec![id]);
        }
    }

    /// Asks where to save the selected logs: a file name for one log, a folder for more.
    fn save_logs(&mut self, s: &VehicleCtx, ids: Vec<u16>) {
        let extension = if s.vehicle.firmware == Firmware::Px4 {
            "ulg"
        } else {
            "bin"
        };
        let name = |id: u16| format!("log_{id}.{extension}");
        let jobs = match ids.as_slice() {
            [id] => rfd::FileDialog::new()
                .set_file_name(name(*id))
                .set_title("Save log")
                .save_file()
                .map(|path| vec![(*id, path)]),
            ids => rfd::FileDialog::new()
                .set_title("Save logs to folder")
                .pick_folder()
                .map(|dir| ids.iter().map(|&id| (id, dir.join(name(id)))).collect()),
        };
        if let Some(jobs) = jobs {
            self.cmd(VehicleCmd::DownloadLogs(jobs));
        }
    }
}

const MOTOR_RESEND: Duration = Duration::from_millis(250);
/// The motor stops this long after the last live command.
const MOTOR_LIVE_TIMEOUT: Duration = Duration::from_millis(500);
/// The heartbeat can still show armed this long after a motor test.
const ARMED_AFTER_TEST: Duration = Duration::from_secs(2);

/// A motor as the motor test addresses it.
struct Rotor {
    /// "A", "B"… on ArduPilot (the test order), "1", "2"… on PX4.
    name: String,
    /// The output function "Motor n". `None` when the frame is not known.
    motor: Option<usize>,
    /// Right and forward, the farthest motor at 1. `None` when the frame is not known.
    at: Option<egui::Vec2>,
    cw: bool,
}

/// Angle clockwise from the front in degrees, clockwise spin, test order. Motor n is entry n − 1.
/// From `AP_MotorsMatrix.cpp` of ArduPilot.
type MotorDef = (f32, bool, u8);

fn ardupilot_frame(class: i64, frame_type: i64) -> Option<&'static [MotorDef]> {
    const CW: bool = true;
    const CCW: bool = false;
    Some(match (class, frame_type) {
        (1, 0) => &[(90.0, CCW, 2), (-90.0, CCW, 4), (0.0, CW, 1), (180.0, CW, 3)],
        (1, 1) => &[(45.0, CCW, 1), (-135.0, CCW, 3), (-45.0, CW, 4), (135.0, CW, 2)],
        (1, 3) => &[(45.0, CW, 1), (-135.0, CW, 3), (-45.0, CCW, 4), (135.0, CCW, 2)],
        (1, 12) => &[(135.0, CW, 2), (45.0, CCW, 1), (-135.0, CCW, 3), (-45.0, CW, 4)],
        (1, 13) => &[(45.0, CCW, 1), (-45.0, CW, 4), (-135.0, CCW, 3), (135.0, CW, 2)],
        (1, 14) => &[(45.0, CCW, 1), (135.0, CW, 2), (-135.0, CCW, 3), (-45.0, CW, 4)],
        (1, 18) => &[(135.0, CCW, 2), (45.0, CW, 1), (-135.0, CW, 3), (-45.0, CCW, 4)],
        (2, 0) => &[
            (0.0, CW, 1),
            (180.0, CCW, 4),
            (-120.0, CW, 5),
            (60.0, CCW, 2),
            (-60.0, CCW, 6),
            (120.0, CW, 3),
        ],
        (2, 1) => &[
            (90.0, CW, 2),
            (-90.0, CCW, 5),
            (-30.0, CW, 6),
            (150.0, CCW, 3),
            (30.0, CCW, 1),
            (-150.0, CW, 4),
        ],
        (3, 0) => &[
            (0.0, CW, 1),
            (180.0, CW, 5),
            (45.0, CCW, 2),
            (135.0, CCW, 4),
            (-45.0, CCW, 8),
            (-135.0, CCW, 6),
            (-90.0, CW, 7),
            (90.0, CW, 3),
        ],
        (3, 1) => &[
            (22.5, CW, 1),
            (-157.5, CW, 5),
            (67.5, CCW, 2),
            (157.5, CCW, 4),
            (-22.5, CCW, 8),
            (-112.5, CCW, 6),
            (-67.5, CW, 7),
            (112.5, CW, 3),
        ],
        _ => return None,
    })
}

/// The motors in test order. ArduPilot frames come from a table; PX4 frames from the CA_ROTOR parameters.
/// `count` is the number of motors when the frame is not known.
fn rotors(px4: bool, p: impl Fn(&str) -> Option<f64>, count: usize) -> Vec<Rotor> {
    if px4 && let Some(count) = p("CA_ROTOR_COUNT").filter(|n| *n > 0.0) {
        let geometry: Option<Vec<_>> = (0..count as usize)
            .map(|i| {
                let get = |k: &str| p(&format!("CA_ROTOR{i}_{k}")).map(|v| v as f32);
                // A positive moment coefficient is a counter-clockwise rotor.
                Some((egui::vec2(get("PY")?, get("PX")?), get("KM")? < 0.0))
            })
            .collect();
        if let Some(geometry) = geometry {
            let reach = geometry.iter().map(|(at, _)| at.length()).fold(f32::EPSILON, f32::max);
            return geometry
                .into_iter()
                .enumerate()
                .map(|(i, (at, cw))| Rotor {
                    name: (i + 1).to_string(),
                    motor: Some(i + 1),
                    at: Some(at / reach),
                    cw,
                })
                .collect();
        }
    }
    let letter = |i: usize| char::from(b'A' + i as u8).to_string();
    if !px4
        && let (Some(class), Some(frame_type)) = (p("FRAME_CLASS"), p("FRAME_TYPE"))
        && let Some(defs) = ardupilot_frame(class as i64, frame_type as i64)
    {
        let mut rotors: Vec<(u8, Rotor)> = defs
            .iter()
            .enumerate()
            .map(|(i, &(angle, cw, order))| {
                let (right, forward) = angle.to_radians().sin_cos();
                let rotor = Rotor {
                    name: letter(order as usize - 1),
                    motor: Some(i + 1),
                    at: Some(egui::vec2(right, forward)),
                    cw,
                };
                (order, rotor)
            })
            .collect();
        rotors.sort_by_key(|(order, _)| *order);
        return rotors.into_iter().map(|(_, r)| r).collect();
    }
    (0..count)
        .map(|i| Rotor {
            name: if px4 { (i + 1).to_string() } else { letter(i) },
            motor: px4.then_some(i + 1),
            at: None,
            cw: false,
        })
        .collect()
}

/// The frame seen from above, front at the top, with the name and spin of each motor.
fn motor_diagram(ui: &mut egui::Ui, rotors: &[Rotor], live: Option<usize>) {
    if rotors.iter().any(|r| r.at.is_none()) {
        ui.label(theme::caption(
            "No diagram for this frame. Refer to the motor order of the autopilot.",
        ));
        return;
    }
    let size = egui::Vec2::splat(theme::MOTOR_DIAGRAM);
    let (rect, _) = ui.allocate_exact_size(size, egui::Sense::hover());
    let painter = ui.painter_at(rect);
    let c = rect.center();
    let radius = theme::MOTOR_DIAGRAM * 0.13;
    // Room for the spin arrow, and for the "Front" caption above the highest motor.
    let reach = theme::MOTOR_DIAGRAM / 2.0 - radius - theme::SPACE_2 - theme::SPACE_4;
    let arm = egui::Stroke::new(3.0, theme::palette().control_stroke);
    let caption = egui::FontId::proportional(theme::TYPE_CAPTION);
    let at = |r: &Rotor| c + r.at.map_or(egui::Vec2::ZERO, |a| egui::vec2(a.x, -a.y)) * reach;
    for r in rotors {
        painter.line_segment([c, at(r)], arm);
    }
    let front = c - egui::vec2(0.0, theme::SPACE_6);
    painter.add(egui::Shape::convex_polygon(
        vec![
            front,
            c + egui::vec2(-theme::SPACE_2, 0.0),
            c + egui::vec2(theme::SPACE_2, 0.0),
        ],
        theme::command(),
        egui::Stroke::NONE,
    ));
    painter.text(
        rect.center_top(),
        Align2::CENTER_TOP,
        "Front",
        caption.clone(),
        theme::muted(),
    );
    for (i, r) in rotors.iter().enumerate() {
        let p = at(r);
        let color = if live == Some(i) {
            theme::command()
        } else {
            theme::text()
        };
        painter.circle(p, radius, theme::palette().raised, egui::Stroke::new(1.5, color));
        // A spin arrow: an arc of three quarters with its head at the end.
        let (sign, spin) = if r.cw {
            (1.0, theme::spin_cw())
        } else {
            (-1.0, theme::spin_ccw())
        };
        let arc = radius + theme::SPACE_2;
        let points: Vec<_> = (0..=18)
            .map(|k| {
                let a = -std::f32::consts::FRAC_PI_2 + sign * k as f32 / 18.0 * 1.5 * std::f32::consts::PI;
                p + egui::vec2(a.cos(), a.sin()) * arc
            })
            .collect();
        let (tip, before) = (points[18], points[16]);
        let back = (before - tip).normalized() * theme::SPACE_3;
        let side = egui::vec2(-back.y, back.x) * 0.5;
        painter.add(egui::Shape::line(points, egui::Stroke::new(2.0, spin)));
        painter.add(egui::Shape::convex_polygon(
            vec![tip, tip + back + side, tip + back - side],
            spin,
            egui::Stroke::NONE,
        ));
        // The name above the centre, the motor number and the direction below it, all inside the circle, so that
        // no text reaches the next motor.
        let font = egui::FontId::proportional(theme::TYPE_BODY);
        painter.text(p, Align2::CENTER_BOTTOM, &r.name, font, color);
        let detail = match r.motor {
            Some(m) if r.name != m.to_string() => format!("M{m} {}", if r.cw { "CW" } else { "CCW" }),
            _ => (if r.cw { "CW" } else { "CCW" }).into(),
        };
        painter.text(p, Align2::CENTER_TOP, detail, caption.clone(), spin);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn divider_scales_by_measured_over_reported() {
        assert_eq!(corrected_scale(10.0, 12.0, 12.6), Some(10.5));
        assert_eq!(corrected_scale(10.0, 0.0, 12.6), None);
        assert_eq!(corrected_scale(36.0, 4.0, 5.0), Some(45.0));
    }

    #[test]
    fn utc_dates() {
        assert_eq!(utc_date(0), "1970-01-01 00:00");
        assert_eq!(utc_date(951_782_400), "2000-02-29 00:00");
        assert_eq!(utc_date(1_796_215_200), "2026-12-02 12:40");
    }

    #[test]
    fn ardupilot_quad_x_runs_in_test_order() {
        let p = |n: &str| match n {
            "FRAME_CLASS" | "FRAME_TYPE" => Some(1.0),
            _ => None,
        };
        let r = rotors(false, p, 4);
        let order: Vec<_> = r.iter().map(|r| (r.name.as_str(), r.motor, r.cw)).collect();
        // Measured on an ArduCopter 4.6 vehicle: test 2 (B) turns Motor 4, rear right.
        let expected = [
            ("A", Some(1), false),
            ("B", Some(4), true),
            ("C", Some(2), false),
            ("D", Some(3), true),
        ];
        assert_eq!(order, expected);
        let rear_right = r[1].at.unwrap();
        assert!(rear_right.x > 0.5 && rear_right.y < -0.5);
    }

    #[test]
    fn px4_geometry_comes_from_the_rotor_parameters() {
        let p = |n: &str| {
            Some(match n {
                "CA_ROTOR_COUNT" => 2.0,
                "CA_ROTOR0_PX" | "CA_ROTOR0_PY" => 0.2,
                "CA_ROTOR0_KM" => 0.05,
                "CA_ROTOR1_PX" | "CA_ROTOR1_PY" => -0.1,
                "CA_ROTOR1_KM" => -0.05,
                _ => return None,
            })
        };
        let r = rotors(true, p, 4);
        assert_eq!(r.len(), 2);
        assert!(!r[0].cw && r[1].cw);
        assert!((r[0].at.unwrap().length() - 1.0).abs() < 1e-5);
        assert_eq!(rotors(true, |_| None, 6).len(), 6);
    }
}
