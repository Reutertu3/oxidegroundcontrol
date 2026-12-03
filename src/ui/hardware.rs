//! Setup tabs for power, motors, the gamepad and onboard logs.

use eframe::egui::{self, RichText};
use mavlink::dialects::ardupilotmega::MavCmd;

use super::setup::{Options, ParamRows};
use super::{App, theme};
use crate::joystick::{self, ButtonAction};
use crate::manager::{Command, Shared, VehicleCmd, VehicleCtx};
use crate::vehicle::Firmware;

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
fn utc_date(secs: u32) -> String {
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
        let ready = self.props_off && !s.vehicle.armed;
        if s.vehicle.armed {
            ui.label(RichText::new("⚠ Disarm the vehicle to test motors.").color(theme::caution()));
        }
        ui.horizontal_wrapped(|ui| {
            for motor in 1..=Self::motor_count(s) {
                let button =
                    egui::Button::new(format!("Motor {motor}")).min_size(egui::vec2(96.0, theme::CONTROL_HEIGHT));
                if ui.add_enabled(ready, button).clicked() {
                    // Percent throttle, outputs in board order.
                    let p = [
                        motor as f32,
                        0.0,
                        self.motor_throttle,
                        self.motor_seconds,
                        0.0,
                        2.0,
                        0.0,
                    ];
                    self.cmd(VehicleCmd::Command(MavCmd::MAV_CMD_DO_MOTOR_TEST, p));
                }
            }
        });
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

    pub(super) fn logs_tab(&mut self, ui: &mut egui::Ui, s: &VehicleCtx) {
        let logs = &s.logs;
        let busy = logs.download.is_some();
        ui.horizontal(|ui| {
            if ui.add_enabled(!busy, egui::Button::new("Refresh list")).clicked() {
                self.cmd(VehicleCmd::ListLogs);
            }
            if logs.listing.is_some() {
                ui.spinner();
            }
        });
        if let Some(d) = &logs.download {
            ui.horizontal(|ui| {
                ui.add(theme::bar(d.progress()).desired_width(320.0).show_percentage());
                if ui.button("Cancel").clicked() {
                    self.cmd(VehicleCmd::CancelLog);
                }
            });
            ui.label(theme::caption(format!("Log {} to {}", d.id, d.path.display())));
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
        let extension = if s.vehicle.firmware == Firmware::Px4 {
            "ulg"
        } else {
            "bin"
        };
        let mut start = None;
        egui::Grid::new("logs")
            .num_columns(4)
            .spacing([theme::SPACE_6, theme::SPACE_2])
            .striped(true)
            .show(ui, |ui| {
                for header in ["Log", "Date (UTC)", "Size", ""] {
                    ui.label(theme::caption(header));
                }
                ui.end_row();
                for e in logs.entries.values().rev() {
                    ui.label(theme::data(e.id.to_string()));
                    ui.label(theme::data(if e.time_utc == 0 {
                        "—".into()
                    } else {
                        utc_date(e.time_utc)
                    }));
                    ui.label(theme::data(human_size(e.size)));
                    if ui.add_enabled(!busy, egui::Button::new("Download…")).clicked() {
                        start = Some(e.id);
                    }
                    ui.end_row();
                }
            });
        if let Some(id) = start
            && let Some(path) = rfd::FileDialog::new()
                .set_file_name(format!("log_{id}.{extension}"))
                .set_title("Save log")
                .save_file()
        {
            self.cmd(VehicleCmd::DownloadLog(id, path));
        }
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
}
