//! Sensor calibration: PX4 reports progress through "[cal]" status texts, ArduPilot through
//! ACCELCAL_VEHICLE_POS requests and MAG_CAL_* messages.

use std::collections::BTreeMap;

use mavlink::dialects::ardupilotmega::{MagCalStatus, MavCmd, MavMessage, MavResult};

use crate::manager::command;
use crate::vehicle::{Firmware, Target};

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Sensor {
    Accel,
    Compass,
    Gyro,
    Level,
    Baro,
}

impl Sensor {
    pub const ALL: [Sensor; 5] = [
        Sensor::Accel,
        Sensor::Compass,
        Sensor::Gyro,
        Sensor::Level,
        Sensor::Baro,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Sensor::Accel => "Accelerometer",
            Sensor::Compass => "Compass",
            Sensor::Gyro => "Gyroscope",
            Sensor::Level => "Level horizon",
            Sensor::Baro => "Barometer",
        }
    }

    pub fn hint(self) -> &'static str {
        match self {
            Sensor::Accel => "Hold the vehicle still in six orientations.",
            Sensor::Compass => "Rotate the vehicle around all axes, away from metal.",
            Sensor::Gyro => "Keep the vehicle completely still.",
            Sensor::Level => "Place the vehicle level in its flying attitude.",
            Sensor::Baro => "Keep the vehicle still, out of wind.",
        }
    }
}

/// Orientation names shown to the user, with PX4's keyword for each. ArduPilot asks for them by index + 1.
pub const SIDES: [(&str, &str); 6] = [
    ("Level", "down"),
    ("Left side", "left"),
    ("Right side", "right"),
    ("Nose down", "front"),
    ("Nose up", "back"),
    ("Upside down", "up"),
];

const ACCELCAL_SUCCESS: u32 = 16_777_215;
const ACCELCAL_FAILED: u32 = 16_777_216;

#[derive(Clone, PartialEq, Debug)]
pub enum CalState {
    Running,
    /// ArduPilot compass: all compasses have a result. The offsets are saved only after Accept.
    Review,
    Done,
    Failed(String),
}

/// The calibration of one ArduPilot compass.
#[derive(Clone, Copy, Default, PartialEq, Debug)]
pub struct MagCal {
    pub progress: u8,
    pub ok: Option<bool>,
    /// RMS error of the fit in milligauss. Smaller is better.
    pub fitness: Option<f32>,
}

pub struct Calibration {
    pub sensor: Sensor,
    pub state: CalState,
    pub progress: u8,
    pub instruction: String,
    /// Done flag per entry of [`SIDES`], for calibrations that use orientations.
    pub sides: Option<[bool; 6]>,
    pub current_side: Option<usize>,
    /// ArduPilot accelerometer: the orientation the vehicle waits for the user to confirm.
    pub awaiting_position: Option<u32>,
    /// ArduPilot compass: progress and result per compass, by compass index.
    pub compasses: BTreeMap<u8, MagCal>,
    /// ArduPilot compass: Accept is sent, the acknowledgement is not here yet.
    saving: bool,
    target: Target,
    firmware: Firmware,
}

impl Calibration {
    pub fn start(sensor: Sensor, target: Target, firmware: Firmware) -> (Self, MavMessage) {
        let ardupilot = firmware == Firmware::ArduPilot;
        let msg = if ardupilot && sensor == Sensor::Compass {
            // All compasses, no retry, no autosave (the user accepts the result), no delay, no reboot.
            command(
                target,
                MavCmd::MAV_CMD_DO_START_MAG_CAL,
                [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            )
        } else {
            let mut p = [0.0; 7];
            match sensor {
                Sensor::Gyro => p[0] = 1.0,
                Sensor::Compass => p[1] = 1.0,
                Sensor::Baro => p[2] = 1.0,
                Sensor::Accel => p[4] = 1.0,
                Sensor::Level => p[4] = 2.0,
            }
            command(target, MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION, p)
        };
        let uses_sides = sensor == Sensor::Accel || (sensor == Sensor::Compass && !ardupilot);
        let cal = Self {
            sensor,
            state: CalState::Running,
            progress: 0,
            instruction: sensor.hint().into(),
            sides: uses_sides.then_some([false; 6]),
            current_side: None,
            awaiting_position: None,
            compasses: BTreeMap::new(),
            saving: false,
            target,
            firmware,
        };
        (cal, msg)
    }

    /// Betaflight: the board calibrates by itself after one MSP command and tells nothing until it is done. The board
    /// thread shows the time that it takes.
    pub fn betaflight(sensor: Sensor) -> Self {
        Self {
            sensor,
            state: CalState::Running,
            progress: 0,
            instruction: match sensor {
                Sensor::Compass => "Turn the vehicle around all axes for 30 s, away from metal.".into(),
                _ => "Keep the vehicle level and still.".into(),
            },
            sides: None,
            current_side: None,
            awaiting_position: None,
            compasses: BTreeMap::new(),
            saving: false,
            target: Target::default(),
            firmware: Firmware::Betaflight,
        }
    }

    /// Running or waiting for Accept: Cancel is possible.
    pub fn running(&self) -> bool {
        matches!(self.state, CalState::Running | CalState::Review)
    }

    /// Betaflight has no command to stop a calibration.
    pub fn can_cancel(&self) -> bool {
        self.running() && self.firmware != Firmware::Betaflight
    }

    /// ArduPilot compass: saves the offsets of the review.
    pub fn accept(&mut self) -> Option<MavMessage> {
        if self.state != CalState::Review {
            return None;
        }
        self.state = CalState::Running;
        self.saving = true;
        self.instruction = "Saving the offsets…".into();
        Some(command(self.target, MavCmd::MAV_CMD_DO_ACCEPT_MAG_CAL, [0.0; 7]))
    }

    pub fn cancel(&mut self) -> MavMessage {
        self.state = CalState::Failed("Cancelled".into());
        if self.firmware == Firmware::ArduPilot && self.sensor == Sensor::Compass {
            command(self.target, MavCmd::MAV_CMD_DO_CANCEL_MAG_CAL, [0.0; 7])
        } else {
            command(self.target, MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION, [0.0; 7])
        }
    }

    /// ArduPilot accelerometer: the vehicle is in the requested orientation.
    pub fn confirm_position(&mut self) -> Option<MavMessage> {
        let pos = self.awaiting_position.take()?;
        let p = [pos as f32, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        Some(command(self.target, MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS, p))
    }

    pub fn handle(&mut self, msg: &MavMessage) {
        if !self.running() {
            return;
        }
        match msg {
            MavMessage::STATUSTEXT(t) => self.status_text(t.text.to_str().unwrap_or_default()),
            MavMessage::COMMAND_ACK(a)
                if matches!(
                    a.command,
                    MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION | MavCmd::MAV_CMD_DO_START_MAG_CAL
                ) =>
            {
                match a.result {
                    MavResult::MAV_RESULT_ACCEPTED if self.state == CalState::Review => {}
                    MavResult::MAV_RESULT_ACCEPTED => {
                        // ArduPilot finishes these before acknowledging; PX4 acknowledges at the start.
                        let instant = matches!(self.sensor, Sensor::Gyro | Sensor::Level | Sensor::Baro);
                        if self.firmware == Firmware::ArduPilot && instant {
                            self.finish(CalState::Done);
                        }
                    }
                    MavResult::MAV_RESULT_IN_PROGRESS => {}
                    other => {
                        let why = format!("{other:?}").replace("MAV_RESULT_", "").replace('_', " ");
                        self.finish(CalState::Failed(format!("Vehicle refused: {}", why.to_lowercase())));
                    }
                }
            }
            MavMessage::COMMAND_ACK(a) if a.command == MavCmd::MAV_CMD_DO_ACCEPT_MAG_CAL && self.saving => {
                self.saving = false;
                if a.result == MavResult::MAV_RESULT_ACCEPTED {
                    self.finish(CalState::Done);
                    self.instruction = "Offsets saved. Reboot the vehicle to use them".into();
                } else {
                    self.finish(CalState::Failed("The vehicle did not save the offsets".into()));
                }
            }
            MavMessage::COMMAND_LONG(c) if c.command == MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS => {
                let pos = c.param1 as u32;
                match pos {
                    ACCELCAL_SUCCESS => self.finish(CalState::Done),
                    ACCELCAL_FAILED => self.finish(CalState::Failed("Accelerometer calibration failed".into())),
                    1..=6 => {
                        let i = pos as usize - 1;
                        if let Some(sides) = &mut self.sides {
                            sides[..i].iter_mut().for_each(|d| *d = true);
                        }
                        self.current_side = Some(i);
                        self.awaiting_position = Some(pos);
                        self.progress = (i * 100 / 6) as u8;
                        self.instruction = format!("Place the vehicle {}, then press Next", SIDES[i].0.to_lowercase());
                    }
                    _ => {}
                }
            }
            MavMessage::MAG_CAL_PROGRESS(p) => {
                self.compasses.entry(p.compass_id).or_default().progress = p.completion_pct;
                self.progress = self.compasses.values().map(|c| c.progress).min().unwrap_or(0);
            }
            MavMessage::MAG_CAL_REPORT(r) => {
                let ok = r.cal_status == MagCalStatus::MAG_CAL_SUCCESS;
                let cal = self.compasses.entry(r.compass_id).or_default();
                cal.ok = Some(ok);
                cal.fitness = Some(r.fitness);
                if ok {
                    cal.progress = 100;
                }
                // ArduPilot repeats the reports until Accept: only the first set ends the run.
                if self.state == CalState::Running && !self.saving && self.compasses.values().all(|c| c.ok.is_some()) {
                    if self.compasses.values().all(|c| c.ok == Some(true)) {
                        self.state = CalState::Review;
                        self.progress = 100;
                        self.instruction =
                            "Examine the fitness. Accept saves the new offsets, Cancel keeps the old ones".into();
                    } else {
                        self.finish(CalState::Failed(
                            "Compass calibration failed. Try again away from metal, or set a relaxed fitness".into(),
                        ));
                    }
                }
            }
            _ => {}
        }
    }

    fn finish(&mut self, state: CalState) {
        if state == CalState::Done {
            self.progress = 100;
            if let Some(sides) = &mut self.sides {
                *sides = [true; 6];
            }
        }
        self.current_side = None;
        self.awaiting_position = None;
        self.state = state;
    }

    fn status_text(&mut self, text: &str) {
        let Some(cal) = text.strip_prefix("[cal] ") else {
            if self.firmware == Firmware::ArduPilot {
                self.instruction = text.to_string();
            }
            return;
        };
        let side = |s: &str| SIDES.iter().position(|(_, key)| s.starts_with(key));
        if let Some(n) = cal.strip_prefix("progress ") {
            self.progress = n.trim().parse::<u8>().unwrap_or(self.progress).min(100);
        } else if cal.starts_with("calibration done") {
            self.finish(CalState::Done);
        } else if cal.starts_with("calibration failed") || cal.starts_with("calibration cancelled") {
            self.finish(CalState::Failed(cal.to_string()));
        } else if cal.starts_with("calibration started") {
        } else if let Some(pending) = cal.strip_prefix("pending:") {
            if let Some(sides) = &mut self.sides {
                for (done, (_, key)) in sides.iter_mut().zip(SIDES) {
                    *done = !pending.split_whitespace().any(|p| p == key);
                }
            }
        } else if cal.contains("orientation detected") {
            self.current_side = side(cal);
        } else if cal.contains("side done") {
            if let (Some(i), Some(sides)) = (side(cal), &mut self.sides) {
                sides[i] = true;
            }
            self.current_side = None;
            self.instruction = "Rotate to a side that is not done yet".into();
        } else {
            self.instruction = cal.to_string();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mavlink::dialects::ardupilotmega as apm;

    const T: Target = Target {
        system: 1,
        component: 1,
    };

    fn text(s: &str) -> MavMessage {
        MavMessage::STATUSTEXT(apm::STATUSTEXT_DATA {
            text: s.into(),
            ..Default::default()
        })
    }

    #[test]
    fn px4_accel_follows_cal_status_texts() {
        let (mut c, msg) = Calibration::start(Sensor::Accel, T, Firmware::Px4);
        assert!(matches!(msg, MavMessage::COMMAND_LONG(ref l) if l.param5 == 1.0));
        c.handle(&text("[cal] calibration started: 2 accel"));
        c.handle(&text("[cal] pending: back front left right up down"));
        c.handle(&text("[cal] down orientation detected"));
        assert_eq!(c.current_side, Some(0));
        c.handle(&text("[cal] progress 17"));
        c.handle(&text("[cal] down side done, rotate to a different side"));
        assert_eq!(c.progress, 17);
        assert_eq!(c.sides, Some([true, false, false, false, false, false]));
        c.handle(&text("[cal] calibration done: accel"));
        assert_eq!(c.state, CalState::Done);
    }

    #[test]
    fn ardupilot_accel_echoes_requested_positions() {
        let (mut c, _) = Calibration::start(Sensor::Accel, T, Firmware::ArduPilot);
        let pos = |p: f32| {
            MavMessage::COMMAND_LONG(apm::COMMAND_LONG_DATA {
                command: MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS,
                param1: p,
                ..Default::default()
            })
        };
        c.handle(&pos(2.0));
        assert_eq!(c.current_side, Some(1));
        let reply = c.confirm_position().unwrap();
        assert!(matches!(reply, MavMessage::COMMAND_LONG(l) if l.param1 == 2.0));
        assert!(c.confirm_position().is_none());
        c.handle(&pos(ACCELCAL_SUCCESS as f32));
        assert_eq!(c.state, CalState::Done);
    }

    #[test]
    fn ardupilot_compass_waits_for_every_report() {
        let (mut c, _) = Calibration::start(Sensor::Compass, T, Firmware::ArduPilot);
        let progress = |id, pct| {
            MavMessage::MAG_CAL_PROGRESS(apm::MAG_CAL_PROGRESS_DATA {
                compass_id: id,
                completion_pct: pct,
                ..Default::default()
            })
        };
        let report = |id, cal_status| {
            MavMessage::MAG_CAL_REPORT(apm::MAG_CAL_REPORT_DATA {
                compass_id: id,
                cal_status,
                fitness: 12.5,
                ..Default::default()
            })
        };
        c.handle(&progress(0, 80));
        c.handle(&progress(1, 40));
        assert_eq!(c.progress, 40);
        c.handle(&report(0, MagCalStatus::MAG_CAL_SUCCESS));
        assert!(c.running());
        let first = c.compasses[&0];
        assert_eq!((first.progress, first.ok, first.fitness), (100, Some(true), Some(12.5)));
        c.handle(&report(1, MagCalStatus::MAG_CAL_FAILED));
        assert!(matches!(c.state, CalState::Failed(_)));
    }

    #[test]
    fn ardupilot_compass_saves_only_after_accept() {
        let (mut c, start) = Calibration::start(Sensor::Compass, T, Firmware::ArduPilot);
        assert!(
            matches!(start, MavMessage::COMMAND_LONG(l) if l.param3 == 0.0),
            "no autosave"
        );
        let report = MavMessage::MAG_CAL_REPORT(apm::MAG_CAL_REPORT_DATA {
            compass_id: 0,
            cal_status: MagCalStatus::MAG_CAL_SUCCESS,
            fitness: 8.0,
            ..Default::default()
        });
        assert!(c.accept().is_none(), "nothing to accept yet");
        c.handle(&report);
        assert_eq!(c.state, CalState::Review);
        assert!(c.running(), "Cancel is possible");
        c.handle(&report);
        assert_eq!(c.state, CalState::Review, "a repeated report");
        let ack = |result| {
            MavMessage::COMMAND_ACK(apm::COMMAND_ACK_DATA {
                command: MavCmd::MAV_CMD_DO_ACCEPT_MAG_CAL,
                result,
                ..Default::default()
            })
        };
        c.handle(&ack(MavResult::MAV_RESULT_ACCEPTED));
        assert_eq!(c.state, CalState::Review, "no Accept sent");
        let accept = c.accept();
        assert!(matches!(accept, Some(MavMessage::COMMAND_LONG(l)) if l.command == MavCmd::MAV_CMD_DO_ACCEPT_MAG_CAL));
        c.handle(&report);
        assert_eq!(c.state, CalState::Running, "a report while saving");
        c.handle(&ack(MavResult::MAV_RESULT_ACCEPTED));
        assert_eq!(c.state, CalState::Done);

        let (mut c, _) = Calibration::start(Sensor::Compass, T, Firmware::ArduPilot);
        c.handle(&report);
        c.accept();
        c.handle(&ack(MavResult::MAV_RESULT_FAILED));
        assert!(matches!(c.state, CalState::Failed(_)));
    }

    #[test]
    fn refused_command_fails() {
        let (mut c, _) = Calibration::start(Sensor::Gyro, T, Firmware::ArduPilot);
        c.handle(&MavMessage::COMMAND_ACK(apm::COMMAND_ACK_DATA {
            command: MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION,
            result: MavResult::MAV_RESULT_TEMPORARILY_REJECTED,
            ..Default::default()
        }));
        assert_eq!(
            c.state,
            CalState::Failed("Vehicle refused: temporarily rejected".into())
        );
    }
}
