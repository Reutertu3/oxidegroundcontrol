//! A minimal simulated multicopter for exercising the ground station without SITL. It behaves like a Holybro
//! X500 with PX4 or ArduCopter: the parameters are the defaults of that frame, the modes and commands are those
//! of the firmware. Settings, Simulation starts it in the app; `examples/sim_vehicle.rs` starts it alone.

use std::collections::VecDeque;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use mavlink::dialects::ardupilotmega::{self as apm, MavCmd, MavMessage, MavParamType};
use mavlink::{MavConnection, Message};

/// The vehicles stand in a row to the east of this point, facing north.
const HOME: (f64, f64) = (51.493_353_647_4, 7.424_531_930_8);
const HOME_AMSL: f32 = 100.0;
/// Distance between the vehicles on the ground.
const SPACING_M: f64 = 5.0;
const SPEED: f64 = 8.0;
const METERS_PER_DEG: f64 = 111_320.0;

type Params = (&'static [(&'static str, i32)], &'static [(&'static str, f32)]);

/// Holybro X500 V2 (airframe 4019), Pixhawk 6C, 4S battery with PM02, PX4 1.15.
const PX4_X500: Params = (
    &[
        ("SYS_AUTOSTART", 4019),
        ("MAV_TYPE", 2),
        ("CA_AIRFRAME", 0),
        ("CA_ROTOR_COUNT", 4),
        ("RC_MAP_FLTMODE", 5),
        ("COM_FLTMODE1", 0),
        ("COM_FLTMODE2", 1),
        ("COM_FLTMODE3", 2),
        ("COM_FLTMODE4", 2),
        ("COM_FLTMODE5", 3),
        ("COM_FLTMODE6", 5),
        ("COM_RC_IN_MODE", 0),
        ("COM_ARM_WO_GPS", 1),
        ("NAV_RCL_ACT", 2),
        ("NAV_DLL_ACT", 0),
        ("COM_LOW_BAT_ACT", 3),
        ("GF_ACTION", 1),
        ("PWM_MAIN_FUNC1", 101),
        ("PWM_MAIN_FUNC2", 102),
        ("PWM_MAIN_FUNC3", 103),
        ("PWM_MAIN_FUNC4", 104),
        ("PWM_MAIN_FUNC5", 0),
        ("PWM_MAIN_FUNC6", 0),
        ("PWM_MAIN_MIN1", 1100),
        ("PWM_MAIN_MAX1", 1900),
        ("PWM_MAIN_DIS1", 900),
        ("PWM_MAIN_MIN2", 1100),
        ("PWM_MAIN_MAX2", 1900),
        ("PWM_MAIN_DIS2", 900),
        ("PWM_MAIN_MIN3", 1100),
        ("PWM_MAIN_MAX3", 1900),
        ("PWM_MAIN_DIS3", 900),
        ("PWM_MAIN_MIN4", 1100),
        ("PWM_MAIN_MAX4", 1900),
        ("PWM_MAIN_DIS4", 900),
        ("BAT1_SOURCE", 0),
        ("BAT1_N_CELLS", 4),
        ("GPS_1_CONFIG", 201),
        ("GPS_1_PROTOCOL", 1),
        ("EKF2_GPS_CTRL", 7),
        ("SDLOG_PROFILE", 1),
    ],
    &[
        ("CA_ROTOR0_PX", 0.175),
        ("CA_ROTOR0_PY", 0.175),
        ("CA_ROTOR0_KM", 0.05),
        ("CA_ROTOR1_PX", -0.175),
        ("CA_ROTOR1_PY", -0.175),
        ("CA_ROTOR1_KM", 0.05),
        ("CA_ROTOR2_PX", 0.175),
        ("CA_ROTOR2_PY", -0.175),
        ("CA_ROTOR2_KM", -0.05),
        ("CA_ROTOR3_PX", -0.175),
        ("CA_ROTOR3_PY", 0.175),
        ("CA_ROTOR3_KM", -0.05),
        ("BAT_LOW_THR", 0.15),
        ("BAT_CRIT_THR", 0.07),
        ("BAT_EMERGEN_THR", 0.05),
        ("BAT1_CAPACITY", 5000.0),
        ("BAT1_V_CHARGED", 4.2),
        ("BAT1_V_EMPTY", 3.5),
        ("BAT1_V_DIV", 18.1),
        ("BAT1_A_PER_V", 36.4),
        ("RTL_RETURN_ALT", 30.0),
        ("RTL_DESCEND_ALT", 10.0),
        ("GF_MAX_HOR_DIST", 500.0),
        ("GF_MAX_VER_DIST", 120.0),
        ("MIS_TAKEOFF_ALT", 2.5),
        ("MPC_XY_CRUISE", 8.0),
        ("MPC_XY_VEL_MAX", 12.0),
        ("MPC_Z_VEL_MAX_UP", 3.0),
        ("MPC_Z_VEL_MAX_DN", 1.5),
        ("MPC_TKO_SPEED", 1.5),
        ("MPC_LAND_SPEED", 0.7),
        ("MPC_THR_HOVER", 0.35),
        ("MC_ROLL_P", 6.5),
        ("MC_PITCH_P", 6.5),
        ("MC_YAW_P", 2.8),
        ("MC_ROLLRATE_P", 0.14),
        ("MC_ROLLRATE_I", 0.2),
        ("MC_ROLLRATE_D", 0.003),
        ("MC_PITCHRATE_P", 0.14),
        ("MC_PITCHRATE_I", 0.2),
        ("MC_PITCHRATE_D", 0.003),
        ("MC_YAWRATE_P", 0.2),
        ("MC_YAWRATE_I", 0.1),
        ("IMU_GYRO_CUTOFF", 40.0),
    ],
);

/// Holybro X500 V2, Pixhawk 6C, 4S battery with PM02, ArduCopter 4.5.
const ARDUPILOT_X500: Params = (
    &[
        ("FORMAT_VERSION", 120),
        ("SYSID_MYGCS", 255),
        ("FRAME_CLASS", 1),
        ("FRAME_TYPE", 1),
        ("FLTMODE_CH", 5),
        ("FLTMODE1", 0),
        ("FLTMODE2", 2),
        ("FLTMODE3", 5),
        ("FLTMODE4", 6),
        ("FLTMODE5", 3),
        ("FLTMODE6", 9),
        ("ARMING_CHECK", 1),
        ("FS_THR_ENABLE", 1),
        ("FS_THR_VALUE", 975),
        ("FS_GCS_ENABLE", 0),
        ("FS_EKF_ACTION", 1),
        ("BATT_MONITOR", 4),
        ("BATT_CAPACITY", 5000),
        ("BATT_FS_LOW_ACT", 2),
        ("BATT_FS_CRT_ACT", 1),
        ("RTL_ALT", 1500),
        ("RTL_LOIT_TIME", 5000),
        ("LAND_SPEED", 50),
        ("WPNAV_SPEED", 800),
        ("WPNAV_SPEED_UP", 300),
        ("WPNAV_SPEED_DN", 150),
        ("WPNAV_RADIUS", 200),
        ("WPNAV_ACCEL", 250),
        ("PILOT_SPEED_UP", 250),
        ("ANGLE_MAX", 3000),
        ("MOT_PWM_TYPE", 0),
        ("MOT_PWM_MIN", 1000),
        ("MOT_PWM_MAX", 2000),
        ("SERVO1_FUNCTION", 33),
        ("SERVO2_FUNCTION", 34),
        ("SERVO3_FUNCTION", 35),
        ("SERVO4_FUNCTION", 36),
        ("GPS_TYPE", 1),
        ("GPS_AUTO_CONFIG", 1),
        ("COMPASS_USE", 1),
        ("COMPASS_AUTODEC", 1),
        ("FENCE_ENABLE", 0),
        ("FENCE_ACTION", 1),
        ("FENCE_ALT_MAX", 100),
        ("FENCE_RADIUS", 300),
        ("ESC_CALIBRATION", 0),
        ("LOG_BITMASK", 176_126),
    ],
    &[
        ("BATT_LOW_VOLT", 14.4),
        ("BATT_CRT_VOLT", 13.6),
        ("BATT_VOLT_MULT", 18.0),
        ("BATT_AMP_PERVLT", 36.4),
        ("MOT_SPIN_ARM", 0.1),
        ("MOT_SPIN_MIN", 0.15),
        ("MOT_THST_HOVER", 0.35),
        ("MOT_THST_EXPO", 0.65),
        ("MOT_BAT_VOLT_MAX", 16.8),
        ("MOT_BAT_VOLT_MIN", 13.2),
        ("INS_GYRO_FILTER", 40.0),
        ("INS_ACCEL_FILTER", 20.0),
        ("ATC_ANG_RLL_P", 4.5),
        ("ATC_ANG_PIT_P", 4.5),
        ("ATC_ANG_YAW_P", 4.5),
        ("ATC_RAT_RLL_P", 0.135),
        ("ATC_RAT_RLL_I", 0.135),
        ("ATC_RAT_RLL_D", 0.0036),
        ("ATC_RAT_PIT_P", 0.135),
        ("ATC_RAT_PIT_I", 0.135),
        ("ATC_RAT_PIT_D", 0.0036),
        ("ATC_RAT_YAW_P", 0.18),
        ("ATC_RAT_YAW_I", 0.018),
    ],
);

struct Sim {
    ardupilot: bool,
    armed: bool,
    custom_mode: u32,
    pos: (f64, f64),
    /// Where the vehicle stands at the start: its home and its return point.
    home: (f64, f64),
    alt: f32,
    target: Option<(f64, f64, f32)>,
    heading: f32,
    params: Vec<(String, f32, MavParamType)>,
    mission: Vec<apm::MISSION_ITEM_INT_DATA>,
    fence: Vec<apm::MISSION_ITEM_INT_DATA>,
    rally: Vec<apm::MISSION_ITEM_INT_DATA>,
    /// (list, item count) of the upload in progress.
    mission_upload: Option<(apm::MavMissionType, u16)>,
    mission_index: Option<usize>,
    /// Calibration messages, sent one per second.
    cal_script: VecDeque<MavMessage>,
    /// GPS_RTCM_DATA fragments being joined: (sequence, bytes).
    rtcm: (u8, Vec<u8>),
    /// A camera driver in the autopilot, as ArduPilot has one.
    photos: i32,
    recording_since: Option<Instant>,
    gimbal: (f32, f32),
    /// Commanded ground speed (DO_CHANGE_SPEED), and a factor for a speed error such as wind.
    speed: f64,
    speed_factor: f64,
    /// End of the hold time at the current waypoint.
    hold_until: Option<Instant>,
}

impl Sim {
    fn new(ardupilot: bool, sysid: u32) -> Self {
        let (ints, floats) = if ardupilot { ARDUPILOT_X500 } else { PX4_X500 };
        let int = MavParamType::MAV_PARAM_TYPE_INT32;
        let real = MavParamType::MAV_PARAM_TYPE_REAL32;
        let id = if ardupilot { "SYSID_THISMAV" } else { "MAV_SYS_ID" };
        let mut params: Vec<(String, f32, MavParamType)> = vec![(id.into(), sysid as f32, int)];
        params.extend(ints.iter().map(|(n, v)| (n.to_string(), *v as f32, int)));
        params.extend(floats.iter().map(|(n, v)| (n.to_string(), *v, real)));
        for ch in 1..=8 {
            for (suffix, value) in [("MIN", 1000.0), ("MAX", 2000.0), ("TRIM", 1500.0)] {
                params.push((format!("RC{ch}_{suffix}"), value, real));
            }
        }
        Self {
            photos: 0,
            recording_since: None,
            gimbal: (0.0, 0.0),
            speed: SPEED,
            speed_factor: 1.0,
            hold_until: None,
            ardupilot,
            armed: false,
            custom_mode: if ardupilot { 5 } else { 3 << 16 },
            pos: HOME,
            home: HOME,
            alt: 0.0,
            target: None,
            heading: 0.0,
            params,
            mission: Vec::new(),
            fence: Vec::new(),
            rally: Vec::new(),
            mission_upload: None,
            mission_index: None,
            cal_script: VecDeque::new(),
            rtcm: (0, Vec::new()),
        }
    }

    fn accel_position(&self, pos: f32) -> MavMessage {
        MavMessage::COMMAND_LONG(apm::COMMAND_LONG_DATA {
            command: MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS,
            param1: pos,
            target_system: 255,
            target_component: 190,
            ..Default::default()
        })
    }

    /// Queues what the real firmware reports while calibrating.
    fn start_calibration(&mut self, c: &apm::COMMAND_LONG_DATA) {
        let accel = c.param5 == 1.0;
        if self.ardupilot {
            if accel {
                self.cal_script
                    .push_back(self.text("Place vehicle level and press any key."));
                self.cal_script.push_back(self.accel_position(1.0));
            }
            return;
        }
        if c.param7 == 1.0 {
            for text in [
                "[cal] calibration started: 2 esc",
                "[cal] Connect battery now",
                "[cal] Battery connected",
                "[cal] calibration done: esc",
            ] {
                self.cal_script.push_back(self.text(text));
            }
            return;
        }
        let sensor = if accel {
            "accel"
        } else if c.param2 == 1.0 {
            "mag"
        } else {
            "gyro"
        };
        let mut script = vec![format!("[cal] calibration started: 2 {sensor}")];
        if accel || sensor == "mag" {
            script.push("[cal] pending: back front left right up down".into());
            for (i, side) in ["down", "left", "right"].iter().enumerate() {
                script.push(format!("[cal] {side} orientation detected"));
                script.push(format!("[cal] progress {}", (i + 1) * 16));
                script.push(format!("[cal] {side} side done, rotate to a different side"));
            }
        } else {
            script.push("[cal] progress 50".into());
            script.push(format!("[cal] calibration done: {sensor}"));
        }
        for text in script {
            self.cal_script.push_back(self.text(&text));
        }
    }

    fn wire_value(&self, i: usize) -> f32 {
        let (_, v, t) = &self.params[i];
        if !self.ardupilot && *t == MavParamType::MAV_PARAM_TYPE_INT32 {
            f32::from_bits(*v as i32 as u32)
        } else {
            *v
        }
    }

    fn param_value(&self, i: usize) -> MavMessage {
        let (name, _, ptype) = &self.params[i];
        MavMessage::PARAM_VALUE(apm::PARAM_VALUE_DATA {
            param_value: self.wire_value(i),
            param_count: self.params.len() as u16,
            param_index: i as u16,
            param_id: name.as_str().into(),
            param_type: *ptype,
        })
    }

    fn text(&self, text: &str) -> MavMessage {
        MavMessage::STATUSTEXT(apm::STATUSTEXT_DATA {
            severity: apm::MavSeverity::MAV_SEVERITY_INFO,
            text: text.into(),
            ..Default::default()
        })
    }

    fn list(&mut self, kind: apm::MavMissionType) -> &mut Vec<apm::MISSION_ITEM_INT_DATA> {
        match kind {
            apm::MavMissionType::MAV_MISSION_TYPE_FENCE => &mut self.fence,
            apm::MavMissionType::MAV_MISSION_TYPE_RALLY => &mut self.rally,
            _ => &mut self.mission,
        }
    }

    /// Goes to mission item `i`: speed changes take effect at once, the next navigation item becomes the target.
    fn enter(&mut self, mut i: usize) {
        while let Some(item) = self
            .mission
            .get(i)
            .filter(|it| it.command == MavCmd::MAV_CMD_DO_CHANGE_SPEED)
        {
            if item.param2 > 0.0 {
                self.speed = item.param2 as f64;
            }
            i += 1;
        }
        self.mission_index = (i < self.mission.len()).then_some(i);
        self.target = self.mission_target(i);
        self.hold_until = None;
    }

    fn mission_target(&self, i: usize) -> Option<(f64, f64, f32)> {
        let item = self.mission.get(i)?;
        let (lat, lon) = if item.x == 0 && item.y == 0 {
            self.pos
        } else {
            (item.x as f64 / 1e7, item.y as f64 / 1e7)
        };
        let alt = match item.command {
            MavCmd::MAV_CMD_NAV_LAND => 0.0,
            MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH => return Some((self.home.0, self.home.1, 0.0)),
            _ => item.z,
        };
        Some((lat, lon, alt))
    }

    fn handle(&mut self, msg: MavMessage) -> Vec<MavMessage> {
        let mut out = Vec::new();
        let ack = |command, result| {
            MavMessage::COMMAND_ACK(apm::COMMAND_ACK_DATA {
                command,
                result,
                ..Default::default()
            })
        };
        match msg {
            MavMessage::GPS_RTCM_DATA(d) => {
                let chunk = &d.data[..(d.len as usize).min(180)];
                let (fragmented, fragment, sequence) = (d.flags & 1 == 1, (d.flags >> 1) & 3, d.flags >> 3);
                if !fragmented {
                    rtcm_received(chunk);
                } else {
                    if fragment == 0 || self.rtcm.0 != sequence {
                        self.rtcm = (sequence, Vec::new());
                    }
                    self.rtcm.1.extend_from_slice(chunk);
                    if chunk.len() < 180 || fragment == 3 {
                        rtcm_received(&std::mem::take(&mut self.rtcm.1));
                    }
                }
            }
            MavMessage::LOG_REQUEST_LIST(_) => {
                for (i, size) in LOG_SIZES.iter().enumerate() {
                    out.push(MavMessage::LOG_ENTRY(apm::LOG_ENTRY_DATA {
                        time_utc: 1_796_200_000 + i as u32 * 3600,
                        size: *size,
                        id: i as u16 + 1,
                        num_logs: LOG_SIZES.len() as u16,
                        last_log_num: LOG_SIZES.len() as u16,
                    }));
                }
            }
            MavMessage::LOG_REQUEST_DATA(r) => {
                let Some(&size) = LOG_SIZES.get(r.id as usize - 1) else {
                    return out;
                };
                let end = (r.ofs as u64 + r.count as u64).min(size as u64) as u32;
                for ofs in (r.ofs..end).step_by(90) {
                    let count = (end - ofs).min(90);
                    let mut data = [0u8; 90];
                    for (k, b) in data.iter_mut().take(count as usize).enumerate() {
                        *b = ((ofs as usize + k) * 7 + r.id as usize) as u8;
                    }
                    out.push(MavMessage::LOG_DATA(apm::LOG_DATA_DATA {
                        ofs,
                        id: r.id,
                        count: count as u8,
                        data,
                    }));
                }
            }
            MavMessage::PARAM_REQUEST_LIST(_) => out.extend((0..self.params.len()).map(|i| self.param_value(i))),
            MavMessage::PARAM_REQUEST_READ(r) if r.param_index >= 0 => {
                if (r.param_index as usize) < self.params.len() {
                    out.push(self.param_value(r.param_index as usize));
                }
            }
            MavMessage::PARAM_SET(s) => {
                let name = s.param_id.to_str().unwrap_or_default();
                if let Some(i) = self.params.iter().position(|(n, _, _)| n == name) {
                    let bytewise = !self.ardupilot && self.params[i].2 == MavParamType::MAV_PARAM_TYPE_INT32;
                    self.params[i].1 = if bytewise {
                        s.param_value.to_bits() as i32 as f32
                    } else {
                        s.param_value
                    };
                    out.push(self.param_value(i));
                }
            }
            MavMessage::MISSION_COUNT(c) => {
                *self.list(c.mission_type) = Vec::with_capacity(c.count as usize);
                self.mission_upload = Some((c.mission_type, c.count));
                out.push(mission_request(0, c.mission_type));
            }
            // A repeated item (a resend after a lost request) is not stored twice.
            MavMessage::MISSION_ITEM_INT(item)
                if self
                    .mission_upload
                    .is_some_and(|(k, _)| k == item.mission_type && item.seq as usize == self.list(k).len()) =>
            {
                let (kind, count) = self.mission_upload.unwrap_or_default();
                let list = self.list(kind);
                list.push(item);
                let seq = list.len() as u16;
                if seq == count {
                    self.mission_upload = None;
                    out.push(mission_ack(kind));
                    out.push(self.text(&format!("{kind:?} received: {count} items")));
                } else {
                    out.push(mission_request(seq, kind));
                }
            }
            MavMessage::MISSION_REQUEST_LIST(r) => {
                out.push(MavMessage::MISSION_COUNT(apm::MISSION_COUNT_DATA {
                    count: self.list(r.mission_type).len() as u16,
                    target_system: 255,
                    target_component: 190,
                    mission_type: r.mission_type,
                    ..Default::default()
                }));
            }
            MavMessage::MISSION_REQUEST_INT(r) => {
                if let Some(item) = self.list(r.mission_type).get(r.seq as usize) {
                    out.push(MavMessage::MISSION_ITEM_INT(item.clone()));
                }
            }
            MavMessage::MISSION_CLEAR_ALL(c) => {
                self.list(c.mission_type).clear();
                out.push(mission_ack(c.mission_type));
            }
            MavMessage::COMMAND_LONG(c) => {
                let result = match c.command {
                    MavCmd::MAV_CMD_COMPONENT_ARM_DISARM => {
                        self.armed = c.param1 > 0.5;
                        out.push(self.text(if self.armed { "Armed" } else { "Disarmed" }));
                        apm::MavResult::MAV_RESULT_ACCEPTED
                    }
                    MavCmd::MAV_CMD_DO_SET_MODE => {
                        self.custom_mode = if self.ardupilot {
                            c.param2 as u32
                        } else {
                            ((c.param2 as u32) << 16) | ((c.param3 as u32) << 24)
                        };
                        apm::MavResult::MAV_RESULT_ACCEPTED
                    }
                    MavCmd::MAV_CMD_NAV_TAKEOFF if self.armed => {
                        let alt = if self.ardupilot { c.param7 } else { c.param7 - HOME_AMSL };
                        self.target = Some((self.pos.0, self.pos.1, alt));
                        out.push(self.text(&format!("Taking off to {alt:.0} m")));
                        apm::MavResult::MAV_RESULT_ACCEPTED
                    }
                    MavCmd::MAV_CMD_NAV_LAND => {
                        self.target = Some((self.pos.0, self.pos.1, 0.0));
                        apm::MavResult::MAV_RESULT_ACCEPTED
                    }
                    MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH => {
                        self.mission_index = None;
                        self.target = Some((self.home.0, self.home.1, 0.0));
                        apm::MavResult::MAV_RESULT_ACCEPTED
                    }
                    MavCmd::MAV_CMD_MISSION_START if self.armed && !self.mission.is_empty() => {
                        let first = usize::from(self.ardupilot);
                        // Auto on ArduCopter, Mission on PX4.
                        self.custom_mode = if self.ardupilot { 3 } else { (4 << 16) | (4 << 24) };
                        self.speed = SPEED;
                        self.enter(first);
                        out.push(self.text("Mission started"));
                        apm::MavResult::MAV_RESULT_ACCEPTED
                    }
                    MavCmd::MAV_CMD_DO_CHANGE_SPEED if c.param2 > 0.0 => {
                        self.speed = c.param2 as f64;
                        apm::MavResult::MAV_RESULT_ACCEPTED
                    }
                    MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION if !self.armed => {
                        self.start_calibration(&c);
                        apm::MavResult::MAV_RESULT_ACCEPTED
                    }
                    MavCmd::MAV_CMD_DO_MOTOR_TEST if !self.armed => {
                        out.push(self.text(&format!("Motor {} at {:.0} %", c.param1, c.param3)));
                        apm::MavResult::MAV_RESULT_ACCEPTED
                    }
                    MavCmd::MAV_CMD_IMAGE_START_CAPTURE => {
                        self.photos += 1;
                        out.push(self.text("Photo taken"));
                        apm::MavResult::MAV_RESULT_ACCEPTED
                    }
                    MavCmd::MAV_CMD_VIDEO_START_CAPTURE | MavCmd::MAV_CMD_VIDEO_STOP_CAPTURE => {
                        let started = c.command == MavCmd::MAV_CMD_VIDEO_START_CAPTURE;
                        self.recording_since = started.then(Instant::now);
                        out.push(self.text(if started { "Recording" } else { "Recording stopped" }));
                        apm::MavResult::MAV_RESULT_ACCEPTED
                    }
                    MavCmd::MAV_CMD_REQUEST_MESSAGE if c.param1 == 259.0 => {
                        let text = |s: &str| {
                            let mut b = [0u8; 32];
                            b[..s.len()].copy_from_slice(s.as_bytes());
                            b
                        };
                        out.push(MavMessage::CAMERA_INFORMATION(apm::CAMERA_INFORMATION_DATA {
                            vendor_name: text("Sim"),
                            model_name: text("Cam 4K"),
                            ..Default::default()
                        }));
                        apm::MavResult::MAV_RESULT_ACCEPTED
                    }
                    MavCmd::MAV_CMD_REQUEST_MESSAGE if c.param1 == 262.0 => {
                        out.push(MavMessage::CAMERA_CAPTURE_STATUS(apm::CAMERA_CAPTURE_STATUS_DATA {
                            video_status: u8::from(self.recording_since.is_some()),
                            recording_time_ms: self.recording_since.map_or(0, |t| t.elapsed().as_millis() as u32),
                            available_capacity: 30_000.0,
                            image_count: self.photos,
                            ..Default::default()
                        }));
                        apm::MavResult::MAV_RESULT_ACCEPTED
                    }
                    MavCmd::MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW => {
                        self.gimbal = (c.param1, c.param2);
                        out.push(self.text(&format!("Gimbal pitch {:.0}°, yaw {:.0}°", c.param1, c.param2)));
                        apm::MavResult::MAV_RESULT_ACCEPTED
                    }
                    MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS => {
                        let next = c.param1 + 1.0;
                        let msg = if next > 6.0 {
                            self.accel_position(16_777_215.0)
                        } else {
                            self.accel_position(next)
                        };
                        self.cal_script.push_back(msg);
                        apm::MavResult::MAV_RESULT_ACCEPTED
                    }
                    _ => apm::MavResult::MAV_RESULT_DENIED,
                };
                out.push(ack(c.command, result));
            }
            _ => {}
        }
        out
    }

    fn step(&mut self, dt: f64) -> Vec<MavMessage> {
        let mut out = Vec::new();
        let Some((lat, lon, alt)) = self.target else {
            return out;
        };
        let dn = (lat - self.pos.0) * METERS_PER_DEG;
        let de = (lon - self.pos.1) * METERS_PER_DEG * self.pos.0.to_radians().cos();
        let dist = (dn * dn + de * de).sqrt();
        if dist > 0.5 {
            let step = (self.speed * self.speed_factor * dt).min(dist);
            self.pos.0 += dn / dist * step / METERS_PER_DEG;
            self.pos.1 += de / dist * step / (METERS_PER_DEG * self.pos.0.to_radians().cos());
            self.heading = de.atan2(dn).to_degrees().rem_euclid(360.0) as f32;
        }
        let dz = alt - self.alt;
        self.alt += dz.signum() * (3.0 * dt as f32).min(dz.abs());
        if dist <= 0.5 && dz.abs() < 0.2 {
            match self.mission_index {
                Some(i) if i + 1 < self.mission.len() => {
                    let hold = self.mission[i].param1;
                    if self.mission[i].command == MavCmd::MAV_CMD_NAV_WAYPOINT && hold > 0.0 {
                        let until = *self
                            .hold_until
                            .get_or_insert(Instant::now() + Duration::from_secs_f32(hold));
                        if Instant::now() < until {
                            return out;
                        }
                    }
                    self.enter(i + 1);
                }
                _ => {
                    self.mission_index = None;
                    self.target = None;
                    if self.alt < 0.2 && self.armed {
                        self.armed = false;
                        out.push(self.text("Landed, disarmed"));
                    }
                }
            }
        }
        out
    }

    fn telemetry(&self, t: f32) -> Vec<MavMessage> {
        let mut out = self.telemetry_base(t);
        if let Some(i) = self.mission_index {
            out.push(MavMessage::MISSION_CURRENT(apm::MISSION_CURRENT_DATA {
                seq: i as u16,
                ..Default::default()
            }));
        }
        out
    }

    fn telemetry_base(&self, t: f32) -> Vec<MavMessage> {
        let (roll, pitch) = if self.target.is_some() {
            (0.08 * (t * 0.7).sin(), -0.12)
        } else {
            (0.0, 0.0)
        };
        vec![
            MavMessage::ATTITUDE(apm::ATTITUDE_DATA {
                roll,
                pitch,
                yaw: self.heading.to_radians(),
                // The measured rate lags the target a little and overshoots it, as a real vehicle does.
                rollspeed: 0.77 * ((t - 0.08) * 2.0).sin(),
                pitchspeed: 0.4 * ((t - 0.1) * 1.3).sin(),
                ..Default::default()
            }),
            MavMessage::GIMBAL_DEVICE_ATTITUDE_STATUS(apm::GIMBAL_DEVICE_ATTITUDE_STATUS_DATA {
                q: {
                    let (p, y) = (self.gimbal.0.to_radians() / 2.0, self.gimbal.1.to_radians() / 2.0);
                    [
                        p.cos() * y.cos(),
                        -p.sin() * y.sin(),
                        p.sin() * y.cos(),
                        p.cos() * y.sin(),
                    ]
                },
                ..Default::default()
            }),
            MavMessage::ATTITUDE_TARGET(apm::ATTITUDE_TARGET_DATA {
                body_roll_rate: 0.7 * (t * 2.0).sin(),
                body_pitch_rate: 0.35 * (t * 1.3).sin(),
                ..Default::default()
            }),
            MavMessage::GLOBAL_POSITION_INT(apm::GLOBAL_POSITION_INT_DATA {
                lat: (self.pos.0 * 1e7) as i32,
                lon: (self.pos.1 * 1e7) as i32,
                alt: ((HOME_AMSL + self.alt) * 1000.0) as i32,
                relative_alt: (self.alt * 1000.0) as i32,
                hdg: (self.heading * 100.0) as u16,
                ..Default::default()
            }),
            MavMessage::VFR_HUD(apm::VFR_HUD_DATA {
                groundspeed: if self.target.is_some() {
                    (self.speed * self.speed_factor) as f32
                } else {
                    0.0
                },
                ..Default::default()
            }),
            MavMessage::GPS_RAW_INT(apm::GPS_RAW_INT_DATA {
                fix_type: apm::GpsFixType::GPS_FIX_TYPE_3D_FIX,
                satellites_visible: 14,
                eph: 80,
                h_acc: 900,
                v_acc: 1400,
                ..Default::default()
            }),
            MavMessage::GPS_STATUS(apm::GPS_STATUS_DATA {
                satellites_visible: 14,
                satellite_prn: std::array::from_fn(|i| {
                    [2, 5, 7, 9, 13, 15, 18, 20, 23, 27, 66, 72, 81, 88, 0, 0, 0, 0, 0, 0][i]
                }),
                satellite_used: std::array::from_fn(|i| u8::from(i < 11)),
                satellite_snr: std::array::from_fn(|i| (48 - (i as f32 * 2.5) as u8 + (t as u8 % 3)).max(12)),
                ..Default::default()
            }),
            MavMessage::SYS_STATUS(apm::SYS_STATUS_DATA {
                voltage_battery: 16200,
                current_battery: 1250,
                battery_remaining: 76,
                ..Default::default()
            }),
            adsb(0xA1B2C3, "DLH4AB", t * 0.05, 600.0, 120.0),
            adsb(0x3C6544, "SWR12", t * 0.02 + 2.0, 2500.0, 900.0),
            MavMessage::RC_CHANNELS(apm::RC_CHANNELS_DATA {
                chan1_raw: (1500.0 + 400.0 * (t * 0.9).sin()) as u16,
                chan2_raw: (1500.0 + 400.0 * (t * 0.6).cos()) as u16,
                chan3_raw: (1100.0 + 300.0 * (t * 0.3).sin().abs()) as u16,
                chan4_raw: 1500,
                chan5_raw: 1550,
                chan6_raw: 1000,
                chan7_raw: 2000,
                chan8_raw: 1500,
                chancount: 8,
                rssi: 200,
                ..Default::default()
            }),
        ]
    }

    fn heartbeat(&self) -> MavMessage {
        let mut base_mode = apm::MavModeFlag::MAV_MODE_FLAG_CUSTOM_MODE_ENABLED;
        if self.armed {
            base_mode |= apm::MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED;
        }
        MavMessage::HEARTBEAT(apm::HEARTBEAT_DATA {
            custom_mode: self.custom_mode,
            mavtype: apm::MavType::MAV_TYPE_QUADROTOR,
            autopilot: if self.ardupilot {
                apm::MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA
            } else {
                apm::MavAutopilot::MAV_AUTOPILOT_PX4
            },
            base_mode,
            system_status: apm::MavState::MAV_STATE_ACTIVE,
            mavlink_version: 3,
        })
    }
}

const LOG_SIZES: [u32; 3] = [40_000, 120_000, 9_000];

/// An aircraft circling home at `radius` metres, `above` metres over home.
fn adsb(icao: u32, callsign: &str, angle: f32, radius: f64, above: f32) -> MavMessage {
    let (sin, cos) = (angle as f64).sin_cos();
    MavMessage::ADSB_VEHICLE(apm::ADSB_VEHICLE_DATA {
        ICAO_address: icao,
        lat: ((HOME.0 + radius * cos / METERS_PER_DEG) * 1e7) as i32,
        lon: ((HOME.1 + radius * sin / (METERS_PER_DEG * HOME.0.to_radians().cos())) * 1e7) as i32,
        altitude: ((HOME_AMSL + above) * 1000.0) as i32,
        heading: (((angle.to_degrees() + 90.0).rem_euclid(360.0)) * 100.0) as u16,
        callsign: callsign.into(),
        ..Default::default()
    })
}

/// Starts one simulated vehicle for each entry of `ardupilot` (true: ArduCopter, false: PX4), with the system
/// IDs from `first` up. Vehicle i flies (1 − i × `speed_error`) of the commanded speed, as with a head wind.
/// The vehicles stop when `stop` is set.
pub fn start(
    address: &str,
    first: u32,
    ardupilot: &[bool],
    speed_error: f64,
    stop: &Arc<AtomicBool>,
) -> Vec<std::thread::JoinHandle<std::io::Result<()>>> {
    (0..ardupilot.len())
        .map(|i| {
            let (address, stop, ap) = (address.to_string(), stop.clone(), ardupilot[i]);
            let factor = 1.0 - speed_error * i as f64;
            std::thread::spawn(move || run(&address, first + i as u32, i, ap, factor, &stop))
        })
        .collect()
}

/// One vehicle with its own connection.
fn run(
    address: &str,
    sysid: u32,
    index: usize,
    ardupilot: bool,
    speed_factor: f64,
    stop: &AtomicBool,
) -> std::io::Result<()> {
    let conn = mavlink::connect::<MavMessage>(address)?;
    let mut header = mavlink::MavHeader {
        system_id: sysid,
        component_id: 1,
        sequence: 0,
    };
    let mut sim = Sim::new(ardupilot, sysid);
    sim.speed_factor = speed_factor;
    sim.pos.1 += index as f64 * SPACING_M / (METERS_PER_DEG * HOME.0.to_radians().cos());
    sim.home = sim.pos;
    println!(
        "simulating {} quad, system {sysid}, on {address}",
        if ardupilot { "ArduPilot" } else { "PX4" }
    );

    let start = Instant::now();
    let mut last_hb = Instant::now() - Duration::from_secs(1);
    let mut last_tick = Instant::now();
    let mut greeted = false;
    while !stop.load(Ordering::Relaxed) {
        while let Ok((_, msg)) = conn.try_recv() {
            // The ground station sends to all vehicles; each one answers only its own messages.
            if msg.target_system_id().is_some_and(|t| t != 0 && t as u32 != sysid) {
                continue;
            }
            for reply in sim.handle(msg) {
                let _ = conn.send(&header, &reply);
                header.sequence = header.sequence.wrapping_add(1);
            }
        }
        let dt = last_tick.elapsed().as_secs_f64();
        last_tick = Instant::now();
        let mut out = sim.step(dt);
        out.extend(sim.telemetry(start.elapsed().as_secs_f32()));
        if last_hb.elapsed() >= Duration::from_secs(1) {
            last_hb = Instant::now();
            out.push(sim.heartbeat());
            if start.elapsed() > Duration::from_secs(2) && !greeted {
                greeted = true;
                let firmware = if ardupilot { "ArduPilot" } else { "PX4" };
                out.push(sim.text(&format!("System {sysid} ready ({firmware})")));
            }
            out.extend(sim.cal_script.pop_front());
            out.push(MavMessage::HOME_POSITION(apm::HOME_POSITION_DATA {
                latitude: (sim.home.0 * 1e7) as i32,
                longitude: (sim.home.1 * 1e7) as i32,
                ..Default::default()
            }));
        }
        for msg in out {
            let _ = conn.send(&header, &msg);
            header.sequence = header.sequence.wrapping_add(1);
        }
        std::thread::sleep(Duration::from_millis(50));
    }
    Ok(())
}

/// Prints a joined RTCM3 frame with its type and the result of its length check.
fn rtcm_received(frame: &[u8]) {
    if let [0xd3, a, b, t0, t1, ..] = frame {
        let length_ok = frame.len() == 3 + ((((*a & 3) as usize) << 8) | *b as usize) + 3;
        let kind = ((*t0 as u16) << 4) | (*t1 as u16 >> 4);
        println!(
            "RTCM {kind}: {} bytes, length {}",
            frame.len(),
            if length_ok { "ok" } else { "WRONG" }
        );
    }
}

fn mission_request(seq: u16, mission_type: apm::MavMissionType) -> MavMessage {
    MavMessage::MISSION_REQUEST_INT(apm::MISSION_REQUEST_INT_DATA {
        seq,
        target_system: 255,
        target_component: 190,
        mission_type,
    })
}

fn mission_ack(mission_type: apm::MavMissionType) -> MavMessage {
    MavMessage::MISSION_ACK(apm::MISSION_ACK_DATA {
        target_system: 255,
        target_component: 190,
        mavtype: apm::MavMissionResult::MAV_MISSION_ACCEPTED,
        mission_type,
        ..Default::default()
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn x500_parameters_are_unique_and_carry_the_system_id() {
        for (ardupilot, id) in [(false, "MAV_SYS_ID"), (true, "SYSID_THISMAV")] {
            let sim = Sim::new(ardupilot, 7);
            let mut names: Vec<&str> = sim.params.iter().map(|p| p.0.as_str()).collect();
            names.sort_unstable();
            let count = names.len();
            names.dedup();
            assert_eq!(names.len(), count, "a parameter name is repeated");
            assert!(sim.params.iter().any(|p| p.0 == id && p.1 == 7.0));
            assert_eq!(sim.params.iter().any(|p| p.0 == "SYS_AUTOSTART"), !ardupilot);
        }
    }
}
