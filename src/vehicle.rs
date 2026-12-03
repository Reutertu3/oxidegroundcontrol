use std::collections::VecDeque;
use std::time::{Duration, Instant};

use mavlink::MavHeader;
use mavlink::dialects::ardupilotmega::{self as apm, MavMessage};

const TRAIL_MAX: usize = 2000;
const MESSAGES_MAX: usize = 500;
const LINK_TIMEOUT: Duration = Duration::from_secs(3);

#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub enum Firmware {
    #[default]
    Generic,
    Px4,
    ArduPilot,
}

/// MAVLink address of the vehicle's autopilot component.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Target {
    pub system: u8,
    pub component: u8,
}

pub struct Message {
    pub severity: apm::MavSeverity,
    pub text: String,
    pub at: Instant,
}

#[derive(Default)]
pub struct Vehicle {
    pub target: Option<Target>,
    pub last_heartbeat: Option<Instant>,
    pub firmware: Firmware,
    pub mav_type: apm::MavType,
    /// Firmware version (major, minor, patch), from AUTOPILOT_VERSION.
    pub version: Option<(u8, u8, u8)>,
    pub armed: bool,
    pub custom_mode: u32,
    pub roll_deg: f32,
    pub pitch_deg: f32,
    pub heading_deg: f32,
    /// (lat, lon) in degrees.
    pub position: Option<(f64, f64)>,
    pub home: Option<(f64, f64)>,
    pub alt_rel_m: f32,
    pub alt_amsl_m: f32,
    pub ground_speed: f32,
    pub climb_rate: f32,
    pub gps_fix: apm::GpsFixType,
    pub satellites: u8,
    /// Horizontal dilution of precision.
    pub hdop: Option<f32>,
    /// Horizontal and vertical accuracy in metres, if the GPS sends them.
    pub gps_accuracy: Option<(f32, f32)>,
    /// From GPS_STATUS, which not all autopilots send.
    pub sky: Vec<Satellite>,
    /// Sequence number of the mission item the vehicle flies to (MISSION_CURRENT). ArduPilot counts home as 0.
    pub mission_current: Option<u16>,
    pub battery_pct: Option<u8>,
    pub battery_v: Option<f32>,
    pub battery_a: Option<f32>,
    /// Raw RC input in microseconds, one entry per received channel.
    pub rc: Vec<u16>,
    pub trail: VecDeque<(f64, f64)>,
    pub messages: VecDeque<Message>,
    pub rates: RateTrace,
    pub camera: Option<Camera>,
    /// Gimbal (pitch, yaw) in degrees, from GIMBAL_DEVICE_ATTITUDE_STATUS.
    pub gimbal: Option<(f32, f32)>,
}

/// A MAVLink camera: a component of its own, or the autopilot with a camera driver.
#[derive(Clone, Default, PartialEq, Debug)]
pub struct Camera {
    pub component: u8,
    pub name: String,
    /// From CAMERA_CAPTURE_STATUS.
    pub recording_s: Option<f32>,
    pub images: i32,
    pub free_mib: Option<f32>,
}

/// How long the tuning graph looks back.
pub const RATE_WINDOW: Duration = Duration::from_secs(10);

/// Body rates in deg/s for roll, pitch and yaw. PX4: ATTITUDE and ATTITUDE_TARGET. ArduPilot: PID_TUNING.
#[derive(Default)]
pub struct RateTrace {
    pub measured: [VecDeque<(Instant, f32)>; 3],
    pub target: [VecDeque<(Instant, f32)>; 3],
}

impl RateTrace {
    fn push(series: &mut VecDeque<(Instant, f32)>, now: Instant, value: f32) {
        while series
            .front()
            .is_some_and(|(t, _)| now.duration_since(*t) > RATE_WINDOW)
        {
            series.pop_front();
        }
        series.push_back((now, value));
    }
}

const fn px4_mode(main: u32, sub: u32) -> u32 {
    (main << 16) | (sub << 24)
}

const PX4_MODES: &[(&str, u32)] = &[
    ("Manual", px4_mode(1, 0)),
    ("Stabilized", px4_mode(7, 0)),
    ("Acro", px4_mode(5, 0)),
    ("Altitude", px4_mode(2, 0)),
    ("Position", px4_mode(3, 0)),
    ("Offboard", px4_mode(6, 0)),
    ("Hold", px4_mode(4, 3)),
    ("Mission", px4_mode(4, 4)),
    ("Return", px4_mode(4, 5)),
    ("Land", px4_mode(4, 6)),
    ("Takeoff", px4_mode(4, 2)),
    ("Follow Me", px4_mode(4, 8)),
    ("Precision Land", px4_mode(4, 9)),
];

const COPTER_MODES: &[(&str, u32)] = &[
    ("Stabilize", 0),
    ("Acro", 1),
    ("AltHold", 2),
    ("Auto", 3),
    ("Guided", 4),
    ("Loiter", 5),
    ("RTL", 6),
    ("Circle", 7),
    ("Land", 9),
    ("Drift", 11),
    ("Sport", 13),
    ("Flip", 14),
    ("AutoTune", 15),
    ("PosHold", 16),
    ("Brake", 17),
    ("Throw", 18),
    ("Guided NoGPS", 20),
    ("Smart RTL", 21),
    ("FlowHold", 22),
    ("Follow", 23),
    ("ZigZag", 24),
    ("Auto RTL", 27),
];

const PLANE_MODES: &[(&str, u32)] = &[
    ("Manual", 0),
    ("Circle", 1),
    ("Stabilize", 2),
    ("Training", 3),
    ("Acro", 4),
    ("FBWA", 5),
    ("FBWB", 6),
    ("Cruise", 7),
    ("Autotune", 8),
    ("Auto", 10),
    ("RTL", 11),
    ("Loiter", 12),
    ("Takeoff", 13),
    ("Guided", 15),
    ("QStabilize", 17),
    ("QHover", 18),
    ("QLoiter", 19),
    ("QLand", 20),
    ("QRTL", 21),
    ("QAutotune", 22),
    ("QAcro", 23),
    ("Thermal", 24),
];

const ROVER_MODES: &[(&str, u32)] = &[
    ("Manual", 0),
    ("Acro", 1),
    ("Steering", 3),
    ("Hold", 4),
    ("Loiter", 5),
    ("Follow", 6),
    ("Simple", 7),
    ("Auto", 10),
    ("RTL", 11),
    ("Smart RTL", 12),
    ("Guided", 15),
];

const SUB_MODES: &[(&str, u32)] = &[
    ("Stabilize", 0),
    ("Acro", 1),
    ("AltHold", 2),
    ("Auto", 3),
    ("Guided", 4),
    ("Circle", 7),
    ("Surface", 9),
    ("PosHold", 16),
    ("Manual", 19),
];

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Frame {
    Copter,
    Plane,
    Rover,
    Sub,
    Other,
}

fn frame_of(mav_type: apm::MavType) -> Frame {
    match mav_type as u32 {
        2 | 3 | 4 | 13 | 14 | 15 | 29 | 35 => Frame::Copter,
        1 | 19..=25 => Frame::Plane,
        10 | 11 => Frame::Rover,
        12 => Frame::Sub,
        _ => Frame::Other,
    }
}

/// One satellite in view of a GPS receiver.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Satellite {
    /// One-letter GNSS code (G, R, E, C, S, J), or empty if unknown.
    pub system: &'static str,
    pub id: u8,
    /// Signal-to-noise ratio (C/N0) in dB-Hz.
    pub snr: u8,
    /// The receiver uses it for the solution.
    pub used: bool,
}

fn clean(name: impl std::fmt::Debug, prefix: &str) -> String {
    format!("{name:?}").trim_start_matches(prefix).replace('_', " ")
}

impl Firmware {
    pub fn of(autopilot: apm::MavAutopilot) -> Self {
        match autopilot {
            apm::MavAutopilot::MAV_AUTOPILOT_PX4 => Firmware::Px4,
            apm::MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA => Firmware::ArduPilot,
            _ => Firmware::Generic,
        }
    }
}

impl Vehicle {
    pub fn connected(&self) -> bool {
        self.last_heartbeat.is_some_and(|t| t.elapsed() < LINK_TIMEOUT)
    }

    pub fn type_name(&self) -> String {
        let name = clean(self.mav_type, "MAV_TYPE_").to_lowercase();
        let mut chars = name.chars();
        chars
            .next()
            .map(|c| c.to_uppercase().chain(chars).collect())
            .unwrap_or_default()
    }

    pub fn firmware_name(&self) -> &'static str {
        match self.firmware {
            Firmware::Px4 => "PX4",
            Firmware::ArduPilot => "ArduPilot",
            Firmware::Generic => "MAVLink",
        }
    }

    /// ArduCopter and ArduSub fly MAV_CMD_NAV_SPLINE_WAYPOINT. PX4, ArduPlane and Rover do not.
    pub fn native_splines(&self) -> bool {
        use apm::MavType::*;
        self.firmware == Firmware::ArduPilot
            && matches!(
                self.mav_type,
                MAV_TYPE_QUADROTOR
                    | MAV_TYPE_HEXAROTOR
                    | MAV_TYPE_OCTOROTOR
                    | MAV_TYPE_TRICOPTER
                    | MAV_TYPE_COAXIAL
                    | MAV_TYPE_HELICOPTER
                    | MAV_TYPE_DECAROTOR
                    | MAV_TYPE_DODECAROTOR
                    | MAV_TYPE_SUBMARINE
            )
    }

    pub fn gps_name(&self) -> &'static str {
        use apm::GpsFixType::*;
        match self.gps_fix {
            GPS_FIX_TYPE_NO_GPS => "No GPS",
            GPS_FIX_TYPE_NO_FIX => "No fix",
            GPS_FIX_TYPE_2D_FIX => "2D fix",
            GPS_FIX_TYPE_3D_FIX => "3D fix",
            GPS_FIX_TYPE_DGPS => "DGPS",
            GPS_FIX_TYPE_RTK_FLOAT => "RTK float",
            GPS_FIX_TYPE_RTK_FIXED => "RTK fixed",
            GPS_FIX_TYPE_STATIC => "Static",
            GPS_FIX_TYPE_PPP => "PPP",
        }
    }

    pub fn is_copter(&self) -> bool {
        frame_of(self.mav_type) == Frame::Copter
    }

    /// Flight modes the user can select, as (name, custom_mode).
    pub fn modes(&self) -> &'static [(&'static str, u32)] {
        match (self.firmware, frame_of(self.mav_type)) {
            (Firmware::Px4, _) => PX4_MODES,
            (Firmware::ArduPilot, Frame::Copter) => COPTER_MODES,
            (Firmware::ArduPilot, Frame::Plane) => PLANE_MODES,
            (Firmware::ArduPilot, Frame::Rover) => ROVER_MODES,
            (Firmware::ArduPilot, Frame::Sub) => SUB_MODES,
            _ => &[],
        }
    }

    /// The vehicle flies its mission: Mission on PX4, Auto on ArduPilot.
    pub fn in_mission(&self) -> bool {
        matches!(self.mode_name().as_str(), "Mission" | "Auto")
    }

    pub fn mode_name(&self) -> String {
        let modes = self.modes();
        let lookup = |mode: u32| modes.iter().find(|(_, m)| *m == mode).map(|(n, _)| n.to_string());
        let px4_main_only = self.custom_mode & 0x00ff_0000;
        lookup(self.custom_mode)
            .or_else(|| {
                (self.firmware == Firmware::Px4)
                    .then(|| lookup(px4_main_only))
                    .flatten()
            })
            .unwrap_or_else(|| format!("Mode {}", self.custom_mode))
    }

    pub fn log(&mut self, severity: apm::MavSeverity, text: impl Into<String>) {
        self.messages.push_back(Message {
            severity,
            text: text.into(),
            at: Instant::now(),
        });
        if self.messages.len() > MESSAGES_MAX {
            self.messages.pop_front();
        }
    }

    /// Updates state from a received message. Locks onto the first autopilot that sends a heartbeat.
    pub fn apply(&mut self, header: &MavHeader, msg: &MavMessage) {
        let Ok(system) = u8::try_from(header.system_id) else {
            return;
        };
        if let MavMessage::HEARTBEAT(hb) = msg {
            let is_autopilot =
                hb.autopilot != apm::MavAutopilot::MAV_AUTOPILOT_INVALID && hb.mavtype != apm::MavType::MAV_TYPE_GCS;
            let source = Target {
                system,
                component: header.component_id,
            };
            if !is_autopilot || self.target.is_some_and(|t| t != source) {
                return;
            }
            self.target = Some(source);
            self.last_heartbeat = Some(Instant::now());
            self.firmware = Firmware::of(hb.autopilot);
            self.mav_type = hb.mavtype;
            self.armed = hb.base_mode.contains(apm::MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED);
            self.custom_mode = hb.custom_mode;
            return;
        }

        let Some(target) = self.target else {
            return;
        };
        if system != target.system {
            return;
        }
        if let MavMessage::STATUSTEXT(t) = msg {
            self.log(t.severity, t.text.to_str().unwrap_or_default().to_string());
            return;
        }
        match msg {
            MavMessage::CAMERA_INFORMATION(c) => {
                let text = |b: &[u8]| String::from_utf8_lossy(b).trim_end_matches('\0').trim().to_string();
                let name = format!("{} {}", text(&c.vendor_name), text(&c.model_name));
                self.camera = Some(Camera {
                    component: header.component_id,
                    name: name.trim().to_string(),
                    ..Default::default()
                });
                return;
            }
            MavMessage::CAMERA_CAPTURE_STATUS(c) => {
                if let Some(cam) = self.camera.as_mut().filter(|cam| cam.component == header.component_id) {
                    cam.recording_s = (c.video_status == 1).then_some(c.recording_time_ms as f32 / 1000.0);
                    cam.images = c.image_count;
                    cam.free_mib = (c.available_capacity > 0.0).then_some(c.available_capacity);
                }
                return;
            }
            MavMessage::GIMBAL_DEVICE_ATTITUDE_STATUS(g) => {
                let [w, x, y, z] = g.q;
                if !w.is_nan() {
                    let pitch = (2.0 * (w * y - z * x)).clamp(-1.0, 1.0).asin();
                    let yaw = (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z));
                    self.gimbal = Some((pitch.to_degrees(), yaw.to_degrees()));
                }
                return;
            }
            _ => {}
        }
        // Other components (gimbals, cameras) send their own telemetry; only the autopilot's counts.
        if header.component_id != target.component {
            return;
        }
        match msg {
            MavMessage::ATTITUDE(a) => {
                self.roll_deg = a.roll.to_degrees();
                self.pitch_deg = a.pitch.to_degrees();
                if self.firmware != Firmware::ArduPilot {
                    let now = Instant::now();
                    for (s, v) in self
                        .rates
                        .measured
                        .iter_mut()
                        .zip([a.rollspeed, a.pitchspeed, a.yawspeed])
                    {
                        RateTrace::push(s, now, v.to_degrees());
                    }
                }
            }
            MavMessage::ATTITUDE_TARGET(a) => {
                let now = Instant::now();
                for (s, v) in self
                    .rates
                    .target
                    .iter_mut()
                    .zip([a.body_roll_rate, a.body_pitch_rate, a.body_yaw_rate])
                {
                    RateTrace::push(s, now, v.to_degrees());
                }
            }
            MavMessage::PID_TUNING(p) => {
                let axis = match p.axis {
                    apm::PidTuningAxis::PID_TUNING_ROLL => 0,
                    apm::PidTuningAxis::PID_TUNING_PITCH => 1,
                    apm::PidTuningAxis::PID_TUNING_YAW => 2,
                    _ => return,
                };
                let now = Instant::now();
                RateTrace::push(&mut self.rates.measured[axis], now, p.achieved);
                RateTrace::push(&mut self.rates.target[axis], now, p.desired);
            }
            MavMessage::GLOBAL_POSITION_INT(p) => {
                self.alt_rel_m = p.relative_alt as f32 / 1000.0;
                self.alt_amsl_m = p.alt as f32 / 1000.0;
                if p.hdg != u16::MAX {
                    self.heading_deg = p.hdg as f32 / 100.0;
                }
                if p.lat == 0 && p.lon == 0 {
                    return;
                }
                let pos = (p.lat as f64 / 1e7, p.lon as f64 / 1e7);
                self.position = Some(pos);
                if self
                    .trail
                    .back()
                    .is_none_or(|last| (last.0 - pos.0).abs() + (last.1 - pos.1).abs() > 2e-6)
                {
                    self.trail.push_back(pos);
                    if self.trail.len() > TRAIL_MAX {
                        self.trail.pop_front();
                    }
                }
            }
            MavMessage::VFR_HUD(v) => {
                self.ground_speed = v.groundspeed;
                self.climb_rate = v.climb;
            }
            MavMessage::GPS_RAW_INT(g) => {
                self.gps_fix = g.fix_type;
                self.satellites = g.satellites_visible;
                self.hdop = (g.eph != u16::MAX).then(|| g.eph as f32 / 100.0);
                self.gps_accuracy = (g.h_acc > 0).then(|| (g.h_acc as f32 / 1000.0, g.v_acc as f32 / 1000.0));
            }
            MavMessage::MISSION_CURRENT(m) => self.mission_current = Some(m.seq),
            MavMessage::GPS_STATUS(g) => {
                let n = (g.satellites_visible as usize).min(g.satellite_prn.len());
                self.sky = (0..n)
                    .map(|i| Satellite {
                        system: "",
                        id: g.satellite_prn[i],
                        snr: g.satellite_snr[i],
                        used: g.satellite_used[i] != 0,
                    })
                    .collect();
            }
            MavMessage::SYS_STATUS(s) => {
                self.battery_pct = u8::try_from(s.battery_remaining).ok();
                self.battery_v = (s.voltage_battery != u16::MAX).then(|| s.voltage_battery as f32 / 1000.0);
                self.battery_a = (s.current_battery >= 0).then(|| s.current_battery as f32 / 100.0);
            }
            MavMessage::RC_CHANNELS(r) => {
                let all = [
                    r.chan1_raw,
                    r.chan2_raw,
                    r.chan3_raw,
                    r.chan4_raw,
                    r.chan5_raw,
                    r.chan6_raw,
                    r.chan7_raw,
                    r.chan8_raw,
                    r.chan9_raw,
                    r.chan10_raw,
                    r.chan11_raw,
                    r.chan12_raw,
                    r.chan13_raw,
                    r.chan14_raw,
                    r.chan15_raw,
                    r.chan16_raw,
                    r.chan17_raw,
                    r.chan18_raw,
                ];
                self.rc = all[..(r.chancount as usize).min(all.len())].to_vec();
            }
            MavMessage::HOME_POSITION(h) => {
                self.home = Some((h.latitude as f64 / 1e7, h.longitude as f64 / 1e7));
            }
            MavMessage::AUTOPILOT_VERSION(a) => {
                let [major, minor, patch, _] = a.flight_sw_version.to_be_bytes();
                self.version = Some((major, minor, patch));
            }
            _ => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_the_firmware_version() {
        let mut v = Vehicle::default();
        let header = MavHeader {
            system_id: 1,
            component_id: 1,
            sequence: 0,
        };
        v.apply(
            &header,
            &heartbeat(
                apm::MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
                apm::MavType::MAV_TYPE_QUADROTOR,
                0,
            ),
        );
        v.apply(
            &header,
            &MavMessage::AUTOPILOT_VERSION(apm::AUTOPILOT_VERSION_DATA {
                flight_sw_version: 0x0407_03ff,
                ..Default::default()
            }),
        );
        assert_eq!(v.version, Some((4, 7, 3)));
    }

    fn header(system_id: u32, component_id: u8) -> MavHeader {
        MavHeader {
            system_id,
            component_id,
            sequence: 0,
        }
    }

    fn heartbeat(autopilot: apm::MavAutopilot, mavtype: apm::MavType, custom_mode: u32) -> MavMessage {
        MavMessage::HEARTBEAT(apm::HEARTBEAT_DATA {
            autopilot,
            mavtype,
            custom_mode,
            base_mode: apm::MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED,
            ..Default::default()
        })
    }

    #[test]
    fn rate_trace_by_firmware() {
        let ap = heartbeat(
            apm::MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
            apm::MavType::MAV_TYPE_QUADROTOR,
            0,
        );
        let mut v = Vehicle::default();
        v.apply(&header(1, 1), &ap);
        let attitude = MavMessage::ATTITUDE(apm::ATTITUDE_DATA {
            pitchspeed: 1.0,
            ..Default::default()
        });
        v.apply(&header(1, 1), &attitude);
        assert!(v.rates.measured[1].is_empty(), "ArduPilot graphs PID_TUNING only");
        let pid = MavMessage::PID_TUNING(apm::PID_TUNING_DATA {
            axis: apm::PidTuningAxis::PID_TUNING_PITCH,
            desired: 20.0,
            achieved: 18.0,
            ..Default::default()
        });
        v.apply(&header(1, 1), &pid);
        assert_eq!((v.rates.target[1][0].1, v.rates.measured[1][0].1), (20.0, 18.0));

        let mut px4 = Vehicle::default();
        px4.apply(
            &header(1, 1),
            &heartbeat(
                apm::MavAutopilot::MAV_AUTOPILOT_PX4,
                apm::MavType::MAV_TYPE_QUADROTOR,
                0,
            ),
        );
        px4.apply(&header(1, 1), &attitude);
        assert!((px4.rates.measured[1][0].1 - 57.3).abs() < 0.1);
    }

    #[test]
    fn gps_details_and_satellites() {
        let mut v = Vehicle::default();
        let px4 = heartbeat(
            apm::MavAutopilot::MAV_AUTOPILOT_PX4,
            apm::MavType::MAV_TYPE_QUADROTOR,
            0,
        );
        v.apply(&header(1, 1), &px4);
        let raw = MavMessage::GPS_RAW_INT(apm::GPS_RAW_INT_DATA {
            eph: 120,
            h_acc: 900,
            v_acc: 1400,
            satellites_visible: 2,
            ..Default::default()
        });
        v.apply(&header(1, 1), &raw);
        assert_eq!(v.hdop, Some(1.2));
        assert_eq!(v.gps_accuracy, Some((0.9, 1.4)));
        let status = MavMessage::GPS_STATUS(apm::GPS_STATUS_DATA {
            satellites_visible: 2,
            satellite_prn: std::array::from_fn(|i| i as u8 + 3),
            satellite_used: std::array::from_fn(|i| u8::from(i == 0)),
            satellite_snr: std::array::from_fn(|i| 40 - i as u8),
            ..Default::default()
        });
        v.apply(&header(1, 1), &status);
        assert_eq!(v.sky.len(), 2);
        assert_eq!((v.sky[0].id, v.sky[0].snr, v.sky[0].used), (3, 40, true));
        assert_eq!((v.sky[1].id, v.sky[1].snr, v.sky[1].used), (4, 39, false));
        let current = MavMessage::MISSION_CURRENT(apm::MISSION_CURRENT_DATA {
            seq: 7,
            ..Default::default()
        });
        v.apply(&header(1, 1), &current);
        assert_eq!(v.mission_current, Some(7));
    }

    #[test]
    fn camera_and_gimbal_from_other_components() {
        let mut v = Vehicle::default();
        let px4 = heartbeat(
            apm::MavAutopilot::MAV_AUTOPILOT_PX4,
            apm::MavType::MAV_TYPE_QUADROTOR,
            0,
        );
        v.apply(&header(1, 1), &px4);
        let status = MavMessage::CAMERA_CAPTURE_STATUS(apm::CAMERA_CAPTURE_STATUS_DATA {
            video_status: 1,
            recording_time_ms: 75_000,
            image_count: 3,
            ..Default::default()
        });
        v.apply(&header(1, 100), &status);
        assert!(v.camera.is_none(), "status before the camera is known");

        let mut model = [0u8; 32];
        model[..4].copy_from_slice(b"A7R4");
        let info = MavMessage::CAMERA_INFORMATION(apm::CAMERA_INFORMATION_DATA {
            model_name: model,
            ..Default::default()
        });
        v.apply(&header(1, 100), &info);
        v.apply(&header(1, 100), &status);
        let cam = v.camera.clone().unwrap();
        assert_eq!((cam.component, cam.name.as_str()), (100, "A7R4"));
        assert_eq!((cam.recording_s, cam.images, cam.free_mib), (Some(75.0), 3, None));

        // 30 degrees down, 90 degrees right.
        let (p, y) = ((-30f32).to_radians() / 2.0, 90f32.to_radians() / 2.0);
        let q = [
            p.cos() * y.cos(),
            -p.sin() * y.sin(),
            p.sin() * y.cos(),
            p.cos() * y.sin(),
        ];
        let gimbal = MavMessage::GIMBAL_DEVICE_ATTITUDE_STATUS(apm::GIMBAL_DEVICE_ATTITUDE_STATUS_DATA {
            q,
            ..Default::default()
        });
        v.apply(&header(1, 154), &gimbal);
        let (pitch, yaw) = v.gimbal.unwrap();
        assert!(
            (pitch + 30.0).abs() < 0.01 && (yaw - 90.0).abs() < 0.01,
            "{pitch} {yaw}"
        );
    }

    #[test]
    fn rate_trace_forgets_old_samples() {
        let mut s = VecDeque::new();
        let now = Instant::now();
        RateTrace::push(&mut s, now, 1.0);
        RateTrace::push(&mut s, now + RATE_WINDOW + Duration::from_secs(1), 2.0);
        assert_eq!(s.len(), 1);
    }

    #[test]
    fn ignores_gcs_heartbeat_and_locks_onto_first_autopilot() {
        let mut v = Vehicle::default();
        v.apply(
            &header(255, 190),
            &heartbeat(apm::MavAutopilot::MAV_AUTOPILOT_INVALID, apm::MavType::MAV_TYPE_GCS, 0),
        );
        assert!(v.target.is_none());

        let px4 = heartbeat(
            apm::MavAutopilot::MAV_AUTOPILOT_PX4,
            apm::MavType::MAV_TYPE_QUADROTOR,
            px4_mode(4, 4),
        );
        v.apply(&header(1, 1), &px4);
        v.apply(
            &header(2, 1),
            &heartbeat(
                apm::MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
                apm::MavType::MAV_TYPE_FIXED_WING,
                0,
            ),
        );
        assert_eq!(
            v.target,
            Some(Target {
                system: 1,
                component: 1
            })
        );
        assert_eq!(v.firmware, Firmware::Px4);
        assert!(v.armed);
        assert_eq!(v.mode_name(), "Mission");
        assert!(v.in_mission());
    }

    #[test]
    fn ardupilot_mode_table_follows_vehicle_type() {
        let mut v = Vehicle::default();
        v.apply(
            &header(1, 1),
            &heartbeat(
                apm::MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
                apm::MavType::MAV_TYPE_FIXED_WING,
                11,
            ),
        );
        assert_eq!(v.mode_name(), "RTL");
        assert!(!v.is_copter());
    }

    #[test]
    fn telemetry_from_other_components_is_ignored() {
        let mut v = Vehicle::default();
        v.apply(
            &header(1, 1),
            &heartbeat(
                apm::MavAutopilot::MAV_AUTOPILOT_PX4,
                apm::MavType::MAV_TYPE_QUADROTOR,
                0,
            ),
        );
        let att = MavMessage::ATTITUDE(apm::ATTITUDE_DATA {
            roll: 0.5,
            ..Default::default()
        });
        v.apply(&header(1, 154), &att);
        assert_eq!(v.roll_deg, 0.0);
        v.apply(&header(1, 1), &att);
        assert!((v.roll_deg - 0.5f32.to_degrees()).abs() < 1e-4);
    }
}
