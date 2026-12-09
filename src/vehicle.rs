use std::collections::VecDeque;
use std::time::{Duration, Instant};

use mavlink::MavHeader;
use mavlink::dialects::ardupilotmega::{self as apm, MavMessage};

const TRAIL_MAX: usize = 2000;
const MESSAGES_MAX: usize = 500;
const LINK_TIMEOUT: Duration = Duration::from_secs(3);
const RC_RECEIVER: u32 = apm::MavSysStatusSensor::MAV_SYS_STATUS_SENSOR_RC_RECEIVER.bits();
const RC_SAMPLE: Duration = Duration::from_secs(1);

#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub enum Firmware {
    #[default]
    Generic,
    Px4,
    ArduPilot,
    /// A Betaflight flight controller on MSP. It sends no MAVLink.
    Betaflight,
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
    pub local: chrono::DateTime<chrono::Local>,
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
    /// Roll, pitch and heading rates in deg/s from the last ATTITUDE, and when it came. The instruments use them
    /// to move between the messages of a slow link.
    pub attitude_rates: [f32; 3],
    pub attitude_at: Option<Instant>,
    /// (lat, lon) in degrees.
    pub position: Option<(f64, f64)>,
    pub home: Option<(f64, f64)>,
    pub alt_rel_m: f32,
    pub alt_amsl_m: f32,
    pub ground_speed: f32,
    pub climb_rate: f32,
    /// m/s, from VFR_HUD. Without an airspeed sensor, the autopilot sends an estimate.
    pub airspeed: f32,
    /// Distance of the downward rangefinder in metres, and when it came (DISTANCE_SENSOR).
    pub rangefinder: Option<(f32, Instant)>,
    /// Quality of the optical flow sensor, 0 to 255, and when it came (OPTICAL_FLOW).
    pub flow_quality: Option<(u8, Instant)>,
    pub gps_fix: apm::GpsFixType,
    pub satellites: u8,
    /// Horizontal and vertical dilution of precision.
    pub hdop: Option<f32>,
    pub vdop: Option<f32>,
    /// Horizontal and vertical accuracy in metres, if the GPS sends them.
    pub gps_accuracy: Option<(f32, f32)>,
    /// Speed accuracy in m/s and heading accuracy in degrees, if the GPS sends them.
    pub gps_speed_accuracy: Option<f32>,
    pub gps_heading_accuracy: Option<f32>,
    /// The heading of a GPS with two antennas (or a moving base), in degrees.
    pub gps_yaw: Option<f32>,
    /// The GNSS receivers by instance (1, 2), from the messages of ArduPilot when it finds them at boot.
    pub gnss: std::collections::BTreeMap<u8, Gnss>,
    /// Sequence number of the mission item the vehicle flies to (MISSION_CURRENT). ArduPilot counts home as 0.
    pub mission_current: Option<u16>,
    pub battery_pct: Option<u8>,
    pub battery_v: Option<f32>,
    pub battery_a: Option<f32>,
    /// Cells with their own voltage in BATTERY_STATUS. None: the autopilot sends only the pack voltage.
    pub battery_cells: Option<u8>,
    /// Charge used since the start of the autopilot, in mAh.
    pub battery_used_mah: Option<f32>,
    /// One sample each second for the discharge graph, the newest last.
    pub battery_log: VecDeque<BatterySample>,
    /// One sample each second for the GPS graph, the newest last.
    pub gps_log: VecDeque<GpsSample>,
    /// Raw RC input in microseconds, one entry per received channel.
    pub rc: Vec<u16>,
    /// Betaflight: the modes that are on, one bit for each mode in the order of MSP_BOXNAMES.
    pub betaflight_modes_on: u128,
    /// Why a Betaflight board does not arm, from MSP_STATUS. Empty when it can arm; None before the first status.
    pub betaflight_arming: Option<Vec<String>>,
    /// Betaflight: the output of each of 8 motors (1000 to 2000), 0 for a motor that the mixer does not use.
    pub betaflight_motors: Vec<u16>,
    /// RC_CHANNELS.rssi in percent and when it came. None when the autopilot has no RSSI source (255).
    pub rc_rssi: Option<(f32, Instant)>,
    /// The RC signal in percent, one sample each second, for the last `comms::HISTORY` seconds.
    pub rc_log: VecDeque<(Instant, f32)>,
    /// The CRSF packet rates, from the ArduPilot message after an RF mode change.
    pub rc_rate: Option<RcRate>,
    pub trail: VecDeque<(f64, f64)>,
    pub messages: VecDeque<Message>,
    pub rates: RateTrace,
    pub camera: Option<Camera>,
    /// Gimbal (pitch, yaw) in degrees, from GIMBAL_DEVICE_ATTITUDE_STATUS.
    pub gimbal: Option<(f32, f32)>,
    /// MAV_SYS_STATUS_SENSOR bits (present, enabled, healthy), from SYS_STATUS.
    pub sensors: Option<(u32, u32, u32)>,
    /// Processor load in percent, from SYS_STATUS.
    pub cpu_load: Option<f32>,
    /// Time since boot, and when it came (SYSTEM_TIME).
    pub uptime: Option<(Duration, Instant)>,
    pub autopilot: Option<AutopilotInfo>,
    /// Board name and processor UID, from the ArduPilot banner.
    pub board: Option<(String, String)>,
    /// The output protocols of the ArduPilot banner, as "DS300:1-4 PWM:5-13".
    pub outputs: Option<String>,
    /// Raw accelerometer, gyro and magnetometer of a Betaflight board (MSP_RAW_IMU).
    pub imu: Option<crate::msp::Imu>,
    /// The keys of the build options of a Betaflight firmware (MSP_BUILD_INFO), for a new build with the same options.
    pub build_options: Vec<u16>,
}

/// The rates of a CRSF link (ExpressLRS, TBS Crossfire or Tracer), from the ArduPilot message
/// "ELRS: Link rate 500Hz, Telemetry rate 48Hz".
#[derive(Clone, Debug, PartialEq)]
pub struct RcRate {
    pub protocol: String,
    pub link_hz: u16,
    pub telemetry_hz: u16,
}

impl RcRate {
    fn parse(text: &str) -> Option<RcRate> {
        let (protocol, rest) = text.split_once(": Link rate ")?;
        let (link, telemetry) = rest.split_once("Hz, Telemetry rate ")?;
        Some(RcRate {
            protocol: protocol.to_string(),
            link_hz: link.parse().ok()?,
            telemetry_hz: telemetry.strip_suffix("Hz")?.parse().ok()?,
        })
    }
}

/// The details of AUTOPILOT_VERSION.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct AutopilotInfo {
    /// "official", "beta" and so on: FIRMWARE_VERSION_TYPE.
    pub release: &'static str,
    /// Git hash of the firmware and of the operating system.
    pub git: String,
    pub os_git: String,
    pub board_id: u32,
    /// USB vendor and product ID.
    pub usb: (u16, u16),
    /// Processor UID in hexadecimal, empty when not sent.
    pub uid: String,
}

impl AutopilotInfo {
    fn from(a: &apm::AUTOPILOT_VERSION_DATA) -> Self {
        let text = |b: &[u8]| -> String {
            b.iter()
                .take_while(|c| **c != 0)
                .filter(|c| c.is_ascii_graphic())
                .map(|c| *c as char)
                .collect()
        };
        let release = match a.flight_sw_version & 0xff {
            0..=63 => "development",
            64..=127 => "alpha",
            128..=191 => "beta",
            192..=254 => "release candidate",
            _ => "official",
        };
        let uid = if a.uid2.iter().any(|b| *b != 0) {
            let used = a.uid2.len() - a.uid2.iter().rev().take_while(|b| **b == 0).count();
            a.uid2[..used].iter().map(|b| format!("{b:02X}")).collect()
        } else if a.uid != 0 {
            format!("{:016X}", a.uid)
        } else {
            String::new()
        };
        Self {
            release,
            git: text(&a.flight_custom_version),
            os_git: text(&a.os_custom_version),
            board_id: a.board_version >> 16,
            usb: (a.vendor_id, a.product_id),
            uid,
        }
    }
}

/// The board line of the ArduPilot banner: the board name and three or more 8-digit hex groups of the UID.
fn banner_board(text: &str) -> Option<(String, String)> {
    let mut words = text.split_whitespace();
    let name = words.next()?;
    let groups: Vec<&str> = words.collect();
    let hex = |w: &&str| w.len() == 8 && w.chars().all(|c| c.is_ascii_hexdigit());
    (groups.len() >= 3 && groups.iter().all(hex)).then(|| (name.to_string(), groups.join(" ")))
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

/// The pack voltage and the current of the first battery at one time.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BatterySample {
    pub at: Instant,
    pub volts: f32,
    pub amps: Option<f32>,
}

/// The fix type and the satellite count at one time.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GpsSample {
    pub at: Instant,
    pub fix: apm::GpsFixType,
    pub satellites: u8,
}

/// The discharge graph and the GPS graph keep 2 h at one sample each second.
pub const BATTERY_LOG_LEN: usize = 7200;
const BATTERY_SAMPLE: Duration = Duration::from_secs(1);
/// Below this pack voltage, no battery is connected.
pub const NO_BATTERY_V: f32 = 0.5;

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

/// What ArduPilot tells about a GNSS receiver at boot.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Gnss {
    /// The driver: "u-blox", "NMEA", "DroneCAN" and others.
    pub driver: Option<String>,
    /// The u-blox module (MON-VER "MOD="), for example "ZED-F9P".
    pub module: Option<String>,
    pub hardware: Option<String>,
    pub firmware: Option<String>,
}

impl Gnss {
    /// The u-blox generation of the hardware version (UBX-MON-VER).
    pub fn generation(&self) -> Option<&'static str> {
        Some(match self.hardware.as_deref()? {
            "00040007" => "u-blox 6",
            "00070000" => "u-blox 7",
            "00080000" => "u-blox M8",
            "00190000" => "u-blox F9 or M9",
            "000A0000" => "u-blox M10",
            _ => return None,
        })
    }

    /// Whether the receiver can use RTCM for an RTK fix. None: not known.
    pub fn rtk(&self) -> Option<bool> {
        if let Some(module) = &self.module {
            return Some(["F9P", "F9R", "F9K", "M8P", "X20P"].iter().any(|m| module.contains(m)));
        }
        match self.hardware.as_deref()? {
            "00040007" | "00070000" | "000A0000" => Some(false),
            _ => None,
        }
    }

    /// The module, else the generation of the hardware.
    pub fn name(&self) -> Option<String> {
        self.module
            .as_ref()
            .map(|m| format!("u-blox {m}"))
            .or_else(|| self.generation().map(str::to_string))
    }
}

/// Reads the GNSS messages of ArduPilot 4.7 (AP_GPS, AP_GPS_UBLOX): "GPS 1: detected u-blox", "GPS 1: specified as
/// DroneCAN" and "u-blox ZED-F9P 1 HW: 00190000 SW: EXT CORE 1.00 (61ce84)". True for such a message.
fn gnss_text(gnss: &mut std::collections::BTreeMap<u8, Gnss>, text: &str) -> bool {
    if let Some((n, rest)) = text.strip_prefix("GPS ").and_then(|t| t.split_once(": "))
        && let Ok(n) = n.parse::<u8>()
        && let Some(driver) = rest
            .strip_prefix("detected ")
            .or_else(|| rest.strip_prefix("specified as "))
    {
        gnss.entry(n).or_default().driver = Some(driver.trim().to_string());
        return true;
    }
    if let Some(rest) = text.strip_prefix("u-blox ")
        && let Some((left, right)) = rest.split_once(" HW: ")
        && let Some((hardware, firmware)) = right.split_once(" SW: ")
    {
        let (module, n) = left.rsplit_once(' ').map_or(("", left), |(m, n)| (m, n));
        let Ok(n) = n.parse::<u8>() else { return false };
        let g = gnss.entry(n).or_default();
        g.driver.get_or_insert_with(|| "u-blox".into());
        g.module = (!module.is_empty()).then(|| module.to_string());
        g.hardware = Some(hardware.trim().to_string());
        g.firmware = Some(firmware.trim().to_string());
        return true;
    }
    false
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

    /// The version as the firmware names it. Betaflight 2025.12 and later send the year without the century over
    /// MSP: 26.6.2 is the release 2026.6.2.
    pub fn release_version(&self) -> Option<[u32; 3]> {
        let (a, b, c) = self.version?;
        let a = if self.firmware == Firmware::Betaflight && a >= 25 {
            2000 + u32::from(a)
        } else {
            u32::from(a)
        };
        Some([a, u32::from(b), u32::from(c)])
    }

    pub fn version_text(&self) -> Option<String> {
        self.release_version().map(|[a, b, c]| format!("{a}.{b}.{c}"))
    }

    /// The position, and the track for the map.
    pub fn set_position(&mut self, pos: (f64, f64)) {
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

    pub fn firmware_name(&self) -> &'static str {
        match self.firmware {
            Firmware::Px4 => "PX4",
            Firmware::ArduPilot => "ArduPilot",
            Firmware::Generic => "MAVLink",
            Firmware::Betaflight => "Betaflight",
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

    /// Whether the receivers can use RTCM for an RTK fix: false only when all are known and none can.
    pub fn rtk_receiver(&self) -> Option<bool> {
        let rtk: Vec<Option<bool>> = self.gnss.values().map(Gnss::rtk).collect();
        if rtk.contains(&Some(true)) {
            Some(true)
        } else if !rtk.is_empty() && rtk.iter().all(|r| *r == Some(false)) {
            Some(false)
        } else {
            None
        }
    }

    /// The RC receiver state from SYS_STATUS: Some(healthy) after the first RC input, false in RC failsafe.
    pub fn rc_receiver(&self) -> Option<bool> {
        let (present, _, healthy) = self.sensors?;
        (present & RC_RECEIVER != 0).then_some(healthy & RC_RECEIVER != 0)
    }

    /// The RC signal in percent, while RC_CHANNELS comes.
    pub fn rc_signal(&self, now: Instant) -> Option<f32> {
        self.rc_rssi
            .filter(|(_, at)| now.saturating_duration_since(*at) < LINK_TIMEOUT)
            .map(|(pct, _)| pct)
    }

    fn log_gps(&mut self, now: Instant) {
        if self
            .gps_log
            .back()
            .is_some_and(|s| now.duration_since(s.at) < BATTERY_SAMPLE)
        {
            return;
        }
        if self.gps_log.len() == BATTERY_LOG_LEN {
            self.gps_log.pop_front();
        }
        self.gps_log.push_back(GpsSample {
            at: now,
            fix: self.gps_fix,
            satellites: self.satellites,
        });
    }

    fn log_battery(&mut self, now: Instant) {
        // On USB power without a battery, the autopilot sends some millivolts.
        let Some(volts) = self.battery_v.filter(|v| *v > NO_BATTERY_V) else {
            return;
        };
        if self
            .battery_log
            .back()
            .is_some_and(|s| now.duration_since(s.at) < BATTERY_SAMPLE)
        {
            return;
        }
        if self.battery_log.len() == BATTERY_LOG_LEN {
            self.battery_log.pop_front();
        }
        self.battery_log.push_back(BatterySample {
            at: now,
            volts,
            amps: self.battery_a,
        });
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

    /// The flight modes of ArduPilot by the vehicle name in a log ("ArduCopter", "ArduPlane").
    pub fn ardupilot_modes_of(vehicle: &str) -> &'static [(&'static str, u32)] {
        match vehicle {
            "ArduCopter" => COPTER_MODES,
            "ArduPlane" => PLANE_MODES,
            "ArduRover" => ROVER_MODES,
            "ArduSub" => SUB_MODES,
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
        let text = text.into();
        let level = match severity {
            apm::MavSeverity::MAV_SEVERITY_EMERGENCY
            | apm::MavSeverity::MAV_SEVERITY_ALERT
            | apm::MavSeverity::MAV_SEVERITY_CRITICAL
            | apm::MavSeverity::MAV_SEVERITY_ERROR => log::Level::Error,
            apm::MavSeverity::MAV_SEVERITY_WARNING => log::Level::Warn,
            _ => log::Level::Info,
        };
        let system = self.target.map_or(0, |t| t.system);
        log::log!(target: "oxide_gcs::vehicle", level, "[{system}] {text}");
        self.messages.push_back(Message {
            severity,
            text,
            at: Instant::now(),
            local: chrono::Local::now(),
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
            let text = t.text.to_str().unwrap_or_default().to_string();
            if self.firmware == Firmware::ArduPilot {
                if let Some(board) = banner_board(&text) {
                    self.board = Some(board);
                } else if gnss_text(&mut self.gnss, &text) {
                } else if let Some(out) = text.strip_prefix("RCOut: ") {
                    self.outputs = Some(out.to_string());
                } else if let Some(rate) = RcRate::parse(&text) {
                    self.rc_rate = Some(rate);
                }
            }
            self.log(t.severity, text);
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
                self.heading_deg = a.yaw.to_degrees().rem_euclid(360.0);
                self.attitude_rates = euler_rates(a.roll, a.pitch, [a.rollspeed, a.pitchspeed, a.yawspeed]);
                self.attitude_at = Some(Instant::now());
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
                // ATTITUDE gives the heading with the time that the instruments predict from.
                if p.hdg != u16::MAX && self.attitude_at.is_none() {
                    self.heading_deg = p.hdg as f32 / 100.0;
                }
                if p.lat == 0 && p.lon == 0 {
                    return;
                }
                self.set_position((p.lat as f64 / 1e7, p.lon as f64 / 1e7));
            }
            MavMessage::VFR_HUD(v) => {
                self.ground_speed = v.groundspeed;
                self.climb_rate = v.climb;
                self.airspeed = v.airspeed;
            }
            MavMessage::DISTANCE_SENSOR(d)
                if d.orientation == apm::MavSensorOrientation::MAV_SENSOR_ROTATION_PITCH_270 =>
            {
                self.rangefinder = Some((f32::from(d.current_distance) / 100.0, Instant::now()));
            }
            MavMessage::OPTICAL_FLOW(f) => self.flow_quality = Some((f.quality, Instant::now())),
            MavMessage::GPS_RAW_INT(g) => {
                self.gps_fix = g.fix_type;
                self.satellites = g.satellites_visible;
                // u16::MAX: unknown. ArduPilot sends 9999 without a fix.
                let dop = |d: u16| (d > 0 && d < 9999).then(|| f32::from(d) / 100.0);
                (self.hdop, self.vdop) = (dop(g.eph), dop(g.epv));
                // 0 and u32::MAX: unknown. ArduPilot sends u32::MAX without a fix.
                let known = |a: u32| (a > 0 && a != u32::MAX).then_some(a as f32 / 1000.0);
                self.gps_accuracy = known(g.h_acc).zip(known(g.v_acc));
                self.gps_speed_accuracy = known(g.vel_acc);
                self.gps_heading_accuracy = known(g.hdg_acc).map(|a| a / 100.0);
                // 0: no heading, 36000: north.
                self.gps_yaw = (g.yaw != 0 && g.yaw != u16::MAX).then(|| f32::from(g.yaw % 36000) / 100.0);
                self.log_gps(Instant::now());
            }
            MavMessage::MISSION_CURRENT(m) => self.mission_current = Some(m.seq),
            MavMessage::BATTERY_STATUS(b) if b.id == 0 => {
                // ArduPilot without cell monitoring sends the pack voltage in the first entry and no other cells.
                let cells = b
                    .voltages
                    .iter()
                    .chain(&b.voltages_ext)
                    .take_while(|&&v| v != u16::MAX && v != 0);
                self.battery_cells = u8::try_from(cells.count()).ok().filter(|&n| n >= 2);
                self.battery_used_mah = (b.current_consumed >= 0).then_some(b.current_consumed as f32);
            }
            MavMessage::SYS_STATUS(s) => {
                self.sensors = Some((
                    s.onboard_control_sensors_present.bits(),
                    s.onboard_control_sensors_enabled.bits(),
                    s.onboard_control_sensors_health.bits(),
                ));
                self.cpu_load = Some(s.load as f32 / 10.0);
                self.battery_pct = u8::try_from(s.battery_remaining).ok();
                self.battery_v = (s.voltage_battery != u16::MAX).then(|| s.voltage_battery as f32 / 1000.0);
                self.battery_a = (s.current_battery >= 0).then(|| s.current_battery as f32 / 100.0);
                self.log_battery(Instant::now());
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
                let now = Instant::now();
                self.rc_rssi = (r.rssi != u8::MAX).then_some((f32::from(r.rssi) / 2.54, now));
                if let Some((pct, _)) = self.rc_rssi
                    && self
                        .rc_log
                        .back()
                        .is_none_or(|(at, _)| now.duration_since(*at) >= RC_SAMPLE)
                {
                    if self.rc_log.len() == crate::comms::HISTORY {
                        self.rc_log.pop_front();
                    }
                    self.rc_log.push_back((now, pct));
                }
            }
            MavMessage::HOME_POSITION(h) => {
                self.home = Some((h.latitude as f64 / 1e7, h.longitude as f64 / 1e7));
            }
            MavMessage::AUTOPILOT_VERSION(a) => {
                let [major, minor, patch, _] = a.flight_sw_version.to_be_bytes();
                self.version = Some((major, minor, patch));
                self.autopilot = Some(AutopilotInfo::from(a));
            }
            MavMessage::SYSTEM_TIME(t) => {
                self.uptime = Some((Duration::from_millis(t.time_boot_ms as u64), Instant::now()));
            }
            _ => {}
        }
    }
}

/// Body rates (rad/s) to the rates of roll, pitch and heading (deg/s).
fn euler_rates(roll: f32, pitch: f32, [p, q, r]: [f32; 3]) -> [f32; 3] {
    let (sin, cos) = roll.sin_cos();
    // Near ±90° pitch the heading rate has no limit; the instruments then use the body rate.
    let cos_pitch = pitch.cos().max(0.1);
    let yaw_part = q * sin + r * cos;
    [
        p + yaw_part * pitch.sin() / cos_pitch,
        q * cos - r * sin,
        yaw_part / cos_pitch,
    ]
    .map(f32::to_degrees)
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

    #[test]
    fn rc_signal_and_receiver_state() {
        let mut v = Vehicle::default();
        let h = header(1, 1);
        v.apply(
            &h,
            &heartbeat(
                apm::MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
                apm::MavType::MAV_TYPE_QUADROTOR,
                0,
            ),
        );
        let rc = |rssi| {
            MavMessage::RC_CHANNELS(apm::RC_CHANNELS_DATA {
                chancount: 16,
                rssi,
                ..Default::default()
            })
        };
        v.apply(&h, &rc(u8::MAX));
        assert_eq!(v.rc_signal(Instant::now()), None, "255: no RSSI source");
        assert!(v.rc_log.is_empty());
        v.apply(&h, &rc(254));
        assert_eq!(v.rc_signal(Instant::now()), Some(100.0));
        v.apply(&h, &rc(127));
        assert_eq!(v.rc_log.len(), 1, "one sample each second");
        assert_eq!(v.rc_signal(Instant::now()), Some(50.0));
        assert_eq!(
            v.rc_signal(Instant::now() + Duration::from_secs(4)),
            None,
            "RC_CHANNELS stopped"
        );

        assert_eq!(v.rc_receiver(), None);
        let status = |healthy: u32| {
            MavMessage::SYS_STATUS(apm::SYS_STATUS_DATA {
                onboard_control_sensors_present: apm::MavSysStatusSensor::from_bits_truncate(RC_RECEIVER),
                onboard_control_sensors_health: apm::MavSysStatusSensor::from_bits_truncate(healthy),
                ..Default::default()
            })
        };
        v.apply(&h, &status(0));
        assert_eq!(v.rc_receiver(), Some(false), "RC failsafe");
        v.apply(&h, &status(RC_RECEIVER));
        assert_eq!(v.rc_receiver(), Some(true));

        assert_eq!(
            RcRate::parse("ELRS: Link rate 500Hz, Telemetry rate 48Hz"),
            Some(RcRate {
                protocol: "ELRS".into(),
                link_hz: 500,
                telemetry_hz: 48,
            })
        );
        assert_eq!(RcRate::parse("CRSF: RSSI now displays normally"), None);
        assert_eq!(RcRate::parse("ELRS: Link rate fastHz, Telemetry rate 48Hz"), None);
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
    fn gnss_receivers_from_the_boot_messages() {
        let mut g = std::collections::BTreeMap::new();
        assert!(gnss_text(&mut g, "GPS 1: detected u-blox"));
        assert!(gnss_text(
            &mut g,
            "u-blox ZED-F9P 1 HW: 00190000 SW: EXT CORE 1.00 (61ce84)"
        ));
        assert!(gnss_text(&mut g, "u-blox 2 HW: 00080000 SW: ROM CORE 3.01 (107888)"));
        assert!(gnss_text(&mut g, "GPS 3: specified as DroneCAN"));
        assert!(!gnss_text(&mut g, "GPS 1: probing for u-blox at 230400 baud"));
        assert!(!gnss_text(&mut g, "u-blox supports L5 Band"));
        assert!(!gnss_text(&mut g, "GPS 1: u-blox saving config"));
        let one = &g[&1];
        assert_eq!(
            (one.driver.as_deref(), one.module.as_deref()),
            (Some("u-blox"), Some("ZED-F9P"))
        );
        assert_eq!(one.firmware.as_deref(), Some("EXT CORE 1.00 (61ce84)"));
        assert_eq!(one.generation(), Some("u-blox F9 or M9"));
        assert_eq!((g[&2].module.as_deref(), g[&2].generation()), (None, Some("u-blox M8")));
        assert_eq!(g[&3].driver.as_deref(), Some("DroneCAN"));

        assert_eq!((one.rtk(), one.name().as_deref()), (Some(true), Some("u-blox ZED-F9P")));
        assert_eq!(g[&2].rtk(), None, "an M8 without module name: M8N or M8P");
        assert_eq!(g[&3].rtk(), None);
        let m10 = Gnss {
            hardware: Some("000A0000".into()),
            ..Default::default()
        };
        assert_eq!((m10.rtk(), m10.name().as_deref()), (Some(false), Some("u-blox M10")));
        let m9 = Gnss {
            module: Some("NEO-M9N".into()),
            hardware: Some("00190000".into()),
            ..Default::default()
        };
        assert_eq!(m9.rtk(), Some(false));
        let mut v = Vehicle::default();
        assert_eq!(v.rtk_receiver(), None);
        v.gnss.insert(1, m10.clone());
        assert_eq!(v.rtk_receiver(), Some(false));
        v.gnss.insert(2, Gnss::default());
        assert_eq!(v.rtk_receiver(), None, "the second receiver can have RTK");
        v.gnss.insert(2, one.clone());
        assert_eq!(v.rtk_receiver(), Some(true));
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
            epv: 180,
            h_acc: 900,
            v_acc: 1400,
            vel_acc: 250,
            hdg_acc: 50_000,
            yaw: 36000,
            satellites_visible: 2,
            ..Default::default()
        });
        v.apply(&header(1, 1), &raw);
        assert_eq!((v.hdop, v.vdop), (Some(1.2), Some(1.8)));
        assert_eq!(v.gps_accuracy, Some((0.9, 1.4)));
        assert_eq!((v.gps_speed_accuracy, v.gps_heading_accuracy), (Some(0.25), Some(0.5)));
        assert_eq!(v.gps_yaw, Some(0.0), "36000 is north");
        assert_eq!(v.gps_log.len(), 1);
        assert_eq!((v.gps_log[0].fix, v.gps_log[0].satellites), (v.gps_fix, v.satellites));
        let no_fix = MavMessage::GPS_RAW_INT(apm::GPS_RAW_INT_DATA {
            h_acc: u32::MAX,
            v_acc: u32::MAX,
            eph: 9999,
            ..Default::default()
        });
        v.apply(&header(1, 1), &no_fix);
        assert_eq!(
            (v.gps_accuracy, v.hdop, v.vdop),
            (None, None, None),
            "ArduPilot without a fix"
        );
        assert_eq!(
            (v.gps_speed_accuracy, v.gps_heading_accuracy, v.gps_yaw),
            (None, None, None)
        );
        let current = MavMessage::MISSION_CURRENT(apm::MISSION_CURRENT_DATA {
            seq: 7,
            ..Default::default()
        });
        v.apply(&header(1, 1), &current);
        assert_eq!(v.mission_current, Some(7));
    }

    #[test]
    fn battery_log_and_cells() {
        let mut v = Vehicle::default();
        let hb = heartbeat(
            apm::MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
            apm::MavType::MAV_TYPE_QUADROTOR,
            0,
        );
        v.apply(&header(1, 1), &hb);
        let status = |mv: u16| {
            MavMessage::SYS_STATUS(apm::SYS_STATUS_DATA {
                voltage_battery: mv,
                current_battery: 1250,
                battery_remaining: 80,
                ..Default::default()
            })
        };
        v.apply(&header(1, 1), &status(16_400));
        v.apply(&header(1, 1), &status(16_300));
        assert_eq!(v.battery_log.len(), 1, "one sample each second");
        assert_eq!((v.battery_log[0].volts, v.battery_log[0].amps), (16.4, Some(12.5)));
        let t = Instant::now();
        v.battery_log.clear();
        for i in 0..BATTERY_LOG_LEN + 5 {
            v.battery_v = Some(16.0);
            v.log_battery(t + Duration::from_secs(i as u64));
        }
        assert_eq!(v.battery_log.len(), BATTERY_LOG_LEN);
        v.apply(&header(1, 1), &status(0));
        assert_eq!(v.battery_log.len(), BATTERY_LOG_LEN, "no sample without a battery");

        let mut voltages = [u16::MAX; 10];
        voltages[0] = 16_400;
        let pack = |voltages| {
            MavMessage::BATTERY_STATUS(apm::BATTERY_STATUS_DATA {
                voltages,
                voltages_ext: [0; 4],
                current_consumed: 420,
                ..Default::default()
            })
        };
        v.apply(&header(1, 1), &pack(voltages));
        assert_eq!(
            (v.battery_cells, v.battery_used_mah),
            (None, Some(420.0)),
            "ArduPilot: the pack only"
        );
        voltages[..4].copy_from_slice(&[4100; 4]);
        v.apply(&header(1, 1), &pack(voltages));
        assert_eq!(v.battery_cells, Some(4));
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

    #[test]
    fn body_rates_become_heading_rates() {
        let level = euler_rates(0.0, 0.0, [0.0, 0.0, 1.0]);
        assert!((level[2] - 1f32.to_degrees()).abs() < 1e-3 && level[0].abs() < 1e-6);
        // Banked 90° to the right, a body pitch rate turns the nose to the right.
        let banked = euler_rates(std::f32::consts::FRAC_PI_2, 0.0, [0.0, 1.0, 0.0]);
        assert!((banked[2] - 1f32.to_degrees()).abs() < 1e-3 && banked[1].abs() < 1e-3);
        assert!(
            euler_rates(0.0, std::f32::consts::FRAC_PI_2, [0.0, 0.0, 1.0])
                .iter()
                .all(|r| r.is_finite())
        );
    }

    #[test]
    fn flight_controller_details() {
        // Measured on a DAKEFPV H743 with ArduCopter 4.7.0.
        let a = apm::AUTOPILOT_VERSION_DATA {
            flight_sw_version: 67_567_871,
            board_version: 78_184_448,
            flight_custom_version: *b"1511f271",
            os_custom_version: *b"4f34e217",
            vendor_id: 4617,
            product_id: 22337,
            uid2: [44, 0, 34, 0, 4, 81, 51, 50, 54, 57, 53, 52, 0, 0, 0, 0, 0, 0],
            ..Default::default()
        };
        let info = AutopilotInfo::from(&a);
        assert_eq!(info.release, "official");
        assert_eq!((info.git.as_str(), info.os_git.as_str()), ("1511f271", "4f34e217"));
        assert_eq!(info.board_id, 1193);
        assert_eq!(info.usb, (0x1209, 0x5741));
        assert_eq!(info.uid, "2C0022000451333236393534");
        let board = banner_board("DAKEFPVH743 0022002C 32335104 34353936");
        assert_eq!(board, Some(("DAKEFPVH743".into(), "0022002C 32335104 34353936".into())));
        assert_eq!(banner_board("ChibiOS: 4f34e217"), None);
        assert_eq!(banner_board("Frame: QUAD/X"), None);
    }
}
