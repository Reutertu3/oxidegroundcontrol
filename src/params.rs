use std::collections::{BTreeMap, HashMap};
use std::time::{Duration, Instant};

use mavlink::MessageData;
use mavlink::dialects::ardupilotmega::{self as apm, MavMessage, MavParamType};

use crate::vehicle::Target;

const RETRY_AFTER: Duration = Duration::from_millis(1000);
const MISSING_BATCH: usize = 10;
const MAX_LIST_RETRIES: u8 = 10;
const MAX_SET_TRIES: u8 = 3;
/// 100 Hz. A USB link takes about 800 parameters a second at this rate.
const PARAM_LIST_INTERVAL_US: f32 = 10_000.0;

pub struct Param {
    pub value: f64,
    pub ptype: MavParamType,
}

/// The state of the last write of a parameter, for the UI.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum WriteState {
    Pending,
    Written,
    /// The vehicle kept or set this other value.
    Rejected(f64),
    NoResponse,
}

struct PendingSet {
    value: f64,
    sent: Instant,
    tries: u8,
}

/// Vehicle parameters and the MAVLink parameter protocol.
#[derive(Default)]
pub struct ParamStore {
    pub params: BTreeMap<String, Param>,
    total: u16,
    received: Vec<bool>,
    loading: bool,
    last_rx: Option<Instant>,
    list_retries: u8,
    pending: HashMap<String, PendingSet>,
    /// The outcome of each write since the last full read.
    results: HashMap<String, WriteState>,
    /// PX4 packs integer parameters bit-for-bit into the float field; ArduPilot casts them.
    pub bytewise: bool,
    /// A retry asks for the whole list again, not for the missing indexes. DroneBridge 2.2 answers a read by index
    /// without the parameter name.
    pub list_only: bool,
}

pub fn decode(raw: f32, ptype: MavParamType, bytewise: bool) -> f64 {
    if !bytewise {
        return raw as f64;
    }
    let bits = raw.to_bits();
    match ptype {
        MavParamType::MAV_PARAM_TYPE_UINT8 => (bits as u8) as f64,
        MavParamType::MAV_PARAM_TYPE_INT8 => (bits as u8 as i8) as f64,
        MavParamType::MAV_PARAM_TYPE_UINT16 => (bits as u16) as f64,
        MavParamType::MAV_PARAM_TYPE_INT16 => (bits as u16 as i16) as f64,
        MavParamType::MAV_PARAM_TYPE_UINT32 => bits as f64,
        MavParamType::MAV_PARAM_TYPE_INT32 => (bits as i32) as f64,
        _ => raw as f64,
    }
}

pub fn encode(value: f64, ptype: MavParamType, bytewise: bool) -> f32 {
    if !bytewise {
        return value as f32;
    }
    let bits = match ptype {
        MavParamType::MAV_PARAM_TYPE_UINT8 => value as u8 as u32,
        MavParamType::MAV_PARAM_TYPE_INT8 => value as i8 as u8 as u32,
        MavParamType::MAV_PARAM_TYPE_UINT16 => value as u16 as u32,
        MavParamType::MAV_PARAM_TYPE_INT16 => value as i16 as u16 as u32,
        MavParamType::MAV_PARAM_TYPE_UINT32 => value as u32,
        MavParamType::MAV_PARAM_TYPE_INT32 => value as i32 as u32,
        _ => return value as f32,
    };
    f32::from_bits(bits)
}

/// Name prefixes (the text before the first `_`) of PX4 and ArduPilot, and the function group they belong to.
const GROUPS: &[(&str, &str)] = &[
    ("ACRO", "Flight modes"),
    ("ADSB", "ADS-B"),
    ("AHRS", "Estimator"),
    ("ANGLE", "Attitude control"),
    ("ARMING", "Arming"),
    ("ARSPD", "Airspeed"),
    ("ASPD", "Airspeed"),
    ("ATC", "Attitude control"),
    ("BAT", "Battery"),
    ("BAT1", "Battery"),
    ("BAT2", "Battery"),
    ("BATT", "Battery"),
    ("BATT2", "Battery"),
    ("BRD", "Board"),
    ("CA", "Motors and outputs"),
    ("CAL", "Sensor calibration"),
    ("CAM", "Camera"),
    ("CAN", "CAN bus"),
    ("CBRK", "Circuit breakers"),
    ("COM", "Commander"),
    ("COMPASS", "Sensor calibration"),
    ("EK2", "Estimator"),
    ("EK3", "Estimator"),
    ("EKF2", "Estimator"),
    ("FENCE", "Geofence"),
    ("FLOW", "Optical flow"),
    ("FLTMODE", "Flight modes"),
    ("FRAME", "Frame"),
    ("FS", "Failsafe"),
    ("FW", "Fixed wing"),
    ("GF", "Geofence"),
    ("GND", "Barometer"),
    ("GPS", "GPS"),
    ("GPS1", "GPS"),
    ("GPS2", "GPS"),
    ("IMU", "Sensors"),
    ("INS", "Sensor calibration"),
    ("LAND", "Landing"),
    ("LNDMC", "Landing"),
    ("LOG", "Logging"),
    ("MAV", "MAVLink"),
    ("MC", "Attitude control"),
    ("MIS", "Mission"),
    ("MNT", "Gimbal"),
    ("MNT1", "Gimbal"),
    ("MOT", "Motors and outputs"),
    ("MPC", "Position control"),
    ("NAV", "Navigation"),
    ("NTF", "Notification"),
    ("OSD", "OSD"),
    ("PILOT", "Pilot input"),
    ("PRX", "Proximity"),
    ("PSC", "Position control"),
    ("PWM", "Motors and outputs"),
    ("Q", "VTOL"),
    ("RC", "Radio"),
    ("RCMAP", "Radio"),
    ("RNGFND", "Rangefinder"),
    ("RNGFND1", "Rangefinder"),
    ("RTL", "Return"),
    ("SCR", "Scripting"),
    ("SDLOG", "Logging"),
    ("SENS", "Sensors"),
    ("SERIAL", "Serial ports"),
    ("SER", "Serial ports"),
    ("SERVO", "Motors and outputs"),
    ("SIM", "Simulation"),
    ("SIH", "Simulation"),
    ("SR0", "Telemetry rates"),
    ("SR1", "Telemetry rates"),
    ("SR2", "Telemetry rates"),
    ("SR3", "Telemetry rates"),
    ("SYS", "System"),
    ("SYSID", "MAVLink"),
    ("TERRAIN", "Terrain"),
    ("THR", "Throttle"),
    ("UAVCAN", "CAN bus"),
    ("VT", "VTOL"),
    ("WP", "Navigation"),
    ("WPNAV", "Navigation"),
];

/// The function group of a parameter, as QGroundControl shows them. Unknown prefixes go to "Other".
pub fn group(name: &str) -> &'static str {
    let prefix = name.split('_').next().unwrap_or(name);
    // Numbered instances (RC1_MIN, SERVO8_FUNCTION, MOT_PWM) use the prefix without the number.
    let base = prefix.trim_end_matches(|c: char| c.is_ascii_digit());
    [prefix, base]
        .iter()
        .find_map(|p| GROUPS.iter().find(|(k, _)| k == p).map(|(_, g)| *g))
        .unwrap_or("Other")
}

pub fn format_value(value: f64, integer: bool) -> String {
    if integer {
        format!("{value:.0}")
    } else {
        format!("{}", value as f32)
    }
}

/// Reads a parameter file: Mission Planner (`NAME,VALUE`), ArduPilot defaults (`NAME VALUE`) or QGroundControl
/// (`SYSTEM COMPONENT NAME VALUE TYPE`). Lines that are not parameters are skipped.
pub fn read_file(text: &str) -> Vec<(String, f64)> {
    text.lines()
        .filter_map(|line| {
            let line = line.trim();
            if line.is_empty() || line.starts_with('#') {
                return None;
            }
            let fields: Vec<&str> = if line.contains(',') {
                line.split(',').map(str::trim).collect()
            } else {
                line.split_whitespace().collect()
            };
            let (name, value) = match fields[..] {
                [system, component, name, value, ..]
                    if system.parse::<u8>().is_ok() && component.parse::<u8>().is_ok() =>
                {
                    (name, value)
                }
                [name, value, ..] => (name, value),
                _ => return None,
            };
            let valid =
                !name.is_empty() && name.len() <= 16 && name.chars().all(|c| c.is_ascii_alphanumeric() || c == '_');
            valid.then_some((name.to_string(), value.parse().ok()?))
        })
        .collect()
}

/// Writes the parameters as a file: QGroundControl format for PX4, Mission Planner format for ArduPilot.
/// `saved` is the time of the save, for the header comment.
pub fn write_file(params: &BTreeMap<String, Param>, qgc: bool, target: Target, saved: &str) -> String {
    let mut out = format!("# Parameters saved by OxideGroundControl on {saved}\n");
    if qgc {
        out.push_str("# Vehicle-Id Component-Id Name Value Type\n");
    }
    for (name, p) in params {
        let value = format_value(p.value, is_integer(p.ptype));
        if qgc {
            let (system, component, ptype) = (target.system, target.component, p.ptype as u8);
            out.push_str(&format!("{system}\t{component}\t{name}\t{value}\t{ptype}\n"));
        } else {
            out.push_str(&format!("{name},{value}\n"));
        }
    }
    out
}

/// The values that the MAVLink type of a parameter can hold.
pub fn type_range(ptype: MavParamType) -> (f64, f64) {
    match ptype {
        MavParamType::MAV_PARAM_TYPE_UINT8 => (0.0, u8::MAX as f64),
        MavParamType::MAV_PARAM_TYPE_INT8 => (i8::MIN as f64, i8::MAX as f64),
        MavParamType::MAV_PARAM_TYPE_UINT16 => (0.0, u16::MAX as f64),
        MavParamType::MAV_PARAM_TYPE_INT16 => (i16::MIN as f64, i16::MAX as f64),
        MavParamType::MAV_PARAM_TYPE_UINT32 => (0.0, u32::MAX as f64),
        MavParamType::MAV_PARAM_TYPE_INT32 => (i32::MIN as f64, i32::MAX as f64),
        MavParamType::MAV_PARAM_TYPE_UINT64 => (0.0, u64::MAX as f64),
        MavParamType::MAV_PARAM_TYPE_INT64 => (i64::MIN as f64, i64::MAX as f64),
        _ => (f32::MIN as f64, f32::MAX as f64),
    }
}

/// Checks a value against the MAVLink type of its parameter. The error tells the operator what fits.
pub fn check_value(value: f64, ptype: MavParamType) -> Result<f64, String> {
    if !value.is_finite() {
        return Err("Type a number".into());
    }
    if is_integer(ptype) && value.fract() != 0.0 {
        return Err("Type a whole number".into());
    }
    let (lo, hi) = type_range(ptype);
    if value < lo || value > hi {
        let integer = is_integer(ptype);
        let (lo, hi) = (format_value(lo, integer), format_value(hi, integer));
        return Err(format!("Type a value from {lo} to {hi}"));
    }
    Ok(value)
}

/// Parses typed text and checks it against the type of the parameter.
pub fn parse_value(text: &str, ptype: MavParamType) -> Result<f64, String> {
    let value = text
        .trim()
        .parse::<f64>()
        .map_err(|_| format!("'{}' is not a number", text.trim()))?;
    check_value(value, ptype)
}

pub fn is_integer(ptype: MavParamType) -> bool {
    !matches!(
        ptype,
        MavParamType::MAV_PARAM_TYPE_REAL32 | MavParamType::MAV_PARAM_TYPE_REAL64
    )
}

impl ParamStore {
    pub fn new(bytewise: bool, list_only: bool) -> ParamStore {
        ParamStore {
            bytewise,
            list_only,
            ..Default::default()
        }
    }

    pub fn loading(&self) -> bool {
        self.loading
    }

    /// (received, total)
    pub fn progress(&self) -> (usize, usize) {
        (self.received.iter().filter(|r| **r).count(), self.total as usize)
    }

    pub fn is_pending(&self, name: &str) -> bool {
        self.pending.contains_key(name)
    }

    /// Replaces all parameters with ones that came another way than MAVLink (the Betaflight CLI).
    pub fn replace(&mut self, params: BTreeMap<String, Param>) {
        self.total = params.len() as u16;
        self.received = vec![true; params.len()];
        self.params = params;
        self.loading = false;
        self.pending.clear();
        self.results.clear();
    }

    /// The outcome of a write that went another way than MAVLink. A written value becomes the value of the parameter.
    pub fn set_result(&mut self, name: &str, state: WriteState, value: Option<f64>) {
        if let (Some(p), Some(v)) = (self.params.get_mut(name), value) {
            p.value = v;
        }
        self.results.insert(name.to_string(), state);
    }

    pub fn write_state(&self, name: &str) -> Option<WriteState> {
        if self.pending.contains_key(name) {
            return Some(WriteState::Pending);
        }
        self.results.get(name).copied()
    }

    /// `ardupilot` also raises the rate of the list: ArduPilot sends it at SRn_PARAMS (MAVn_PARAMS since 4.7), often 1 Hz, which gives one
    /// TX buffer of parameters (about 50) each second. The rate is not stored on the vehicle.
    pub fn request_all(&mut self, target: Target, ardupilot: bool, now: Instant) -> Vec<MavMessage> {
        self.params.clear();
        self.results.clear();
        self.total = 0;
        self.received.clear();
        self.loading = true;
        self.last_rx = Some(now);
        self.list_retries = 0;
        let mut out = Vec::new();
        if ardupilot {
            out.push(MavMessage::COMMAND_LONG(apm::COMMAND_LONG_DATA {
                command: apm::MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL,
                param1: f32::from(apm::PARAM_VALUE_DATA::ID as u16),
                param2: PARAM_LIST_INTERVAL_US,
                target_system: target.system,
                target_component: target.component,
                ..Default::default()
            }));
        }
        out.push(MavMessage::PARAM_REQUEST_LIST(apm::PARAM_REQUEST_LIST_DATA {
            target_system: target.system,
            target_component: target.component,
        }));
        out
    }

    pub fn set(&mut self, target: Target, name: &str, value: f64, now: Instant) -> Option<MavMessage> {
        let ptype = self.params.get(name)?.ptype;
        self.results.remove(name);
        self.pending.insert(
            name.to_string(),
            PendingSet {
                value,
                sent: now,
                tries: 1,
            },
        );
        Some(param_set(target, name, value, ptype, self.bytewise))
    }

    /// Returns a user-facing note when a pending write was rejected.
    pub fn handle(&mut self, v: &apm::PARAM_VALUE_DATA, now: Instant) -> Option<String> {
        let name = v.param_id.to_str().unwrap_or_default().to_string();
        let value = decode(v.param_value, v.param_type, self.bytewise);
        self.params.insert(
            name.clone(),
            Param {
                value,
                ptype: v.param_type,
            },
        );

        if v.param_count != self.total {
            self.total = v.param_count;
            self.received = vec![false; v.param_count as usize];
        }
        if let Some(slot) = self.received.get_mut(v.param_index as usize) {
            *slot = true;
            self.last_rx = Some(now);
        }
        if self.loading && self.received.iter().all(|r| *r) {
            self.loading = false;
        }

        let pending = self.pending.remove(&name)?;
        let tolerance = if is_integer(v.param_type) {
            0.5
        } else {
            1e-4 * pending.value.abs().max(1.0)
        };
        let rejected = (value - pending.value).abs() > tolerance;
        let state = if rejected {
            WriteState::Rejected(value)
        } else {
            WriteState::Written
        };
        self.results.insert(name.clone(), state);
        rejected.then(|| format!("{name} rejected by vehicle, value is {value}"))
    }

    /// Re-requests missing parameters and unacknowledged writes. Returns messages to send and notes for the user.
    pub fn tick(&mut self, target: Target, now: Instant) -> (Vec<MavMessage>, Vec<String>) {
        let mut out = Vec::new();
        let mut notes = Vec::new();

        if self.loading && self.last_rx.is_some_and(|t| now - t > RETRY_AFTER) {
            self.list_retries += 1;
            self.last_rx = Some(now);
            if self.list_retries > MAX_LIST_RETRIES {
                self.loading = false;
                let (got, total) = self.progress();
                notes.push(format!("Parameter download incomplete: {got} of {total}"));
            } else if self.total == 0 || self.list_only {
                out.push(MavMessage::PARAM_REQUEST_LIST(apm::PARAM_REQUEST_LIST_DATA {
                    target_system: target.system,
                    target_component: target.component,
                }));
            } else {
                let missing = self
                    .received
                    .iter()
                    .enumerate()
                    .filter(|(_, r)| !**r)
                    .take(MISSING_BATCH);
                out.extend(missing.map(|(index, _)| {
                    MavMessage::PARAM_REQUEST_READ(apm::PARAM_REQUEST_READ_DATA {
                        param_index: index as i16,
                        target_system: target.system,
                        target_component: target.component,
                        param_id: "".into(),
                    })
                }));
            }
        }

        let mut expired = Vec::new();
        for (name, p) in &mut self.pending {
            if now - p.sent <= RETRY_AFTER {
                continue;
            }
            if p.tries >= MAX_SET_TRIES {
                expired.push(name.clone());
                continue;
            }
            p.tries += 1;
            p.sent = now;
            if let Some(param) = self.params.get(name) {
                out.push(param_set(target, name, p.value, param.ptype, self.bytewise));
            }
        }
        for name in expired {
            self.pending.remove(&name);
            notes.push(format!("No response setting {name}"));
            self.results.insert(name, WriteState::NoResponse);
        }
        (out, notes)
    }
}

fn param_set(target: Target, name: &str, value: f64, ptype: MavParamType, bytewise: bool) -> MavMessage {
    MavMessage::PARAM_SET(apm::PARAM_SET_DATA {
        param_value: encode(value, ptype, bytewise),
        target_system: target.system,
        target_component: target.component,
        param_id: name.into(),
        param_type: ptype,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parameter_files_round_trip() {
        let mut params = BTreeMap::new();
        let int = MavParamType::MAV_PARAM_TYPE_INT32;
        let real = MavParamType::MAV_PARAM_TYPE_REAL32;
        params.insert("FRAME_CLASS".to_string(), Param { value: 1.0, ptype: int });
        params.insert(
            "ATC_ANG_RLL_P".to_string(),
            Param {
                value: 4.5,
                ptype: real,
            },
        );
        let target = Target {
            system: 1,
            component: 1,
        };
        let want = vec![("ATC_ANG_RLL_P".to_string(), 4.5), ("FRAME_CLASS".to_string(), 1.0)];
        for qgc in [false, true] {
            let text = write_file(&params, qgc, target, "2026-12-04 10:12 UTC");
            assert!(text.starts_with("# Parameters saved by OxideGroundControl on 2026-12-04 10:12 UTC\n"));
            assert_eq!(read_file(&text), want);
        }
        let text = "# comment\nRTL_ALT_M 30\n\nBATT_CAPACITY,5000\nnot a parameter line\n1\t1\tMPC_XY_VEL_MAX\t12\t9\nBAD-NAME,1\n";
        assert_eq!(
            read_file(text),
            [
                ("RTL_ALT_M".to_string(), 30.0),
                ("BATT_CAPACITY".to_string(), 5000.0),
                ("MPC_XY_VEL_MAX".to_string(), 12.0)
            ]
        );
    }

    const T: Target = Target {
        system: 1,
        component: 1,
    };

    fn value(name: &str, raw: f32, ptype: MavParamType, index: u16, count: u16) -> apm::PARAM_VALUE_DATA {
        apm::PARAM_VALUE_DATA {
            param_value: raw,
            param_count: count,
            param_index: index,
            param_id: name.into(),
            param_type: ptype,
        }
    }

    #[test]
    fn groups_by_function() {
        assert_eq!(group("ATC_RAT_RLL_P"), "Attitude control");
        assert_eq!(group("MC_ROLLRATE_P"), "Attitude control");
        assert_eq!(group("RC12_MAX"), "Radio");
        assert_eq!(group("SERVO8_FUNCTION"), "Motors and outputs");
        assert_eq!(group("BAT1_N_CELLS"), "Battery");
        assert_eq!(group("SR0_POSITION"), "Telemetry rates");
        assert_eq!(group("SYSID_THISMAV"), "MAVLink");
        assert_eq!(group("DISARM_DELAY"), "Other");
        assert_eq!(group("NOPREFIX"), "Other");
        let mut keys: Vec<_> = GROUPS.iter().map(|(k, _)| k).collect();
        keys.sort();
        keys.dedup();
        assert_eq!(keys.len(), GROUPS.len(), "a prefix is listed twice");
    }

    #[test]
    fn bytewise_encoding_round_trips_integers() {
        for (v, t) in [
            (-5.0, MavParamType::MAV_PARAM_TYPE_INT8),
            (40000.0, MavParamType::MAV_PARAM_TYPE_UINT16),
            (-123456.0, MavParamType::MAV_PARAM_TYPE_INT32),
        ] {
            assert_eq!(decode(encode(v, t, true), t, true), v);
            assert_eq!(decode(encode(v, t, false), t, false), v);
        }
        // PX4 sends 1 as INT32 bit pattern, which is a tiny denormal as float.
        assert_eq!(decode(f32::from_bits(1), MavParamType::MAV_PARAM_TYPE_INT32, true), 1.0);
    }

    #[test]
    fn an_ardupilot_list_asks_for_a_fast_param_rate_first() {
        let out = ParamStore::default().request_all(T, true, Instant::now());
        assert!(
            matches!(&out[..], [MavMessage::COMMAND_LONG(c), MavMessage::PARAM_REQUEST_LIST(_)]
            if c.command == apm::MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL && c.param1 == 22.0 && c.param2 == 10_000.0)
        );
        let out = ParamStore::default().request_all(T, false, Instant::now());
        assert!(matches!(&out[..], [MavMessage::PARAM_REQUEST_LIST(_)]));
    }

    #[test]
    fn requests_only_missing_indices_after_a_gap() {
        let mut s = ParamStore::default();
        let t0 = Instant::now();
        s.request_all(T, false, t0);
        s.handle(&value("A", 1.0, MavParamType::MAV_PARAM_TYPE_REAL32, 0, 3), t0);
        s.handle(&value("C", 3.0, MavParamType::MAV_PARAM_TYPE_REAL32, 2, 3), t0);
        assert!(s.loading());

        let (out, _) = s.tick(T, t0 + Duration::from_secs(2));
        assert_eq!(out.len(), 1);
        assert!(matches!(&out[0], MavMessage::PARAM_REQUEST_READ(r) if r.param_index == 1));

        s.handle(&value("B", 2.0, MavParamType::MAV_PARAM_TYPE_REAL32, 1, 3), t0);
        assert!(!s.loading());
        assert_eq!(s.progress(), (3, 3));
    }

    #[test]
    fn rejected_write_is_reported() {
        let mut s = ParamStore::default();
        let now = Instant::now();
        s.handle(&value("RATE", 10.0, MavParamType::MAV_PARAM_TYPE_INT32, 0, 1), now);
        assert!(s.set(T, "RATE", 20.0, now).is_some());
        assert!(s.is_pending("RATE"));
        let note = s.handle(&value("RATE", 10.0, MavParamType::MAV_PARAM_TYPE_INT32, 0, 1), now);
        assert!(note.unwrap().contains("rejected"));
        assert!(!s.is_pending("RATE"));
        assert_eq!(s.write_state("RATE"), Some(WriteState::Rejected(10.0)));
    }

    #[test]
    fn write_states_follow_the_vehicle() {
        let mut s = ParamStore::default();
        let now = Instant::now();
        s.handle(&value("A", 1.0, MavParamType::MAV_PARAM_TYPE_REAL32, 0, 2), now);
        s.handle(&value("B", 1.0, MavParamType::MAV_PARAM_TYPE_REAL32, 1, 2), now);
        assert_eq!(s.write_state("A"), None);
        s.set(T, "A", 2.5, now);
        s.set(T, "B", 3.0, now);
        assert_eq!(s.write_state("A"), Some(WriteState::Pending));
        s.handle(&value("A", 2.5, MavParamType::MAV_PARAM_TYPE_REAL32, 0, 2), now);
        assert_eq!(s.write_state("A"), Some(WriteState::Written));
        let mut t = now;
        for _ in 0..MAX_SET_TRIES {
            t += RETRY_AFTER + Duration::from_millis(1);
            s.tick(T, t);
        }
        assert_eq!(s.write_state("B"), Some(WriteState::NoResponse));
        // A new write clears the old result.
        s.set(T, "A", 3.0, t);
        assert_eq!(s.write_state("A"), Some(WriteState::Pending));
    }

    #[test]
    fn typed_values_must_fit_the_parameter_type() {
        use MavParamType::*;
        assert_eq!(parse_value(" 140 ", MAV_PARAM_TYPE_INT16), Ok(140.0));
        assert_eq!(parse_value("-0.25", MAV_PARAM_TYPE_REAL32), Ok(-0.25));
        assert_eq!(parse_value("1e3", MAV_PARAM_TYPE_REAL32), Ok(1000.0));
        assert!(
            parse_value("12x", MAV_PARAM_TYPE_REAL32)
                .unwrap_err()
                .contains("not a number")
        );
        assert!(parse_value("", MAV_PARAM_TYPE_REAL32).is_err());
        assert!(parse_value("NaN", MAV_PARAM_TYPE_REAL32).is_err());
        assert!(parse_value("inf", MAV_PARAM_TYPE_REAL32).is_err());
        assert!(parse_value("1e39", MAV_PARAM_TYPE_REAL32).is_err());
        assert!(parse_value("12.7", MAV_PARAM_TYPE_INT32).unwrap_err().contains("whole"));
        assert_eq!(parse_value("127", MAV_PARAM_TYPE_INT8), Ok(127.0));
        assert_eq!(
            parse_value("128", MAV_PARAM_TYPE_INT8).unwrap_err(),
            "Type a value from -128 to 127"
        );
        assert!(parse_value("-1", MAV_PARAM_TYPE_UINT8).is_err());
        assert!(parse_value("70000", MAV_PARAM_TYPE_INT16).is_err());
    }
}
