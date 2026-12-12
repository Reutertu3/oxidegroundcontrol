use std::time::{Duration, Instant};

use eframe::egui::{self, Align2, Color32, RichText};
use mavlink::dialects::ardupilotmega::MavType;

use super::{App, theme};
use crate::calibration::{CalState, SIDES, Sensor};
use crate::firmware::{self, Image, Stage};
use crate::manager::{Command, Shared, VehicleCmd, VehicleCtx};
use crate::param_meta::MetaMap;
use crate::releases::{self, Channel, Stack, Vehicle};
use crate::sensors;
use crate::vehicle::{Firmware, RATE_WINDOW};

/// A download in the background: `None` while it runs.
type Pending<T> = std::sync::Arc<std::sync::Mutex<Option<Result<T, String>>>>;

/// The firmware versions on the release servers, downloaded once when the Firmware tab shows them.
#[derive(Default)]
pub struct Available {
    ardupilot: Option<Pending<releases::Versions>>,
    px4: Option<Pending<(String, Option<String>)>>,
    /// The Betaflight releases for this target.
    betaflight: Option<(String, Pending<Vec<releases::BetaflightRelease>>)>,
    /// The Betaflight release to build; None for the newest of the channel.
    bf_release: Option<String>,
    /// The build options of a release: all, and the preselected ones.
    bf_options: Option<(String, BuildOptions)>,
    /// The chosen build options, for this release.
    bf_chosen: Option<(String, std::collections::BTreeSet<String>)>,
}

type BuildOptions = Pending<(Vec<releases::BuildOption>, Vec<String>)>;

fn fetch<T: Send + 'static>(
    ctx: &egui::Context,
    get: impl FnOnce() -> Result<T, String> + Send + 'static,
) -> Pending<T> {
    let pending: Pending<T> = Default::default();
    let (out, ctx) = (pending.clone(), ctx.clone());
    std::thread::spawn(move || {
        *out.lock().unwrap() = Some(get());
        ctx.request_repaint();
    });
    pending
}

#[derive(Clone, Copy, PartialEq, Eq, Default)]
pub enum Tab {
    #[default]
    Summary,
    Sensors,
    Radio,
    FlightModes,
    Frame,
    Power,
    Motors,
    Outputs,
    Esc,
    EscFirmware,
    Osd,
    Safety,
    Hardware,
    Tuning,
    Joystick,
    Logs,
    Firmware,
    /// Betaflight only.
    Ports,
    /// Betaflight only.
    Configuration,
    /// Betaflight only.
    Vtx,
}

const TABS: [(Tab, &str); 20] = [
    (Tab::Summary, "Summary"),
    (Tab::Ports, "Ports"),
    (Tab::Configuration, "Configuration"),
    (Tab::Sensors, "Sensors"),
    (Tab::Radio, "Radio"),
    (Tab::FlightModes, "Flight modes"),
    (Tab::Frame, "Frame"),
    (Tab::Power, "Power"),
    (Tab::Motors, "Motors"),
    (Tab::Outputs, "Outputs"),
    (Tab::Esc, "ESC"),
    (Tab::EscFirmware, "ESC firmware"),
    (Tab::Osd, "OSD"),
    (Tab::Vtx, "VTX"),
    (Tab::Safety, "Safety"),
    (Tab::Hardware, "Optional hardware"),
    (Tab::Tuning, "Tuning"),
    (Tab::Joystick, "Joystick"),
    (Tab::Logs, "Logs"),
    (Tab::Firmware, "Firmware"),
];

/// The summary of a Betaflight board: what MSP gives. The MAVLink summary would ask for data that the board does
/// not send.
fn betaflight_summary(ui: &mut egui::Ui, v: &crate::vehicle::Vehicle) {
    ui.label(RichText::new("Flight controller").strong());
    ui.add_space(theme::SPACE_1);
    let mut short = Vec::new();
    let version = v.version_text().map_or(String::new(), |t| format!(" {t}"));
    short.push(("Firmware".to_string(), format!("Betaflight{version}").into()));
    if let Some((board, _)) = &v.board {
        short.push(("Betaflight target".to_string(), board.clone().into()));
    }
    short.push(("State".to_string(), if v.armed { "Armed" } else { "Disarmed" }.into()));
    if let (false, Some(problems)) = (v.armed, &v.betaflight_arming) {
        let text = if problems.is_empty() {
            "Ready".into()
        } else {
            problems.join(", ")
        };
        short.push(("Arming".to_string(), text.into()));
    }
    if let Some(volts) = v.battery_v {
        short.push(("Battery".to_string(), theme::data(format!("{volts:.2} V"))));
    }
    summary_grid(ui, "summary", short, Vec::new());
    ui.add_space(theme::SPACE_2);
    ui.label(theme::caption(
        "The target is the board configuration in the firmware, not the board itself: a copy of a board often uses \
         the target of the original.",
    ));
    ui.label(theme::caption(
        "Betaflight support is experimental. Oxide reads the attitude, the battery and the sensors, calibrates the \
         accelerometer and the compass, and sets the ESCs and the firmware.",
    ));
}

/// The tabs that operate on a Betaflight board. The others need MAVLink.
const BETAFLIGHT_TABS: &[Tab] = &[
    Tab::Summary,
    Tab::Ports,
    Tab::Configuration,
    Tab::Sensors,
    Tab::Power,
    Tab::Safety,
    Tab::Radio,
    Tab::FlightModes,
    Tab::Tuning,
    Tab::Motors,
    Tab::Osd,
    Tab::Vtx,
    Tab::Logs,
    Tab::Esc,
    Tab::EscFirmware,
    Tab::Firmware,
];

/// Betaflight PIDs: the columns and the CLI name of each, `{}` for the axis. Before 2025.12, `d_{}` is the
/// maximum and `d_min_{}` the minimum; since then `d_{}` is the base and `d_max_{}` the maximum.
const BF_PID_COLUMNS: [(&str, &str); 6] = [
    ("P", "p_{}"),
    ("I", "i_{}"),
    ("D", "d_{}"),
    ("D min", "d_min_{}"),
    ("D max", "d_max_{}"),
    ("FF", "f_{}"),
];

/// Betaflight rates: the columns and the CLI name of each.
const BF_RATE_COLUMNS: [(&str, &str); 4] = [
    ("Center", "{}_rc_rate"),
    ("Max", "{}_srate"),
    ("Expo", "{}_expo"),
    ("Limit", "{}_rate_limit"),
];

const BF_SIMPLIFIED: ParamRows = &[
    ("simplified_pids_mode", "Simplified PIDs", "", None),
    ("simplified_master_multiplier", "Master multiplier", "%", None),
    ("simplified_pi_gain", "PI gain", "%", None),
    ("simplified_i_gain", "I gain", "%", None),
    ("simplified_d_gain", "D gain", "%", None),
    ("simplified_dmax_gain", "D max gain", "%", None),
    ("simplified_feedforward_gain", "Feedforward gain", "%", None),
    ("simplified_pitch_d_gain", "Pitch D gain", "%", None),
    ("simplified_pitch_pi_gain", "Pitch PI gain", "%", None),
];

const BF_FILTERS: ParamRows = &[
    ("simplified_gyro_filter", "Simplified gyro filter", "", None),
    ("simplified_gyro_filter_multiplier", "Gyro filter multiplier", "%", None),
    ("simplified_dterm_filter", "Simplified D-term filter", "", None),
    (
        "simplified_dterm_filter_multiplier",
        "D-term filter multiplier",
        "%",
        None,
    ),
    ("gyro_lpf1_static_hz", "Gyro lowpass 1", "Hz", None),
    ("gyro_lpf1_dyn_min_hz", "Gyro lowpass 1 dynamic min", "Hz", None),
    ("gyro_lpf1_dyn_max_hz", "Gyro lowpass 1 dynamic max", "Hz", None),
    ("gyro_lpf2_static_hz", "Gyro lowpass 2", "Hz", None),
    ("dterm_lpf1_static_hz", "D-term lowpass 1", "Hz", None),
    ("dterm_lpf1_dyn_min_hz", "D-term lowpass 1 dynamic min", "Hz", None),
    ("dterm_lpf1_dyn_max_hz", "D-term lowpass 1 dynamic max", "Hz", None),
    ("dterm_lpf2_static_hz", "D-term lowpass 2", "Hz", None),
    ("dyn_notch_count", "Dynamic notch count", "", None),
    ("dyn_notch_q", "Dynamic notch Q", "", None),
    ("dyn_notch_min_hz", "Dynamic notch min", "Hz", None),
    ("dyn_notch_max_hz", "Dynamic notch max", "Hz", None),
];

const BF_MOTORS: ParamRows = &[
    ("motor_pwm_protocol", "Motor protocol", "", None),
    ("dshot_bidir", "Bidirectional DShot", "", None),
    ("motor_poles", "Motor poles", "", None),
    ("dshot_idle_value", "Motor idle (0.01 %)", "", None),
    ("motor_pwm_rate", "PWM rate (not DShot)", "Hz", None),
    ("motor_output_limit", "Motor output limit", "%", None),
    ("yaw_motors_reversed", "Motor direction reversed", "", None),
];

const BF_BOARD: ParamRows = &[
    ("align_board_roll", "Board roll", "°", None),
    ("align_board_pitch", "Board pitch", "°", None),
    ("align_board_yaw", "Board yaw", "°", None),
    ("gyro_1_sensor_align", "Gyro alignment", "", None),
    ("pid_process_denom", "PID loop divider", "", None),
    ("small_angle", "Max angle to arm", "°", None),
    ("beeper_dshot_beacon_tone", "DShot beacon tone", "", None),
];

/// The serial port columns after the functions: the parameter field and the title.
const BF_PORT_BAUDS: [(&str, &str); 4] = [
    ("msp_baud", "MSP"),
    ("gps_baud", "GPS"),
    ("telemetry_baud", "Telemetry"),
    ("blackbox_baud", "Blackbox"),
];

/// The adjustment functions (`adjustmentFunction_e` of fc/rc_adjustments.h); the last is from Betaflight 2025.12.
const BF_ADJUSTMENTS: &[&str] = &[
    "None",
    "RC rate",
    "RC expo",
    "Throttle expo",
    "Pitch and roll rate",
    "Yaw rate",
    "Pitch and roll P",
    "Pitch and roll I",
    "Pitch and roll D",
    "Yaw P",
    "Yaw I",
    "Yaw D",
    "Rate profile",
    "Pitch rate",
    "Roll rate",
    "Pitch P",
    "Pitch I",
    "Pitch D",
    "Roll P",
    "Roll I",
    "Roll D",
    "Yaw RC rate",
    "Pitch and roll feedforward",
    "Feedforward transition",
    "Horizon strength",
    "Roll RC rate",
    "Pitch RC rate",
    "Roll RC expo",
    "Pitch RC expo",
    "PID audio",
    "Pitch feedforward",
    "Roll feedforward",
    "Yaw feedforward",
    "OSD profile",
    "LED profile",
    "LED dimmer",
];

const BF_POWER: ParamRows = &[
    ("battery_meter", "Voltage meter", "", None),
    ("current_meter", "Current meter", "", None),
    ("bat_capacity", "Capacity", "mAh", None),
    ("force_battery_cell_count", "Cell count (0 = auto)", "", None),
    ("vbat_max_cell_voltage", "Max cell voltage (0.01 V)", "", None),
    ("vbat_full_cell_voltage", "Full cell voltage (0.01 V)", "", None),
    ("vbat_warning_cell_voltage", "Warning cell voltage (0.01 V)", "", None),
    ("vbat_min_cell_voltage", "Min cell voltage (0.01 V)", "", None),
    ("vbat_scale", "Voltage scale", "", None),
    ("ibata_scale", "Current scale", "", None),
    ("ibata_offset", "Current offset", "", None),
    ("vbat_sag_compensation", "Sag compensation", "%", None),
];

const BF_FAILSAFE: ParamRows = &[
    ("failsafe_procedure", "Procedure (stage 2)", "", None),
    ("failsafe_delay", "Delay before stage 2 (0.1 s)", "", None),
    ("failsafe_off_delay", "Landing time (0.1 s)", "", None),
    ("failsafe_throttle", "Landing throttle", "µs", None),
    (
        "failsafe_throttle_low_delay",
        "Low throttle disarm time (0.1 s)",
        "",
        None,
    ),
    ("failsafe_switch_mode", "Failsafe switch", "", None),
    ("failsafe_recovery_delay", "Recovery delay (0.1 s)", "", None),
    ("failsafe_stick_threshold", "Stick threshold for recovery", "%", None),
];

const BF_GPS_RESCUE: ParamRows = &[
    ("gps_rescue_min_sats", "Min satellites", "", None),
    ("gps_rescue_min_start_dist", "Min distance from home", "m", None),
    ("gps_rescue_alt_mode", "Altitude mode", "", None),
    ("gps_rescue_return_alt", "Return altitude", "m", None),
    ("gps_rescue_initial_climb", "Initial climb", "m", None),
    ("gps_rescue_ascend_rate", "Climb rate", "cm/s", None),
    ("gps_rescue_ground_speed", "Ground speed", "cm/s", None),
    ("gps_rescue_max_angle", "Max angle", "°", None),
    ("gps_rescue_descent_dist", "Descent distance", "m", None),
    ("gps_rescue_descend_rate", "Descent rate", "cm/s", None),
    ("gps_rescue_landing_alt", "Landing altitude", "m", None),
    ("gps_rescue_throttle_hover", "Hover throttle", "µs", None),
    ("gps_rescue_sanity_checks", "Sanity checks", "", None),
    ("gps_rescue_allow_arming_without_fix", "Arm without GPS fix", "", None),
];

const BF_TUNING_OTHER: ParamRows = &[
    ("tpa_rate", "TPA rate", "%", None),
    ("tpa_breakpoint", "TPA breakpoint", "µs", None),
    ("anti_gravity_gain", "Anti gravity gain", "", None),
    ("iterm_relax", "I-term relax", "", None),
    ("feedforward_boost", "Feedforward boost", "", None),
    ("thrust_linear", "Thrust linearization", "%", None),
];

/// One mode range on the channel scale, 900 to 2100 µs, with the live channel value.
fn range_bar(ui: &mut egui::Ui, r: crate::msp::ModeRange, value: Option<u16>, on: bool) {
    let (rect, _) = ui.allocate_exact_size(theme::MODE_RANGE_BAR, egui::Sense::hover());
    let x = |us: u16| rect.left() + f32::from(us.clamp(900, 2100) - 900) / 1200.0 * rect.width();
    let radius = theme::radius_control();
    let painter = ui.painter();
    painter.rect_filled(rect, radius, theme::hairline());
    let range = egui::Rect::from_x_y_ranges(
        x(crate::msp::ModeRange::us(r.start))..=x(crate::msp::ModeRange::us(r.end)),
        rect.y_range(),
    );
    painter.rect_filled(range, radius, if on { theme::engaged() } else { theme::muted() });
    if let Some(v) = value {
        painter.vline(x(v), rect.y_range(), egui::Stroke::new(2.0, theme::text()));
    }
}

/// The name of a channel of Betaflight: its channels come after the channel map, sticks first.
fn betaflight_channel(i: usize) -> String {
    ["Roll", "Pitch", "Yaw", "Throttle"]
        .get(i)
        .map_or_else(|| format!("AUX {}", i - 3), |n| n.to_string())
}

/// The functions of the Betaflight channel map, in the order of MSP_RX_MAP.
const MAP_LETTERS: &[u8; 8] = b"AERT1234";

/// The channel map as Betaflight writes it: the letter of the function of each receiver channel.
fn map_text(map: &[u8]) -> String {
    let mut out = vec![b'-'; map.len()];
    for (letter, &channel) in MAP_LETTERS.iter().zip(map) {
        if let Some(o) = out.get_mut(usize::from(channel)) {
            *o = *letter;
        }
    }
    String::from_utf8_lossy(&out).into_owned()
}

/// MSP_RX_MAP from a map text such as `TAER1234`.
fn map_from_text(text: &str) -> Option<Vec<u8>> {
    MAP_LETTERS
        .iter()
        .map(|l| text.bytes().position(|b| b == *l).map(|p| p as u8))
        .collect()
}

const NAV_WIDTH: f32 = 160.0;
/// Settings grids: labels on one keyline, controls on the next.
pub(super) const GRID: [f32; 2] = [theme::SPACE_6, theme::SPACE_2];
const GRAPH_WIDTH: f32 = 560.0;
const GRAPH_HEIGHT: f32 = 160.0;
/// deg/s. The graph never zooms in further, so that sensor noise on the ground stays small.
const MIN_GRAPH_SCALE: f32 = 10.0;
/// The time constant of the drawn RC bars. RC_CHANNELS comes at 2 to 4 Hz on many links; the bars glide between the
/// messages, as the attitude instrument does.
const RC_SMOOTHING: f32 = 0.1;

/// The RC channels as drawn. They follow the received values with a short lag. The numbers show the received values.
#[derive(Default)]
pub struct ShownRc {
    values: Vec<f32>,
    at: Option<Instant>,
}

impl ShownRc {
    /// Moves towards `rc`. Returns true while a bar still moves.
    fn follow(&mut self, rc: &[u16], now: Instant) -> bool {
        // The first frame, or the first after a pause, starts at the received values.
        let dt = self.at.map_or(f32::INFINITY, |t| (now - t).as_secs_f32());
        self.at = Some(now);
        if self.values.len() != rc.len() {
            self.values = rc.iter().map(|&v| f32::from(v)).collect();
            return false;
        }
        let k = 1.0 - (-dt / RC_SMOOTHING).exp();
        let mut moving = false;
        for (shown, &v) in self.values.iter_mut().zip(rc) {
            let rest = f32::from(v) - *shown;
            *shown += rest * k;
            moving |= (rest * (1.0 - k)).abs() > 0.5;
        }
        moving
    }
}

pub(super) type Options = &'static [(f64, &'static str)];

const AP_MAG_SETTINGS: &[(&str, &str)] = &[
    ("COMPASS_ENABLE", "Compasses"),
    ("COMPASS_CAL_FIT", "Calibration fitness"),
    ("COMPASS_AUTO_ROT", "Find the orientation"),
    ("COMPASS_LEARN", "Learn offsets in flight"),
    ("COMPASS_OFFS_MAX", "Largest offset"),
    ("COMPASS_AUTODEC", "Automatic declination"),
    ("COMPASS_DEC", "Declination"),
    ("AHRS_ORIENTATION", "Board orientation"),
];

const PX4_MAG_SETTINGS: &[(&str, &str)] = &[
    ("SYS_HAS_MAG", "Compasses"),
    ("CAL_MAG_SIDES", "Calibration sides"),
    ("SENS_MAG_AUTOROT", "Find the orientation"),
    ("SENS_MAG_AUTOCAL", "Calibrate in flight"),
    ("SENS_BOARD_ROT", "Board orientation"),
];

/// The parameters of one compass slot. ArduPilot sorts its slots by priority at boot.
struct MagSlot {
    id: String,
    /// ArduPilot: the use flag. PX4: the priority, where 0 disables the compass.
    enable: String,
    /// ArduPilot only: internal or external.
    mount: Option<String>,
    orient: String,
    offsets: Option<[String; 3]>,
}

/// "Internal" or "External" for a compass, from the parameter that holds its device ID.
fn compass_mount(id_param: &str, value: impl Fn(&str) -> Option<f64>) -> Option<&'static str> {
    let (param, internal) = match id_param.strip_prefix("COMPASS_DEV_ID") {
        Some("") => ("COMPASS_EXTERNAL".to_string(), 0.0),
        Some(n) => (format!("COMPASS_EXTERN{n}"), 0.0),
        // PX4 marks an internal compass with rotation -1.
        None => (
            format!("CAL_MAG{}_ROT", id_param.strip_prefix("CAL_MAG")?.strip_suffix("_ID")?),
            -1.0,
        ),
    };
    Some(if value(&param)? == internal {
        "Internal"
    } else {
        "External"
    })
}

fn mag_slots(px4: bool) -> Vec<MagSlot> {
    if px4 {
        return (0..4)
            .map(|n| MagSlot {
                id: format!("CAL_MAG{n}_ID"),
                enable: format!("CAL_MAG{n}_PRIO"),
                mount: None,
                orient: format!("CAL_MAG{n}_ROT"),
                offsets: None,
            })
            .collect();
    }
    (1..=3)
        .map(|n| {
            let suffix = if n == 1 { String::new() } else { n.to_string() };
            MagSlot {
                id: format!("COMPASS_DEV_ID{suffix}"),
                enable: format!("COMPASS_USE{suffix}"),
                mount: Some(if n == 1 {
                    "COMPASS_EXTERNAL".into()
                } else {
                    format!("COMPASS_EXTERN{n}")
                }),
                orient: format!("COMPASS_ORIENT{suffix}"),
                offsets: Some(["X", "Y", "Z"].map(|a| format!("COMPASS_OFS{suffix}_{a}"))),
            }
        })
        .collect()
}

fn ap_suffix(n: usize) -> String {
    if n == 1 { String::new() } else { n.to_string() }
}

/// One row of the compass table: the priority (from 1), the device ID and the index of its slot in `mag_slots`.
/// ArduPilot sorts its slots by COMPASS_PRIOn_ID only at boot, so a new order shows here before the reboot.
fn ap_compass_rows(value: impl Fn(&str) -> Option<f64>) -> Vec<(usize, f64, Option<usize>)> {
    let dev = |j: usize| value(&format!("COMPASS_DEV_ID{}", ap_suffix(j)));
    (1..=3)
        .filter_map(|k| match value(&format!("COMPASS_PRIO{k}_ID")) {
            Some(id) => (id != 0.0).then(|| (k, id, (1..=3).find(|&j| dev(j) == Some(id)).map(|j| j - 1))),
            // Firmware without priorities: the slot is the priority.
            None => dev(k).filter(|id| *id != 0.0).map(|id| (k, id, Some(k - 1))),
        })
        .collect()
}

const AP_FS_ACTIONS: Options = &[
    (0.0, "Disabled"),
    (1.0, "Return"),
    (2.0, "Continue mission"),
    (3.0, "Land"),
    (4.0, "SmartRTL or Return"),
    (5.0, "SmartRTL or Land"),
];
const AP_GCS_ACTIONS: Options = &[
    (0.0, "Disabled"),
    (1.0, "Return"),
    (2.0, "Continue mission"),
    (3.0, "SmartRTL or Return"),
    (4.0, "SmartRTL or Land"),
    (5.0, "Land"),
];
const AP_BATT_ACTIONS: Options = &[
    (0.0, "None"),
    (1.0, "Land"),
    (2.0, "Return"),
    (3.0, "SmartRTL or Return"),
    (4.0, "SmartRTL or Land"),
    (5.0, "Terminate"),
];
const PX4_LOSS_ACTIONS: Options = &[
    (0.0, "Disabled"),
    (1.0, "Hold"),
    (2.0, "Return"),
    (3.0, "Land"),
    (5.0, "Terminate"),
    (6.0, "Lockdown"),
];
const ON_OFF: Options = &[(0.0, "Off"), (1.0, "On")];

/// PX4 output functions (PWM_MAIN_FUNCn and the others), from the PX4 parameter reference.
const PX4_FUNCTIONS: Options = &[
    (0.0, "Disabled"),
    (1.0, "Constant min"),
    (2.0, "Constant max"),
    (101.0, "Motor 1"),
    (102.0, "Motor 2"),
    (103.0, "Motor 3"),
    (104.0, "Motor 4"),
    (105.0, "Motor 5"),
    (106.0, "Motor 6"),
    (107.0, "Motor 7"),
    (108.0, "Motor 8"),
    (109.0, "Motor 9"),
    (110.0, "Motor 10"),
    (111.0, "Motor 11"),
    (112.0, "Motor 12"),
    (201.0, "Servo 1"),
    (202.0, "Servo 2"),
    (203.0, "Servo 3"),
    (204.0, "Servo 4"),
    (205.0, "Servo 5"),
    (206.0, "Servo 6"),
    (207.0, "Servo 7"),
    (208.0, "Servo 8"),
    (400.0, "Landing gear"),
    (401.0, "Parachute"),
    (420.0, "Gimbal roll"),
    (421.0, "Gimbal pitch"),
    (422.0, "Gimbal yaw"),
    (430.0, "Gripper"),
    (2000.0, "Camera trigger"),
];

/// ArduPilot SERVOn_FUNCTION values.
const AP_FUNCTIONS: Options = &[
    (-1.0, "GPIO"),
    (0.0, "Disabled"),
    (1.0, "RC pass-through"),
    (2.0, "Flap"),
    (4.0, "Aileron"),
    (6.0, "Mount yaw"),
    (7.0, "Mount pitch"),
    (8.0, "Mount roll"),
    (10.0, "Camera trigger"),
    (19.0, "Elevator"),
    (21.0, "Rudder"),
    (26.0, "Ground steering"),
    (27.0, "Parachute"),
    (28.0, "Gripper"),
    (29.0, "Landing gear"),
    (33.0, "Motor 1"),
    (34.0, "Motor 2"),
    (35.0, "Motor 3"),
    (36.0, "Motor 4"),
    (37.0, "Motor 5"),
    (38.0, "Motor 6"),
    (39.0, "Motor 7"),
    (40.0, "Motor 8"),
    (82.0, "Motor 9"),
    (83.0, "Motor 10"),
    (84.0, "Motor 11"),
    (85.0, "Motor 12"),
    (70.0, "Throttle"),
    (73.0, "Throttle left"),
    (74.0, "Throttle right"),
];

/// (parameter, label, unit, choices). Rows only appear when the vehicle has the parameter.
pub(super) type ParamRows = &'static [(&'static str, &'static str, &'static str, Option<Options>)];

const SAFETY: ParamRows = &[
    ("FS_THR_ENABLE", "Radio loss", "", Some(AP_FS_ACTIONS)),
    ("FS_THR_VALUE", "Radio loss below", "µs", None),
    ("THR_FAILSAFE", "Radio loss failsafe", "", Some(ON_OFF)),
    ("FS_GCS_ENABLE", "Ground station loss", "", Some(AP_GCS_ACTIONS)),
    ("BATT_LOW_VOLT", "Low battery at", "V", None),
    ("BATT_FS_LOW_ACT", "Low battery action", "", Some(AP_BATT_ACTIONS)),
    ("BATT_CRT_VOLT", "Critical battery at", "V", None),
    ("BATT_FS_CRT_ACT", "Critical battery action", "", Some(AP_BATT_ACTIONS)),
    ("RTL_ALT", "Return altitude", "cm", None),
    ("RTL_ALTITUDE", "Return altitude", "m", None),
    ("ARMING_CHECK", "Arming checks (1 = all)", "", None),
    ("NAV_RCL_ACT", "Radio loss", "", Some(PX4_LOSS_ACTIONS)),
    ("COM_RC_LOSS_T", "Radio loss after", "s", None),
    ("NAV_DLL_ACT", "Data link loss", "", Some(PX4_LOSS_ACTIONS)),
    (
        "COM_LOW_BAT_ACT",
        "Low battery action",
        "",
        Some(&[(0.0, "Warning"), (2.0, "Land"), (3.0, "Return, land at emergency")]),
    ),
    ("BAT_LOW_THR", "Low battery at (0–1)", "", None),
    ("BAT_CRIT_THR", "Critical battery at (0–1)", "", None),
    ("BAT_EMERGEN_THR", "Emergency battery at (0–1)", "", None),
    ("RTL_RETURN_ALT", "Return altitude", "m", None),
    ("COM_DISARM_LAND", "Disarm after landing", "s", None),
];

/// Setup, Optional hardware: ArduPilot and PX4 rows together; a row shows only when the vehicle has the parameter.
const RANGEFINDER: ParamRows = &[
    ("RNGFND1_TYPE", "Type", "", None),
    ("RNGFND1_ORIENT", "Orientation", "", None),
    ("RNGFND1_MIN_CM", "Shortest distance", "cm", None),
    ("RNGFND1_MAX_CM", "Longest distance", "cm", None),
    ("RNGFND1_MIN", "Shortest distance", "m", None),
    ("RNGFND1_MAX", "Longest distance", "m", None),
    ("RNGFND1_GNDCLEAR", "Distance to the ground when landed", "cm", None),
    ("RNGFND1_GNDCLR", "Distance to the ground when landed", "m", None),
    ("EKF2_RNG_CTRL", "Use for the height", "", None),
    ("EKF2_MIN_RNG", "Distance to the ground when landed", "m", None),
    ("EKF2_RNG_A_HMAX", "Highest height for range aiding", "m", None),
    ("SENS_EN_LL40LS", "LidarLite", "", None),
    ("SENS_EN_TFMINI", "Benewake TFmini", "", None),
    ("SENS_EN_SF1XX", "LightWare SF1xx", "", None),
];

const AIRSPEED: ParamRows = &[
    ("ARSPD_TYPE", "Type", "", None),
    ("ARSPD_USE", "Use for control", "", None),
    ("ARSPD_PIN", "Analog pin", "", None),
    ("ARSPD_RATIO", "Ratio", "", None),
    ("ARSPD_TUBE_ORDR", "Tube order", "", None),
    ("ARSPD_AUTOCAL", "Calibrate in flight", "", None),
    ("ASPD_PRIMARY", "Primary sensor", "", None),
    ("SENS_EN_MS4525DO", "MS4525DO", "", None),
    ("SENS_EN_SDP3X", "Sensirion SDP3x", "", None),
    ("CAL_AIR_CMODEL", "Tube model", "", None),
    ("CAL_AIR_TUBELEN", "Tube length", "m", None),
    ("ASPD_SCALE_1", "Scale", "", None),
];

const FLOW: ParamRows = &[
    ("FLOW_TYPE", "Type", "", None),
    ("FLOW_FXSCALER", "X scale", "", None),
    ("FLOW_FYSCALER", "Y scale", "", None),
    ("FLOW_ORIENT_YAW", "Yaw orientation", "cdeg", None),
    ("SENS_FLOW_ROT", "Orientation", "", None),
    ("SENS_FLOW_MINHGT", "Lowest height", "m", None),
    ("SENS_FLOW_MAXHGT", "Highest height", "m", None),
    ("EKF2_OF_CTRL", "Use for the position", "", None),
    ("EKF2_OF_QMIN", "Lowest quality", "", None),
];

/// Shown in Plan, Geofence.
pub(super) const FENCE: ParamRows = &[
    ("FENCE_ENABLE", "Geofence", "", Some(ON_OFF)),
    (
        "FENCE_ACTION",
        "Breach action",
        "",
        Some(&[
            (0.0, "Report only"),
            (1.0, "Return or land"),
            (2.0, "Land"),
            (3.0, "SmartRTL, return or land"),
            (4.0, "Brake or land"),
            (5.0, "SmartRTL or land"),
        ]),
    ),
    ("FENCE_ALT_MAX", "Max altitude", "m", None),
    ("FENCE_RADIUS", "Max distance from home", "m", None),
    ("FENCE_MARGIN", "Margin", "m", None),
    (
        "GF_ACTION",
        "Breach action",
        "",
        Some(&[
            (0.0, "None"),
            (1.0, "Warning"),
            (2.0, "Hold"),
            (3.0, "Return"),
            (4.0, "Terminate"),
            (5.0, "Land"),
        ]),
    ),
    ("GF_MAX_HOR_DIST", "Max distance from home (0 = off)", "m", None),
    ("GF_MAX_VER_DIST", "Max altitude (0 = off)", "m", None),
];

const TUNING: ParamRows = &[
    ("ATC_ANG_RLL_P", "Roll angle P", "", None),
    ("ATC_ANG_PIT_P", "Pitch angle P", "", None),
    ("ATC_ANG_YAW_P", "Yaw angle P", "", None),
    ("ATC_RAT_RLL_P", "Roll rate P", "", None),
    ("ATC_RAT_RLL_I", "Roll rate I", "", None),
    ("ATC_RAT_RLL_D", "Roll rate D", "", None),
    ("ATC_RAT_PIT_P", "Pitch rate P", "", None),
    ("ATC_RAT_PIT_I", "Pitch rate I", "", None),
    ("ATC_RAT_PIT_D", "Pitch rate D", "", None),
    ("ATC_RAT_YAW_P", "Yaw rate P", "", None),
    ("ATC_RAT_YAW_I", "Yaw rate I", "", None),
    ("ATC_INPUT_TC", "Input time constant", "s", None),
    ("GCS_PID_MASK", "Graph data (7 = roll, pitch, yaw)", "", None),
    ("MC_ROLL_P", "Roll angle P", "", None),
    ("MC_PITCH_P", "Pitch angle P", "", None),
    ("MC_YAW_P", "Yaw angle P", "", None),
    ("MC_ROLLRATE_P", "Roll rate P", "", None),
    ("MC_ROLLRATE_I", "Roll rate I", "", None),
    ("MC_ROLLRATE_D", "Roll rate D", "", None),
    ("MC_PITCHRATE_P", "Pitch rate P", "", None),
    ("MC_PITCHRATE_I", "Pitch rate I", "", None),
    ("MC_PITCHRATE_D", "Pitch rate D", "", None),
    ("MC_YAWRATE_P", "Yaw rate P", "", None),
    ("MC_YAWRATE_I", "Yaw rate I", "", None),
    ("MPC_XY_VEL_P_ACC", "Horizontal velocity P", "", None),
    ("MPC_Z_VEL_P_ACC", "Vertical velocity P", "", None),
];

/// Label and value pairs of the summary: two pairs in a row, then the long values, one in a row.
fn summary_grid(ui: &mut egui::Ui, id: &str, short: Vec<(String, RichText)>, long: Vec<(String, RichText)>) {
    let pair = |ui: &mut egui::Ui, (k, v): (String, RichText)| {
        ui.label(theme::caption(k));
        ui.label(v);
    };
    egui::Grid::new(id).num_columns(4).spacing(GRID).show(ui, |ui| {
        for (i, item) in short.into_iter().enumerate() {
            pair(ui, item);
            if i % 2 == 1 {
                ui.end_row();
            }
        }
    });
    if !long.is_empty() {
        egui::Grid::new(format!("{id}_long"))
            .num_columns(2)
            .spacing(GRID)
            .show(ui, |ui| {
                for item in long {
                    pair(ui, item);
                    ui.end_row();
                }
            });
    }
}

/// ArduPilot peripheral types for the summary: (parameter, label). The values are named from the documentation.
const PERIPHERALS: &[(&str, &str)] = &[
    ("GPS1_TYPE", "GPS"),
    ("GPS_TYPE", "GPS"),
    ("GPS2_TYPE", "GPS 2"),
    ("GPS_TYPE2", "GPS 2"),
    ("BATT_MONITOR", "Battery monitor"),
    ("BATT2_MONITOR", "Battery monitor 2"),
    ("RNGFND1_TYPE", "Rangefinder"),
    ("FLOW_TYPE", "Optical flow"),
    ("ARSPD_TYPE", "Airspeed"),
    ("OSD_TYPE", "OSD"),
    ("MOT_PWM_TYPE", "Motor protocol"),
    ("CAN_P1_DRIVER", "CAN 1"),
    ("CAN_P2_DRIVER", "CAN 2"),
];

const AP_COPTER_FRAMES: Options = &[
    (1.0, "Quad"),
    (2.0, "Hexa"),
    (3.0, "Octa"),
    (4.0, "OctaQuad"),
    (5.0, "Y6"),
    (6.0, "Heli"),
    (7.0, "Tri"),
    (8.0, "Single copter"),
    (9.0, "Coax copter"),
    (10.0, "Bicopter"),
    (11.0, "Heli dual"),
    (12.0, "DodecaHexa"),
    (13.0, "HeliQuad"),
    (14.0, "Deca"),
];
const AP_FRAME_TYPES: Options = &[
    (0.0, "Plus"),
    (1.0, "X"),
    (2.0, "V"),
    (3.0, "H"),
    (4.0, "V-tail"),
    (5.0, "A-tail"),
    (10.0, "Y6B"),
    (11.0, "Y6F"),
    (12.0, "BetaFlight X"),
    (13.0, "DJI X"),
    (14.0, "Clockwise X"),
    (15.0, "I"),
    (18.0, "BetaFlight X reversed"),
];
const AP_ROVER_FRAMES: Options = &[(1.0, "Rover"), (2.0, "Boat"), (3.0, "Balance bot")];
const PX4_AIRFRAMES: Options = &[
    (4001.0, "Generic quadcopter"),
    (6001.0, "Generic hexacopter"),
    (8001.0, "Generic octocopter"),
    (2100.0, "Standard plane"),
    (13000.0, "Standard VTOL"),
    (50000.0, "Generic ground vehicle"),
];

const PX4_FLIGHT_MODES: Options = &[
    (-1.0, "Unassigned"),
    (0.0, "Manual"),
    (8.0, "Stabilized"),
    (6.0, "Acro"),
    (1.0, "Altitude"),
    (2.0, "Position"),
    (3.0, "Mission"),
    (4.0, "Hold"),
    (5.0, "Return"),
    (10.0, "Takeoff"),
    (11.0, "Land"),
    (12.0, "Follow me"),
    (13.0, "Precision land"),
    (7.0, "Offboard"),
];

/// A channel moved less than this during radio calibration is left alone.
const RC_MIN_TRAVEL: u16 = 400;

/// Live radio calibration: the extremes seen on each channel so far.
pub struct RcCal {
    min: Vec<u16>,
    max: Vec<u16>,
}

/// RCn_MIN/MAX/TRIM for every channel that was moved; trims are the current (centred) positions.
fn rc_params(cal: &RcCal, now: &[u16]) -> Vec<(String, f64)> {
    let mut out = Vec::new();
    for (i, ((&lo, &hi), &cur)) in cal.min.iter().zip(&cal.max).zip(now).enumerate() {
        if hi.saturating_sub(lo) < RC_MIN_TRAVEL {
            continue;
        }
        let n = i + 1;
        out.push((format!("RC{n}_MIN"), lo as f64));
        out.push((format!("RC{n}_MAX"), hi as f64));
        out.push((format!("RC{n}_TRIM"), cur.clamp(lo, hi) as f64));
    }
    out
}

/// The flight-mode slot (0–5) a switch position selects, using ArduPilot's PWM bands.
fn mode_slot(pwm: u16) -> usize {
    [1230, 1360, 1490, 1620, 1749]
        .iter()
        .take_while(|&&edge| pwm > edge)
        .count()
}

/// The flight-mode slot (0–5) as PX4 finds it (RCUpdate.cpp): the PWM normalised to −1…1 with the channel's min, trim,
/// max and dead zone, then 6 slots over −1.05…1.05.
fn px4_mode_slot(pwm: u16, [min, trim, max, dz]: [f32; 4], reversed: bool) -> usize {
    let pwm = f32::from(pwm);
    let mut value = if pwm > trim + dz {
        (pwm - trim - dz) / (max - trim - dz)
    } else if pwm < trim - dz {
        (pwm - trim + dz) / (trim - min - dz)
    } else {
        0.0
    };
    if reversed {
        value = -value;
    }
    // A bad calibration (max at trim) gives NaN or infinity: clamp maps infinity, NaN becomes slot 0.
    let value = if value.is_nan() { -1.0 } else { value.clamp(-1.0, 1.0) };
    const SLOTS: f32 = 6.0;
    let (low, high) = (-1.05, 1.05);
    let slot = ((value - low) * SLOTS + 1.0 / SLOTS) / (high - low) + 1.0 / SLOTS;
    (slot as usize).min(5)
}

fn option_name(options: Options, value: f64) -> String {
    options
        .iter()
        .find(|(v, _)| *v == value)
        .map_or_else(|| format!("{value}"), |(_, n)| n.to_string())
}

impl App {
    /// A labelled editor for one parameter; nothing when the vehicle lacks it.
    pub(super) fn param_row(
        &mut self,
        ui: &mut egui::Ui,
        s: &VehicleCtx,
        name: &str,
        label: &str,
        unit: &str,
        options: Option<Options>,
    ) {
        if !s.params.params.contains_key(name) {
            return;
        }
        ui.label(label).on_hover_text(name);
        self.param_value(ui, s, name, unit, options);
        ui.end_row();
    }

    /// The editor of one parameter, without its label.
    fn param_value(&mut self, ui: &mut egui::Ui, s: &VehicleCtx, name: &str, unit: &str, options: Option<Options>) {
        let Some(param) = s.params.params.get(name) else {
            ui.label("");
            return;
        };
        let value = param.value;
        let staged = self.param_changes.get(name).copied();
        let shown = staged.unwrap_or(value);
        ui.horizontal(|ui| {
            match options {
                Some(options) => {
                    egui::ComboBox::from_id_salt(("param", name))
                        .selected_text(option_name(options, shown))
                        .width(200.0)
                        .show_ui(ui, |ui| {
                            for (v, n) in options {
                                if ui.selectable_label(*v == shown, *n).clicked() {
                                    self.stage(name, *v, value);
                                }
                            }
                        });
                }
                // The documentation names the values of many parameters (sensor types, on and off). A parameter with
                // a range keeps the number field: its named values are only special points.
                None if let Some(values) = self
                    .setup_docs
                    .as_ref()
                    .and_then(|d| d.get(name))
                    .filter(|m| m.range.is_none() && !m.values.is_empty())
                    .map(|m| m.values.clone()) =>
                {
                    let selected = values
                        .iter()
                        .find(|(v, _)| *v == shown)
                        .map_or_else(|| format!("{shown}"), |(_, n)| n.clone());
                    egui::ComboBox::from_id_salt(("param", name))
                        .selected_text(selected)
                        .width(200.0)
                        .show_ui(ui, |ui| {
                            for (v, n) in &values {
                                if ui.selectable_label(*v == shown, n).clicked() {
                                    self.stage(name, *v, value);
                                }
                            }
                        });
                }
                None => {
                    let mut edit = shown;
                    // Gains of 0.003 and altitudes of 3000 both need a step that suits them.
                    let speed = (value.abs() * 0.01).max(0.001);
                    let (lo, hi) = crate::params::type_range(param.ptype);
                    let integer = crate::params::is_integer(param.ptype);
                    let r = ui.add(
                        egui::DragValue::new(&mut edit)
                            .suffix(format!(" {unit}"))
                            .speed(if integer { speed.max(0.1) } else { speed })
                            .range(lo..=hi)
                            .max_decimals(if integer { 0 } else { 4 }),
                    );
                    if r.changed() && crate::params::check_value(edit, param.ptype).is_ok() {
                        self.stage(name, edit, value);
                    }
                }
            }
            self.change_status(ui, s, name);
        });
    }

    /// What drives each output: PWM_MAIN/PWM_AUX/UAVCAN_EC on PX4, SERVOn on ArduPilot.
    fn outputs_tab(&mut self, ui: &mut egui::Ui, s: &VehicleCtx) {
        let px4 = s.vehicle.firmware == Firmware::Px4;
        let mut rows: Vec<(String, [String; 4])> = Vec::new();
        if px4 {
            for (prefix, label, count) in [
                ("PWM_MAIN", "Main", 16),
                ("PWM_AUX", "Aux", 8),
                ("UAVCAN_EC", "CAN ESC", 8),
            ] {
                for n in 1..=count {
                    let p = |what: &str| format!("{prefix}_{what}{n}");
                    rows.push((format!("{label} {n}"), [p("FUNC"), p("MIN"), p("MAX"), p("DIS")]));
                }
            }
        } else {
            for n in 1..=32 {
                let p = |what: &str| format!("SERVO{n}_{what}");
                rows.push((format!("Output {n}"), [p("FUNCTION"), p("MIN"), p("MAX"), p("TRIM")]));
            }
        }
        rows.retain(|(_, [function, ..])| s.params.params.contains_key(function));
        if rows.is_empty() {
            ui.label(theme::caption("The vehicle has no output parameters."));
            return;
        }
        ui.label(theme::caption(
            "Remove the propellers before you change an output. A motor output starts at the value \"Min\" when the vehicle arms.",
        ));
        ui.add_space(theme::SPACE_2);
        let functions = if px4 { PX4_FUNCTIONS } else { AP_FUNCTIONS };
        egui::Grid::new("outputs").num_columns(5).spacing(GRID).show(ui, |ui| {
            let last = if px4 { "Disarmed" } else { "Trim" };
            for head in ["Output", "Function", "Min", "Max", last] {
                ui.label(theme::caption(head));
            }
            ui.end_row();
            for (label, [function, min, max, last]) in rows {
                ui.label(label);
                self.param_value(ui, s, &function, "", Some(functions));
                for name in [min, max, last] {
                    self.param_value(ui, s, &name, "µs", None);
                }
                ui.end_row();
            }
        });
    }

    pub(super) fn setup_panel(&mut self, ctx: &egui::Context, sh: &Shared, s: &VehicleCtx) {
        let screen = ctx.content_rect();
        let size = egui::vec2(
            (screen.width() - 2.0 * (theme::EDGE + theme::SPACE_4)).min(theme::PANEL_WIDTH),
            screen.height() - theme::content_top(ctx) - theme::EDGE - 2.0 * theme::SPACE_4,
        );
        theme::card(ctx, "setup", Align2::CENTER_TOP, [0.0, theme::content_top(ctx)], |ui| {
            ui.set_width(size.x);
            ui.set_height(size.y);
            ui.horizontal_top(|ui| {
                ui.vertical(|ui| {
                    ui.set_width(NAV_WIDTH);
                    theme::title(ui, "Setup");
                    ui.add_space(theme::SPACE_2);
                    let betaflight = s.vehicle.firmware == Firmware::Betaflight;
                    let shown = |t: &Tab| {
                        if betaflight {
                            BETAFLIGHT_TABS.contains(t)
                        } else {
                            !matches!(t, Tab::Ports | Tab::Configuration | Tab::Vtx)
                        }
                    };
                    if !shown(&self.setup_tab) {
                        self.setup_tab = Tab::Summary;
                    }
                    for (tab, label) in TABS.into_iter().filter(|(t, _)| shown(t)) {
                        let selected = self.setup_tab == tab;
                        let button = egui::Button::selectable(selected, label)
                            .min_size(egui::vec2(NAV_WIDTH, theme::COMMAND_HEIGHT));
                        if ui.add(button).clicked() {
                            self.setup_tab = tab;
                        }
                    }
                    ui.add_space(theme::SPACE_4);
                    let docs = self.param_docs(ctx, s).0;
                    self.setup_docs = docs.clone();
                    self.write_bar(ui, s, docs.as_deref());
                });
                ui.separator();
                ui.vertical(|ui| {
                    // A fixed width keeps the panel still when the tab or its content changes.
                    ui.set_width(ui.available_width());
                    egui::ScrollArea::both().auto_shrink(false).show(ui, |ui| {
                        let connected = s.vehicle.connected();
                        // An ESC session pauses the telemetry, so the vehicle shows as lost.
                        let esc_session = sh.esc.running.is_some() || sh.esc.connected.is_some();
                        let esc_tab = matches!(self.setup_tab, Tab::Esc | Tab::EscFirmware);
                        if !connected && self.setup_tab != Tab::Firmware && !(esc_session && esc_tab) {
                            ui.label(theme::caption("Connect a vehicle to set it up."));
                            return;
                        }
                        match self.setup_tab {
                            Tab::Summary => self.summary_tab(ui, s),
                            Tab::Sensors => self.sensors_tab(ui, s),
                            Tab::Radio => self.radio_tab(ui, s),
                            Tab::FlightModes => self.modes_tab(ui, s),
                            Tab::Frame => self.frame_tab(ui, s),
                            Tab::Tuning if s.vehicle.firmware == Firmware::Betaflight => self.betaflight_tuning(ui, s),
                            Tab::Power if s.vehicle.firmware == Firmware::Betaflight => self.betaflight_power(ui, s),
                            Tab::Motors if s.vehicle.firmware == Firmware::Betaflight => self.betaflight_motors(ui, s),
                            Tab::Osd if s.vehicle.firmware == Firmware::Betaflight => self.betaflight_osd(ui, s),
                            Tab::Safety if s.vehicle.firmware == Firmware::Betaflight => {
                                if self.betaflight_settings_read(ui, s) {
                                    ui.label(theme::caption(
                                        "Stage 1 holds the failsafe values for the delay; stage 2 then drops, lands or \
                                         starts GPS Rescue. Test the failsafe with the propellers off.",
                                    ));
                                    theme::section(ui, "Failsafe");
                                    self.param_table(ui, s, "bf_failsafe", BF_FAILSAFE);
                                    theme::section(ui, "GPS Rescue");
                                    self.param_table(ui, s, "bf_rescue", BF_GPS_RESCUE);
                                }
                            }
                            Tab::Safety => {
                                self.param_table(ui, s, "safety", SAFETY);
                                ui.label(theme::caption("The geofence settings are in Plan, Geofence."));
                            }
                            Tab::Hardware => self.hardware_tab(ui, s),
                            Tab::Tuning => {
                                ui.label(theme::caption(
                                    "Change gains in small steps and test each change in a hover.",
                                ));
                                self.rate_graph(ui, &s.vehicle);
                                self.param_table(ui, s, "tuning", TUNING);
                            }
                            Tab::Power => self.power_tab(ui, s),
                            Tab::Motors => self.motors_tab(ui, s),
                            Tab::Outputs => self.outputs_tab(ui, s),
                            Tab::Esc => self.esc_tab(ui, sh, s),
                            Tab::EscFirmware => self.esc_firmware_tab(ui, sh),
                            Tab::Osd => self.osd_tab(ui, s),
                            Tab::Joystick => self.joystick_tab(ui, sh, s),
                            Tab::Logs if s.vehicle.firmware == Firmware::Betaflight => self.betaflight_blackbox(ui, s),
                            Tab::Logs => self.logs_tab(ui, s),
                            Tab::Firmware => self.firmware_tab(ui, sh, s),
                            Tab::Ports => self.betaflight_ports(ui, s),
                            Tab::Configuration => self.betaflight_configuration(ui, s),
                            Tab::Vtx => self.betaflight_vtx(ui, s),
                        }
                    });
                });
            });
        });
    }

    /// Rangefinder, airspeed and optical flow: the live value, then the parameters (Mission Planner, Optional
    /// hardware; QGroundControl, Sensors and Parameters).
    fn hardware_tab(&mut self, ui: &mut egui::Ui, s: &VehicleCtx) {
        let v = &s.vehicle;
        let fresh = |at: Instant| at.elapsed().as_secs_f32() < 3.0;
        let has = |rows: ParamRows| rows.iter().any(|r| s.params.params.contains_key(r.0));
        let mut any = false;
        let sections: [(&str, ParamRows, Option<String>); 3] = [
            (
                "Rangefinder",
                RANGEFINDER,
                Some(match v.rangefinder {
                    Some((d, at)) if fresh(at) => format!("Distance now: {d:.2} m"),
                    _ => "No distance from a downward rangefinder.".into(),
                }),
            ),
            (
                "Airspeed",
                AIRSPEED,
                Some(format!(
                    "Airspeed now: {:.1} m/s (an estimate when no sensor is set)",
                    v.airspeed
                )),
            ),
            (
                "Optical flow",
                FLOW,
                Some(match v.flow_quality {
                    Some((q, at)) if fresh(at) => format!("Quality now: {q} of 255"),
                    _ => "No optical flow data.".into(),
                }),
            ),
        ];
        for (title, rows, live) in sections {
            if !has(rows) {
                continue;
            }
            any = true;
            theme::section(ui, title);
            if let Some(live) = live {
                ui.label(theme::caption(live));
            }
            self.param_table(ui, s, title, rows);
            ui.add_space(theme::SPACE_4);
        }
        if !any {
            ui.label(theme::caption(
                "The vehicle has no rangefinder, airspeed or optical flow parameters.",
            ));
        } else {
            ui.label(theme::caption(
                "A new sensor type needs a reboot of the vehicle. Then refresh the parameters for the settings of the sensor.",
            ));
        }
    }

    pub(super) fn param_table(&mut self, ui: &mut egui::Ui, s: &VehicleCtx, id: &str, rows: ParamRows) {
        egui::Grid::new(id).num_columns(2).spacing(GRID).show(ui, |ui| {
            for (name, label, unit, options) in rows {
                self.param_row(ui, s, name, label, unit, *options);
            }
        });
    }

    fn rate_graph(&mut self, ui: &mut egui::Ui, v: &crate::vehicle::Vehicle) {
        ui.add_space(theme::SPACE_2);
        ui.horizontal(|ui| {
            for (i, name) in ["Roll", "Pitch", "Yaw"].into_iter().enumerate() {
                ui.selectable_value(&mut self.tuning_axis, i, format!("{name} rate"));
            }
            ui.add_space(theme::SPACE_4);
            ui.label(RichText::new("━ Target").color(theme::command()));
            ui.label(RichText::new("━ Measured").color(theme::text()));
        });
        let size = egui::vec2(ui.available_width().min(GRAPH_WIDTH), GRAPH_HEIGHT);
        let (rect, _) = ui.allocate_exact_size(size, egui::Sense::hover());
        let painter = ui.painter_at(rect);
        painter.rect_filled(rect, theme::RADIUS_CONTROL, ui.visuals().extreme_bg_color);
        painter.hline(
            rect.x_range(),
            rect.center().y,
            egui::Stroke::new(1.0, theme::hairline()),
        );

        let axis = self.tuning_axis.min(2);
        let series = [
            (&v.rates.target[axis], theme::command()),
            (&v.rates.measured[axis], theme::text()),
        ];
        let peak = series
            .iter()
            .flat_map(|(s, _)| s.iter().map(|(_, v)| v.abs()))
            .fold(MIN_GRAPH_SCALE, f32::max);
        let now = Instant::now();
        let window = RATE_WINDOW.as_secs_f32();
        for (s, color) in series {
            let points = s
                .iter()
                .map(|(t, value)| {
                    let age = now.duration_since(*t).as_secs_f32();
                    egui::pos2(
                        rect.right() - age / window * rect.width(),
                        rect.center().y - value / peak * rect.height() / 2.0,
                    )
                })
                .collect();
            painter.add(egui::Shape::line(points, egui::Stroke::new(2.0, color)));
        }
        let scale = |y: f32, text: String| {
            let at = egui::pos2(rect.left() + theme::SPACE_1, y);
            let font = egui::FontId::monospace(theme::TYPE_CAPTION);
            painter.text(at, Align2::LEFT_CENTER, text, font, theme::muted());
        };
        scale(rect.top() + theme::SPACE_2, format!("+{peak:.0} °/s"));
        scale(rect.bottom() - theme::SPACE_2, format!("−{peak:.0} °/s"));
        if v.rates.measured[axis].is_empty() {
            let hint = match v.firmware {
                Firmware::ArduPilot => "No data. Set GCS_PID_MASK to 7 below.",
                _ => "No data from the vehicle.",
            };
            painter.text(
                rect.center(),
                Align2::CENTER_CENTER,
                hint,
                egui::FontId::proportional(theme::TYPE_CAPTION),
                theme::muted(),
            );
        }
        ui.label(theme::caption(
            "The last 10 s. Move the sticks quickly: the measured line must follow the target without overshoot.",
        ));
        ui.add_space(theme::SPACE_2);
        ui.ctx().request_repaint_after(crate::FRAME);
    }

    pub(super) fn motor_count(s: &VehicleCtx) -> usize {
        let p = |n: &str| s.params.params.get(n).map(|p| p.value as i64);
        match (p("FRAME_CLASS"), p("SYS_AUTOSTART")) {
            (Some(7), _) => 3,
            (Some(2 | 5), _) => 6,
            (Some(3 | 4), _) => 8,
            (Some(10), _) => 2,
            (Some(12), _) => 12,
            (Some(14), _) => 10,
            (Some(_), _) => 4,
            (_, Some(a)) if (6000..7000).contains(&a) => 6,
            (_, Some(a)) if (8000..9000).contains(&a) || (12000..13000).contains(&a) => 8,
            _ => 4,
        }
    }

    fn summary_tab(&mut self, ui: &mut egui::Ui, s: &VehicleCtx) {
        let v = &s.vehicle;
        if v.firmware == Firmware::Betaflight {
            return betaflight_summary(ui, v);
        }
        let p = |name: &str| s.params.params.get(name).map(|p| p.value);
        let (got, total) = s.params.progress();
        let frame = match (p("FRAME_CLASS"), p("SYS_AUTOSTART")) {
            (Some(c), _) if v.is_copter() => option_name(AP_COPTER_FRAMES, c),
            (Some(c), _) => option_name(AP_ROVER_FRAMES, c),
            (_, Some(a)) => option_name(PX4_AIRFRAMES, a),
            _ => "—".into(),
        };
        let px4 = v.firmware == Firmware::Px4;
        let docs = self.param_docs(ui.ctx(), s).0;
        // The name of a parameter value from the documentation, else the number.
        let named = |name: &str| {
            let value = p(name)?;
            let label = docs
                .as_ref()
                .and_then(|d| d.get(name))
                .and_then(|m| m.values.iter().find(|(code, _)| *code == value))
                .map_or_else(|| format!("{value}"), |(_, l)| l.clone());
            Some(label)
        };
        let ident = |t: String| RichText::new(t).monospace();

        let size = egui::vec2(super::params::REBOOT_WIDTH, theme::COMMAND_HEIGHT);
        ui.allocate_ui(size, |ui| {
            self.action_button(ui, super::Action::Reboot, v.connected() && !v.armed)
        })
        .response
        .on_hover_text("Needed after calibration or frame changes. Click again to confirm.");
        ui.label(RichText::new("Flight controller").strong());
        ui.add_space(theme::SPACE_1);
        let (mut short, mut long) = (Vec::new(), Vec::new());
        {
            let mut firmware = v.firmware_name().to_string();
            if let Some(t) = v.version_text() {
                firmware += &format!(" {t}");
            }
            if let Some(info) = &v.autopilot {
                firmware += &format!(" ({})", info.release);
            }
            short.push(("Firmware".to_string(), firmware.into()));
            if let Some(info) = &v.autopilot {
                if !info.git.is_empty() {
                    short.push(("Firmware git".to_string(), ident(info.git.clone())));
                }
                if !info.os_git.is_empty() {
                    let os = if px4 { "NuttX git" } else { "ChibiOS git" };
                    short.push((os.to_string(), ident(info.os_git.clone())));
                }
            }
            if let Some((board, _)) = &v.board {
                short.push(("Board".to_string(), board.clone().into()));
            }
            if let Some(info) = &v.autopilot {
                if info.board_id != 0 {
                    short.push(("Board ID".to_string(), theme::data(info.board_id.to_string())));
                }
                let (vendor, product) = info.usb;
                if vendor != 0 {
                    short.push(("USB ID".to_string(), ident(format!("{vendor:04X}:{product:04X}"))));
                }
            }
            let uid = v.autopilot.as_ref().map(|i| i.uid.clone()).filter(|u| !u.is_empty());
            if let Some(uid) = uid.or_else(|| v.board.as_ref().map(|(_, u)| u.clone())) {
                long.push(("Processor UID".to_string(), ident(uid)));
            }
            if !px4 {
                match &s.memory {
                    sensors::MemoryRead::Idle => self.cmd(VehicleCmd::ReadMemory),
                    sensors::MemoryRead::Reading(_) => short.push(("RAM".to_string(), theme::caption("Reading…"))),
                    sensors::MemoryRead::Done(Ok(m)) => {
                        if let Some(family) = m.family() {
                            short.push(("Processor family".to_string(), family.into()));
                        }
                        let kib = |b: u32| b / 1024;
                        let text = format!("{} KiB, {} KiB free", kib(m.total()), kib(m.free()));
                        short.push(("RAM".to_string(), theme::data(text)));
                    }
                    sensors::MemoryRead::Done(Err(_)) => {}
                }
            }
            if let Some(load) = v.cpu_load {
                short.push(("Processor load".to_string(), theme::data(format!("{load:.0} %"))));
            }
            if let Some((boot, at)) = v.uptime {
                let secs = (boot + at.elapsed()).as_secs();
                let text = format!("{} h {:02} min", secs / 3600, secs % 3600 / 60);
                short.push(("Time since boot".to_string(), theme::data(text)));
            }
            short.push(("Vehicle".to_string(), v.type_name().into()));
            short.push(("Frame".to_string(), frame.into()));
            short.push((
                "System ID".to_string(),
                theme::data(v.target.map_or("—".into(), |t| t.system.to_string())),
            ));
            short.push(("Parameters".to_string(), theme::data(format!("{got} of {total}"))));
            let rc = if v.rc.is_empty() {
                "No RC input".into()
            } else {
                v.rc.len().to_string()
            };
            short.push(("RC channels".to_string(), rc.into()));
        }
        summary_grid(ui, "summary", short, long);
        theme::section(ui, "Sensors");
        egui::Grid::new("devices").num_columns(3).spacing(GRID).show(ui, |ui| {
            let mut any = false;
            for (kind, role, param) in sensors::id_params(px4) {
                let id = p(&param).map(|v| v as i64 as u32).unwrap_or(0);
                let Some(device) = sensors::decode(id, kind, px4) else {
                    continue;
                };
                ui.label(theme::caption(role)).on_hover_text(&param);
                ui.label(device.chip.unwrap_or("Unknown chip"))
                    .on_hover_text(format!("Device ID {id}"));
                let place = if kind == sensors::Kind::Compass {
                    sensors::on_board(id, px4)
                        .map(|b| if b { "Internal" } else { "External" })
                        .or_else(|| compass_mount(&param, p))
                } else {
                    None
                };
                let bus = place.map_or(device.bus.clone(), |place| format!("{place}, {}", device.bus));
                ui.label(theme::caption(bus));
                ui.end_row();
                any = true;
            }
            if !any {
                ui.label(theme::caption("The vehicle reports no sensor device IDs."));
            }
        });
        theme::section(ui, "Sensor health");
        match v.sensors {
            None => {
                ui.label(theme::caption("The vehicle did not send SYS_STATUS."));
            }
            Some((present, enabled, healthy)) => {
                // Three sensors in a row keep the long list short.
                egui::Grid::new("health").num_columns(6).spacing(GRID).show(ui, |ui| {
                    for (i, (name, state)) in sensors::health(present, enabled, healthy).into_iter().enumerate() {
                        ui.label(name);
                        let (text, color) = match state {
                            sensors::Health::Ok => ("OK", theme::engaged()),
                            sensors::Health::Unhealthy => ("UNHEALTHY", theme::warning()),
                            sensors::Health::Disabled => ("DISABLED", theme::muted()),
                            sensors::Health::Idle => ("IDLE", theme::muted()),
                        };
                        theme::chip(ui, text, color);
                        if i % 3 == 2 {
                            ui.end_row();
                        }
                    }
                });
            }
        }
        if !px4 {
            theme::section(ui, "Peripherals");
            let (mut short, mut long) = (Vec::new(), Vec::new());
            for (name, label) in PERIPHERALS {
                // 0 is "None" for these parameters, except "Normal" (PWM) for the motor protocol.
                if p(name).is_some_and(|v| v != 0.0 || *name == "MOT_PWM_TYPE")
                    && let Some(text) = named(name)
                {
                    short.push((label.to_string(), text.into()));
                }
            }
            for n in 0..=9 {
                let name = format!("SERIAL{n}_PROTOCOL");
                // -1 is "None".
                if p(&name).is_some_and(|v| v >= 0.0)
                    && let Some(text) = named(&name)
                {
                    short.push((format!("Serial {n}"), text.into()));
                }
            }
            if let Some(out) = &v.outputs {
                long.push(("Outputs".to_string(), ident(out.clone())));
            }
            if short.is_empty() && long.is_empty() {
                ui.label(theme::caption("No peripherals set."));
            }
            summary_grid(ui, "peripherals", short, long);
        }
    }

    fn sensors_tab(&mut self, ui: &mut egui::Ui, s: &VehicleCtx) {
        if s.vehicle.firmware == Firmware::Betaflight {
            return self.betaflight_sensors(ui, s);
        }
        let running = s.calibration.as_ref().is_some_and(|c| c.running());
        let idle = !running && !s.vehicle.armed;
        let px4 = s.vehicle.firmware == Firmware::Px4;
        let docs = self.param_docs(ui.ctx(), s).0;
        let docs = docs.as_deref();
        ui.label(RichText::new("Calibration").strong());
        ui.add_space(theme::SPACE_1);
        if s.vehicle.armed {
            ui.label(RichText::new("⚠ Disarm the vehicle to calibrate.").color(theme::caution()));
        }
        egui::Grid::new("sensors").num_columns(3).spacing(GRID).show(ui, |ui| {
            for sensor in Sensor::ALL {
                ui.label(sensor.name());
                ui.label(theme::caption(sensor.hint()));
                if ui.add_enabled(idle, egui::Button::new("Calibrate")).clicked() {
                    self.cmd(VehicleCmd::Calibrate(sensor));
                }
                ui.end_row();
            }
        });
        if let Some(c) = &s.calibration {
            self.calibration_status(ui, c);
        }

        theme::section(ui, "Compasses");
        let p = |name: &str| s.params.params.get(name).map(|p| p.value);
        let all = mag_slots(px4);
        let rows = if px4 {
            all.iter()
                .enumerate()
                .filter_map(|(i, m)| p(&m.id).filter(|id| *id != 0.0).map(|id| (i + 1, id, Some(i))))
                .collect()
        } else {
            ap_compass_rows(|n| self.shown_value(s, n))
        };
        let mut move_up = None;
        if rows.is_empty() {
            ui.label(theme::caption("The vehicle reports no compass."));
        } else {
            egui::Grid::new("compasses")
                .num_columns(5)
                .spacing(GRID)
                .show(ui, |ui| {
                    for head in ["Priority", "Device", "Use", "Internal or external", "Orientation"] {
                        ui.label(theme::caption(head));
                    }
                    ui.end_row();
                    for &(k, id, slot) in &rows {
                        let m = slot.map(|j| &all[j]);
                        let (prio_param, use_param) = match m {
                            Some(m) if px4 => (m.id.clone(), m.enable.clone()),
                            _ => (format!("COMPASS_PRIO{k}_ID"), format!("COMPASS_USE{}", ap_suffix(k))),
                        };
                        ui.horizontal(|ui| {
                            ui.label(k.to_string()).on_hover_text(&prio_param);
                            if !px4 && k > 1 && ui.small_button("⬆").on_hover_text("Move up").clicked() {
                                move_up = Some(k);
                            }
                        });
                        let id = id as i64 as u32;
                        ui.vertical(|ui| match sensors::decode(id, sensors::Kind::Compass, px4) {
                            Some(d) => {
                                ui.add(egui::Label::new(d.chip.unwrap_or("Unknown chip")).extend())
                                    .on_hover_text(format!("Device ID {id}"));
                                ui.add(egui::Label::new(theme::caption(d.bus)).extend());
                                let Some(m) = m else {
                                    ui.label(theme::caption("Not connected").color(theme::caution()));
                                    return;
                                };
                                if let Some(on_board) = sensors::on_board(id, px4) {
                                    self.compass_place(ui, s, on_board, m.mount.as_deref());
                                }
                                if let Some([Some(x), Some(y), Some(z)]) =
                                    m.offsets.as_ref().map(|o| o.each_ref().map(|n| p(n)))
                                {
                                    let max = p("COMPASS_OFFS_MAX").unwrap_or(f64::INFINITY);
                                    let text = theme::caption(format!("Offsets {x:.0}, {y:.0}, {z:.0}"));
                                    let text = if [x, y, z].iter().any(|v| v.abs() > max) {
                                        text.color(theme::warning())
                                    } else {
                                        text
                                    };
                                    ui.add(egui::Label::new(text).extend())
                                        .on_hover_text("From the last calibration, in milligauss");
                                }
                            }
                            None => {
                                ui.label("—");
                            }
                        });
                        if px4 {
                            // PX4 has a priority instead of a use flag; 0 is disabled.
                            self.doc_value(ui, s, docs, &use_param);
                        } else {
                            let mut on = self.shown_value(s, &use_param).is_some_and(|v| v != 0.0);
                            if ui.checkbox(&mut on, "").on_hover_text(&use_param).changed()
                                && let Some(current) = p(&use_param)
                            {
                                self.stage(&use_param, if on { 1.0 } else { 0.0 }, current);
                            }
                        }
                        let Some(m) = m else {
                            ui.end_row();
                            continue;
                        };
                        match &m.mount {
                            Some(mount) => self.doc_value(ui, s, docs, mount),
                            None => {
                                ui.label("");
                            }
                        }
                        // ArduPilot turns an internal compass with the board; its own orientation has no effect.
                        let internal = m.mount.as_deref().is_some_and(|n| self.shown_value(s, n) == Some(0.0));
                        ui.add_enabled_ui(!internal, |ui| self.doc_value(ui, s, docs, &m.orient))
                            .response
                            .on_disabled_hover_text("An internal compass turns with the board orientation");
                        ui.end_row();
                    }
                });
            if rows.iter().any(|&(k, _, slot)| slot != Some(k - 1)) {
                ui.label(
                    theme::caption("The new compass order takes effect after you write it and reboot the vehicle.")
                        .color(theme::caution()),
                );
            }
            if !px4 {
                let spare = (4..=8)
                    .filter_map(|n| p(&format!("COMPASS_DEV_ID{n}")).filter(|id| *id != 0.0))
                    .filter_map(|id| sensors::decode(id as i64 as u32, sensors::Kind::Compass, false))
                    .map(|d| format!("{} ({})", d.chip.unwrap_or("Unknown chip"), d.bus))
                    .collect::<Vec<_>>();
                if !spare.is_empty() {
                    ui.label(theme::caption(format!(
                        "Found but not used, because the vehicle uses three compasses at most: {}.",
                        spare.join(", ")
                    )));
                }
            }
        }

        // The use flags belong to the priority, not to the compass, so they move with it.
        if let Some(k) = move_up {
            for [a, b] in [
                [format!("COMPASS_PRIO{}_ID", k - 1), format!("COMPASS_PRIO{k}_ID")],
                [
                    format!("COMPASS_USE{}", ap_suffix(k - 1)),
                    format!("COMPASS_USE{}", ap_suffix(k)),
                ],
            ] {
                if let (Some(va), Some(vb), Some(ca), Some(cb)) =
                    (self.shown_value(s, &a), self.shown_value(s, &b), p(&a), p(&b))
                {
                    self.stage(&a, vb, ca);
                    self.stage(&b, va, cb);
                }
            }
        }

        theme::section(ui, "Compass settings");
        let rows: &[(&str, &str)] = if px4 { PX4_MAG_SETTINGS } else { AP_MAG_SETTINGS };
        egui::Grid::new("compass_settings")
            .num_columns(2)
            .spacing(GRID)
            .show(ui, |ui| {
                for (name, label) in rows {
                    if !s.params.params.contains_key(*name) {
                        continue;
                    }
                    ui.label(*label).on_hover_text(*name);
                    // A declination that the vehicle sets itself cannot be changed.
                    let automatic =
                        *name == "COMPASS_DEC" && self.shown_value(s, "COMPASS_AUTODEC").is_some_and(|v| v != 0.0);
                    ui.horizontal(|ui| {
                        ui.add_enabled_ui(!automatic, |ui| self.doc_value(ui, s, docs, name));
                        if let Some(units) = docs.and_then(|d| d.get(*name)).map(|m| m.units.as_str()) {
                            ui.label(theme::caption(units));
                        }
                        self.change_status(ui, s, name);
                    });
                    ui.end_row();
                }
            });
    }

    /// Betaflight: the sensors that the board found, their live values, and the calibrations that Betaflight has.
    fn betaflight_sensors(&mut self, ui: &mut egui::Ui, s: &VehicleCtx) {
        let v = &s.vehicle;
        let running = s.calibration.as_ref().is_some_and(|c| c.running());
        let found = |bit: u32| v.sensors.is_some_and(|(present, _, _)| present & bit != 0);
        let (gyro, acc, mag, baro, gps, range) = (
            found(1),
            found(1 << 1),
            found(1 << 2),
            found(1 << 3),
            found(1 << 5),
            found(1 << 8),
        );
        ui.label(RichText::new("Calibration").strong());
        ui.add_space(theme::SPACE_1);
        if v.armed {
            ui.label(RichText::new("⚠ Disarm the vehicle to calibrate.").color(theme::caution()));
        }
        egui::Grid::new("bf_calibration")
            .num_columns(3)
            .spacing(GRID)
            .show(ui, |ui| {
                let rows = [
                    (
                        Sensor::Accel,
                        "Accelerometer",
                        "Put the vehicle level and keep it still. It takes 2 s.",
                        acc,
                    ),
                    (
                        Sensor::Compass,
                        "Compass",
                        "Turn the vehicle around all axes for 30 s, away from metal.",
                        mag,
                    ),
                ];
                for (sensor, name, hint, _) in rows.into_iter().filter(|r| r.3) {
                    ui.label(name);
                    ui.label(theme::caption(hint));
                    if ui
                        .add_enabled(!running && !v.armed, egui::Button::new("Calibrate"))
                        .clicked()
                    {
                        self.cmd(VehicleCmd::Calibrate(sensor));
                    }
                    ui.end_row();
                }
            });
        ui.label(theme::caption(
            "Betaflight calibrates the gyro and the barometer at each start. Keep the vehicle still while it starts.",
        ));
        if let Some(c) = &s.calibration {
            self.calibration_status(ui, c);
        }

        theme::section(ui, "Sensors");
        let xyz = |a: [f32; 3], unit: &str| format!("{:6.2} {:6.2} {:6.2} {unit}", a[0], a[1], a[2]);
        let imu = v.imu;
        let rows: [(&str, bool, Option<String>); 6] = [
            ("Gyroscope", gyro, imu.map(|i| xyz(i.gyro, "deg/s"))),
            ("Accelerometer", acc, imu.map(|i| xyz(i.acc, "g"))),
            (
                "Compass",
                mag,
                imu.map(|i| format!("{} {} {}", i.mag[0], i.mag[1], i.mag[2])),
            ),
            (
                "Barometer",
                baro,
                Some(format!("{:.2} m, climb {:.1} m/s", v.alt_rel_m, v.climb_rate)),
            ),
            (
                "GPS",
                gps,
                Some(format!(
                    "{}, {} satellites",
                    if v.gps_fix as u8 >= 3 { "3D fix" } else { "No fix" },
                    v.satellites
                )),
            ),
            (
                "Rangefinder",
                range,
                Some(v.rangefinder.map_or("No reading".into(), |(m, _)| format!("{m:.2} m"))),
            ),
        ];
        egui::Grid::new("bf_sensors")
            .num_columns(3)
            .spacing(GRID)
            .show(ui, |ui| {
                for (name, present, value) in rows {
                    ui.label(name);
                    if present {
                        ui.label(theme::caption("Found").color(theme::engaged()));
                        ui.label(theme::data(value.unwrap_or_default()).monospace());
                    } else {
                        ui.label(theme::caption("Not found"));
                        ui.label("");
                    }
                    ui.end_row();
                }
            });
        ui.label(theme::caption(
            "The sensors that Betaflight found at its start and uses. Raw values in the units of the Betaflight \
             configurator.",
        ));
    }

    /// The state of a running or finished calibration.
    fn calibration_status(&mut self, ui: &mut egui::Ui, c: &crate::calibration::Calibration) {
        theme::section(ui, c.sensor.name());
        let (status, color) = match &c.state {
            CalState::Running => ("In progress".to_string(), theme::command()),
            CalState::Review => ("Waiting for Accept".to_string(), theme::caution()),
            CalState::Done => ("Done".to_string(), theme::engaged()),
            CalState::Failed(why) => (why.clone(), theme::warning()),
        };
        theme::chip(ui, &status, color);
        if c.compasses.is_empty() {
            ui.add(theme::bar(c.progress as f32 / 100.0).show_percentage());
        } else {
            egui::Grid::new("compass_cal")
                .num_columns(3)
                .spacing(GRID)
                .show(ui, |ui| {
                    for (id, m) in &c.compasses {
                        ui.label(format!("Priority {}", id + 1));
                        ui.add(
                            theme::bar(m.progress as f32 / 100.0)
                                .show_percentage()
                                .desired_width(GRAPH_WIDTH / 2.0),
                        );
                        match (m.ok, m.fitness) {
                            (Some(ok), Some(fit)) => {
                                let (text, color) = if ok {
                                    ("OK", theme::engaged())
                                } else {
                                    ("FAILED", theme::warning())
                                };
                                ui.horizontal(|ui| {
                                    theme::chip(ui, text, color);
                                    ui.label(theme::caption(format!("Fitness {fit:.1} mGauss")))
                                        .on_hover_text("The RMS error of the fit. COMPASS_CAL_FIT is the limit.");
                                });
                            }
                            _ => {
                                ui.label("");
                            }
                        }
                        ui.end_row();
                    }
                });
        }
        ui.label(&c.instruction);
        if let Some(sides) = c.sides {
            ui.horizontal_wrapped(|ui| {
                for (i, ((name, _), done)) in SIDES.iter().zip(sides).enumerate() {
                    let color = match (done, c.current_side == Some(i)) {
                        (_, true) => theme::command(),
                        (true, _) => theme::engaged(),
                        _ => theme::muted(),
                    };
                    theme::chip(ui, name, color);
                }
            });
        }
        ui.horizontal(|ui| {
            if c.awaiting_position.is_some() && ui.add(theme::primary("Next")).clicked() {
                self.cmd(VehicleCmd::CalibrationNext);
            }
            if c.state == CalState::Review
                && ui
                    .add(theme::primary("Accept"))
                    .on_hover_text("Save the new offsets on the vehicle")
                    .clicked()
            {
                self.cmd(VehicleCmd::AcceptCalibration);
            }
            if c.can_cancel() && ui.button("Cancel").clicked() {
                self.cmd(VehicleCmd::CancelCalibration);
            }
        });
    }

    /// A control for one parameter, filled from its documentation: a list, check boxes or a number.
    pub(super) fn doc_value(&mut self, ui: &mut egui::Ui, s: &VehicleCtx, docs: Option<&MetaMap>, name: &str) {
        let Some(param) = s.params.params.get(name) else {
            ui.label("—");
            return;
        };
        let shown = self.param_changes.get(name).copied().unwrap_or(param.value);
        let meta = docs.and_then(|d| d.get(name));
        if let Some(value) = self.value_control(ui, name, shown, param.ptype, meta) {
            self.stage(name, value, param.value);
        }
    }

    /// Where the bus puts a compass, and a warning when the internal or external setting says otherwise.
    fn compass_place(&self, ui: &mut egui::Ui, s: &VehicleCtx, on_board: bool, mount: Option<&str>) {
        let place = if on_board { "Internal bus" } else { "External bus" };
        let set_external = mount.and_then(|n| self.shown_value(s, n)).map(|v| v != 0.0);
        let label = match set_external {
            Some(external) if external == on_board => {
                let set = if external { "external" } else { "internal" };
                egui::Label::new(theme::caption(format!("⚠ {place}, but set to {set}")).color(theme::caution()))
            }
            _ => egui::Label::new(theme::caption(place)),
        };
        ui.add(label.extend()).on_hover_text(
            "From the bus of the device ID. ArduPilot treats I2C bus 0 as internal unless the board sets otherwise.",
        );
    }

    /// The staged value of a parameter, else the value of the vehicle.
    pub(super) fn shown_value(&self, s: &VehicleCtx, name: &str) -> Option<f64> {
        let current = s.params.params.get(name).map(|p| p.value);
        self.param_changes.get(name).copied().or(current)
    }

    /// "Not written" for a staged change, else the state of the last write.
    fn change_status(&self, ui: &mut egui::Ui, s: &VehicleCtx, name: &str) {
        if self.param_changes.contains_key(name) {
            ui.label(theme::caption("Not written").color(theme::caution()));
        } else {
            super::params::write_status(ui, s.params.write_state(name));
        }
    }

    fn radio_tab(&mut self, ui: &mut egui::Ui, s: &VehicleCtx) {
        let rc = &s.vehicle.rc;
        let betaflight = s.vehicle.firmware == Firmware::Betaflight;
        if betaflight {
            self.betaflight_map(ui, s);
        }
        if rc.is_empty() {
            ui.label(RichText::new("⚠ No RC input. Switch on the transmitter.").color(theme::caution()));
            return;
        }
        if let Some(cal) = &mut self.rc_cal {
            cal.min.resize(rc.len(), u16::MAX);
            cal.max.resize(rc.len(), 0);
            for (i, &v) in rc.iter().enumerate().filter(|(_, v)| **v > 0) {
                cal.min[i] = cal.min[i].min(v);
                cal.max[i] = cal.max[i].max(v);
            }
        }
        egui::Grid::new("rc")
            .num_columns(3)
            .spacing([theme::SPACE_3, theme::SPACE_2])
            .show(ui, |ui| {
                let shown: Vec<f32> = if self.instruments.smooth {
                    if self.shown_rc.follow(rc, Instant::now()) {
                        ui.ctx().request_repaint();
                    }
                    self.shown_rc.values.clone()
                } else {
                    self.shown_rc = ShownRc::default();
                    rc.iter().map(|&v| f32::from(v)).collect()
                };
                for (i, &v) in rc.iter().enumerate() {
                    ui.label(if betaflight {
                        betaflight_channel(i)
                    } else {
                        format!("Channel {}", i + 1)
                    });
                    let frac = (shown.get(i).copied().unwrap_or(f32::from(v)) - 800.0) / 1400.0;
                    let bar = theme::bar(frac.clamp(0.0, 1.0))
                        .desired_width(320.0)
                        .desired_height(10.0)
                        .fill(theme::muted());
                    ui.add(bar);
                    let range = match &self.rc_cal {
                        Some(c) if c.max[i] >= c.min[i] => format!("  {}–{}", c.min[i], c.max[i]),
                        _ => String::new(),
                    };
                    ui.label(theme::data(format!("{v}{range}")));
                    ui.end_row();
                }
            });
        ui.add_space(theme::SPACE_2);
        if betaflight {
            ui.label(theme::caption(
                "Betaflight uses the receiver range as it is. The receiver settings are in Parameters: \
                 serialrx_provider, rssi_channel and rc_smoothing.",
            ));
            return;
        }
        match &self.rc_cal {
            None => {
                if ui
                    .add_enabled(!s.vehicle.armed, egui::Button::new("Calibrate radio"))
                    .clicked()
                {
                    self.rc_cal = Some(RcCal {
                        min: vec![u16::MAX; rc.len()],
                        max: vec![0; rc.len()],
                    });
                }
            }
            Some(cal) => {
                ui.label(RichText::new(
                    "Move every stick and switch to both ends. Then centre the sticks, \
                         put the throttle down and press Save.",
                ));
                let params = rc_params(cal, rc);
                ui.horizontal(|ui| {
                    let save = egui::Button::new(format!("Save {} channels", params.len() / 3));
                    if ui.add_enabled(!params.is_empty(), save).clicked() {
                        for (name, value) in params {
                            if s.params.params.contains_key(&name) {
                                self.cmd(VehicleCmd::SetParam(name, value));
                            }
                        }
                        self.rc_cal = None;
                        self.notify("Radio calibration saved");
                    }
                    if ui.button("Cancel").clicked() {
                        self.rc_cal = None;
                    }
                });
            }
        }
    }

    /// The name of a selection-list value, as the documentation of the vehicle gives it.
    pub(super) fn shown_name(&self, s: &VehicleCtx, name: &str) -> Option<String> {
        let value = self.shown_value(s, name)?;
        let meta = self.setup_docs.as_ref()?.get(name)?;
        meta.values.iter().find(|(v, _)| *v == value).map(|(_, n)| n.clone())
    }

    /// Asks one time for the settings of a Betaflight board that can read them without a restart (4.5.4 and
    /// later). Not at the connection: the CLI blocks the arming until the board restarts.
    pub(super) fn betaflight_read_once(&mut self, s: &VehicleCtx) -> bool {
        let quiet = s.vehicle.version >= Some((4, 5, 4)) && s.vehicle.connected();
        if quiet && s.params.params.is_empty() && self.betaflight_read_asked != Some(s.generation) {
            self.betaflight_read_asked = Some(s.generation);
            self.cmd(VehicleCmd::RequestParams);
        }
        quiet
    }

    /// "Read settings" while the settings of a Betaflight board are not read. True when they are there.
    pub(super) fn betaflight_settings_read(&mut self, ui: &mut egui::Ui, s: &VehicleCtx) -> bool {
        if !s.params.params.is_empty() {
            return true;
        }
        ui.label(theme::caption(if self.betaflight_read_once(s) {
            "Reading the settings of the board. Until the board restarts, it does not arm."
        } else {
            "Read the settings of the board first."
        }));
        let button = ui.add_enabled(s.vehicle.connected(), egui::Button::new("Read settings"));
        let button = if s.vehicle.version < Some((4, 5, 4)) {
            button.on_hover_text("Betaflight before 4.5.4 restarts after the read.")
        } else {
            button
        };
        if button.clicked() {
            self.cmd(VehicleCmd::RequestParams);
        }
        false
    }

    /// The serial ports of a Betaflight board: the functions and the baud rates of each (CLI `serial`).
    fn betaflight_ports(&mut self, ui: &mut egui::Ui, s: &VehicleCtx) {
        if !self.betaflight_settings_read(ui, s) {
            return;
        }
        ui.label(theme::caption(
            "A save restarts the board. Give the receiver one port with RX_SERIAL, and the protocol in Parameters, \
             serialrx_provider.",
        ));
        let ports: Vec<String> = s
            .params
            .params
            .keys()
            .filter_map(|n| {
                n.strip_prefix("serial_")?
                    .strip_suffix("_functions")
                    .map(str::to_string)
            })
            .collect();
        egui::Grid::new("bf_ports").num_columns(6).spacing(GRID).show(ui, |ui| {
            ui.label("");
            ui.label(theme::caption("Functions"));
            for (_, title) in BF_PORT_BAUDS {
                ui.label(theme::caption(title));
            }
            ui.end_row();
            for port in &ports {
                ui.label(port.replace('_', " "));
                let name = format!("serial_{port}_functions");
                let bits = self
                    .setup_docs
                    .as_ref()
                    .and_then(|d| d.get(&name))
                    .map(|m| m.bits.clone())
                    .unwrap_or_default();
                let current = s.params.params.get(&name).map_or(0.0, |p| p.value);
                let shown = self.shown_value(s, &name).unwrap_or(current) as u32;
                let on: Vec<&str> = bits
                    .iter()
                    .filter(|(b, _)| shown & (1 << b) != 0)
                    .map(|(_, n)| n.as_str())
                    .collect();
                let text = if on.is_empty() {
                    "None".to_string()
                } else {
                    on.join(", ")
                };
                // MSP on USB is the link of Oxide.
                ui.add_enabled_ui(port != "USB_VCP", |ui| {
                    ui.menu_button(text, |ui| {
                        for (bit, label) in &bits {
                            let mut set = shown & (1 << bit) != 0;
                            if ui.checkbox(&mut set, label).changed() {
                                let mask = if set { shown | 1 << bit } else { shown & !(1 << bit) };
                                self.stage(&name, f64::from(mask), current);
                            }
                        }
                    });
                });
                for (field, _) in BF_PORT_BAUDS {
                    let name = format!("serial_{port}_{field}");
                    let (Some(current), Some(values)) = (
                        s.params.params.get(&name).map(|p| p.value),
                        self.setup_docs
                            .as_ref()
                            .and_then(|d| d.get(&name))
                            .map(|m| m.values.clone()),
                    ) else {
                        ui.label("");
                        continue;
                    };
                    let shown = self.shown_value(s, &name).unwrap_or(current);
                    let text = values
                        .iter()
                        .find(|(v, _)| *v == shown)
                        .map_or(shown.to_string(), |(_, t)| t.clone());
                    egui::ComboBox::from_id_salt(("bf_baud", &name))
                        .selected_text(text)
                        .width(100.0)
                        .show_ui(ui, |ui| {
                            for (v, t) in &values {
                                if ui.selectable_label(*v == shown, t).clicked() {
                                    self.stage(&name, *v, current);
                                }
                            }
                        });
                }
                ui.end_row();
            }
        });
    }

    /// The motor test of a Betaflight board: a motor turns only while its button is held.
    fn betaflight_motors(&mut self, ui: &mut egui::Ui, s: &VehicleCtx) {
        let v = &s.vehicle;
        self.betaflight_mixer(ui, s);
        theme::section(ui, "Motor test");
        ui.label(
            RichText::new(
                "⚠ Remove all propellers. A motor turns while you hold its button, and stops 0.3 s after you \
                 release it. If Oxide stops during a test, the motor keeps its speed until you disconnect the \
                 battery.",
            )
            .color(theme::warning()),
        );
        ui.checkbox(&mut self.motor_test.0, "The propellers are off");
        let motors: Vec<usize> = (0..v.betaflight_motors.len())
            .filter(|&i| v.betaflight_motors[i] != 0)
            .collect();
        if motors.is_empty() {
            ui.label(theme::caption(
                "The board sends no motor outputs: no motors in its mixer, or no data yet.",
            ));
            return;
        }
        let ok = self.motor_test.0 && !v.armed && v.connected();
        egui::Grid::new("bf_motor_test")
            .num_columns(2)
            .spacing(GRID)
            .show(ui, |ui| {
                ui.label("Throttle");
                ui.add_sized(
                    [theme::MOTOR_SLIDER, theme::CONTROL_HEIGHT],
                    egui::Slider::new(&mut self.motor_test.1, 0.0..=20.0)
                        .suffix(" %")
                        .fixed_decimals(0),
                );
                ui.end_row();
            });
        let value = 1000 + (self.motor_test.1 * 10.0) as u16;
        let mut held: Option<Vec<u16>> = None;
        egui::Grid::new("bf_motors")
            .num_columns(2)
            .spacing(GRID)
            .show(ui, |ui| {
                for &i in &motors {
                    let button =
                        egui::Button::new(format!("Hold: motor {}", i + 1)).sense(egui::Sense::click_and_drag());
                    if ui.add_enabled(ok, button).is_pointer_button_down_on() {
                        held = Some((0..8).map(|m| if m == i { value } else { 1000 }).collect());
                    }
                    ui.label(theme::data(format!("{}", v.betaflight_motors[i])));
                    ui.end_row();
                }
                let button = egui::Button::new("Hold: all motors").sense(egui::Sense::click_and_drag());
                if ui.add_enabled(ok, button).is_pointer_button_down_on() {
                    held = Some((0..8).map(|m| if motors.contains(&m) { value } else { 1000 }).collect());
                }
                ui.end_row();
            });
        ui.label(theme::caption(
            "Motor order of a Betaflight quad X: 1 rear right, 2 front right, 3 rear left, 4 front left. \
             The direction is in the ESC tab.",
        ));
        if let (Some(values), Some(system)) = (held, self.active) {
            let due = self
                .motor_test
                .2
                .is_none_or(|t| t.elapsed() >= Duration::from_millis(100));
            if due {
                self.manager.send(Command::BetaflightMotors(system, values));
                self.motor_test.2 = Some(Instant::now());
            }
            ui.ctx().request_repaint_after(Duration::from_millis(50));
        }
    }

    /// The frame, the mixer type and the motor order (CLI `mixer`, `mixer_type`, `motor_output_reordering`).
    fn betaflight_mixer(&mut self, ui: &mut egui::Ui, s: &VehicleCtx) {
        if !s.params.params.contains_key("mixer") {
            return;
        }
        theme::section(ui, "Mixer");
        let count = s.vehicle.betaflight_motors.iter().filter(|m| **m != 0).count();
        egui::Grid::new("bf_mixer").num_columns(2).spacing(GRID).show(ui, |ui| {
            self.param_row(ui, s, "mixer", "Frame", "", None);
            self.param_row(ui, s, "mixer_type", "Mixer type", "", None);
            // The motor order: motor N of the mixer goes to output K of the board.
            for i in 0..count {
                let name = format!("motor_output_reordering[{i}]");
                let Some(current) = s.params.params.get(&name).map(|p| p.value) else {
                    continue;
                };
                let output = self.shown_value(s, &name).unwrap_or(current) as usize;
                ui.label(format!("Motor {} on", i + 1)).on_hover_text(&name);
                egui::ComboBox::from_id_salt(("bf_order", i))
                    .selected_text(format!("Output {}", output + 1))
                    .width(120.0)
                    .show_ui(ui, |ui| {
                        for k in 0..8 {
                            if ui.selectable_label(k == output, format!("Output {}", k + 1)).clicked() {
                                self.stage(&name, k as f64, current);
                            }
                        }
                    });
                ui.end_row();
            }
        });
        ui.label(theme::caption(
            "To find the order: hold each motor below, see which motor turns, and give its output to the motor \
             number of the frame diagram.",
        ));
    }

    /// The battery of a Betaflight board: the live values and the meter settings.
    fn betaflight_power(&mut self, ui: &mut egui::Ui, s: &VehicleCtx) {
        if !self.betaflight_settings_read(ui, s) {
            return;
        }
        let v = &s.vehicle;
        let now = match (v.battery_v, v.battery_a) {
            (Some(volts), Some(amps)) => format!("{volts:.2} V, {amps:.2} A"),
            (Some(volts), None) => format!("{volts:.2} V"),
            _ => "No battery data".into(),
        };
        ui.label(theme::data(format!("Now: {now}")));
        ui.label(theme::caption(
            "To calibrate, measure the battery with a meter and change the scale until the values agree. \
             A save restarts the board.",
        ));
        self.param_table(ui, s, "bf_power", BF_POWER);
    }

    /// The features, the motor output and the board of a Betaflight board.
    fn betaflight_configuration(&mut self, ui: &mut egui::Ui, s: &VehicleCtx) {
        if !self.betaflight_settings_read(ui, s) {
            return;
        }
        ui.label(theme::caption(
            "A save restarts the board. Remove the propellers before you change the motors.",
        ));
        self.betaflight_texts(ui, s);
        theme::section(ui, "Features");
        let features: Vec<(String, f64)> = s
            .params
            .params
            .iter()
            .filter(|(n, _)| n.starts_with("feature_"))
            .map(|(n, p)| (n.clone(), p.value))
            .collect();
        egui::Grid::new("bf_features")
            .num_columns(3)
            .spacing(GRID)
            .show(ui, |ui| {
                for (i, (name, current)) in features.iter().enumerate() {
                    let mut on = self.shown_value(s, name).unwrap_or(*current) != 0.0;
                    let label = name.trim_start_matches("feature_").replace('_', " ");
                    let label = if self.param_changes.contains_key(name) {
                        RichText::new(label).color(theme::caution())
                    } else {
                        RichText::new(label)
                    };
                    if ui.checkbox(&mut on, label).changed() {
                        self.stage(name, if on { 1.0 } else { 0.0 }, *current);
                    }
                    if i % 3 == 2 {
                        ui.end_row();
                    }
                }
            });
        theme::section(ui, "Motors");
        self.param_table(ui, s, "bf_motors", BF_MOTORS);
        theme::section(ui, "Board");
        self.param_table(ui, s, "bf_board", BF_BOARD);
    }

    /// The text settings (craft name, profile names): each with its own write, because a text is not a parameter.
    fn betaflight_texts(&mut self, ui: &mut egui::Ui, s: &VehicleCtx) {
        let mut texts: Vec<(String, String, String)> = self
            .setup_docs
            .iter()
            .flat_map(|d| d.iter())
            .filter_map(|(n, m)| Some((n.clone(), m.text.clone()?, m.description.clone())))
            .collect();
        texts.sort_by_key(|(n, ..)| (!matches!(n.as_str(), "craft_name" | "pilot_name"), n.clone()));
        let Some(system) = self.active.filter(|_| !texts.is_empty()) else {
            return;
        };
        theme::section(ui, "Text settings");
        egui::Grid::new("bf_texts").num_columns(3).spacing(GRID).show(ui, |ui| {
            for (name, value, limits) in texts {
                let id = egui::Id::unique(("bf_text", system, &name));
                let mut edit = ui
                    .ctx()
                    .data_mut(|d| d.get_temp_mut_or_insert_with(id, || value.clone()).clone());
                ui.label(name.replace('_', " "))
                    .on_hover_text(format!("{name}. {limits}"));
                let field = egui::TextEdit::singleline(&mut edit);
                if ui
                    .add_sized([theme::TEXT_FIELD, ui.spacing().interact_size.y], field)
                    .changed()
                {
                    ui.ctx().data_mut(|d| d.insert_temp(id, edit.clone()));
                }
                let changed = edit.trim() != value;
                if ui
                    .add_enabled(changed && s.vehicle.connected(), egui::Button::new("Write"))
                    .clicked()
                {
                    // `-` is the empty text.
                    let text = if edit.trim().is_empty() { "-" } else { edit.trim() };
                    self.manager
                        .send(Command::BetaflightCli(system, vec![format!("set {name} = {text}")]));
                    ui.ctx().data_mut(|d| d.remove::<String>(id));
                }
                ui.end_row();
            }
        });
    }

    /// PIDs, rates and filters of a Betaflight board: its CLI settings, with a preview of the rate curves.
    fn betaflight_tuning(&mut self, ui: &mut egui::Ui, s: &VehicleCtx) {
        if !self.betaflight_settings_read(ui, s) {
            return;
        }
        let group = |name: &str| {
            self.setup_docs
                .as_ref()
                .and_then(|d| d.get(name))
                .map(|m| m.group.clone())
        };
        ui.label(theme::caption(format!(
            "{} and {}. A save restarts the board. Test each change in a short flight.",
            group("p_roll").unwrap_or_default(),
            group("roll_rc_rate").unwrap_or_default().to_lowercase(),
        )));
        let axes = ["roll", "pitch", "yaw"];
        // The profile in use. The Parameters view has the profiles that are not in use (`name@N`).
        egui::Grid::new("bf_profiles")
            .num_columns(2)
            .spacing(GRID)
            .show(ui, |ui| {
                self.param_row(ui, s, "pid_profile", "PID profile in use", "", None);
                self.param_row(ui, s, "rate_profile", "Rate profile in use", "", None);
            });

        theme::section(ui, "PIDs");
        let simplified = self.shown_name(s, "simplified_pids_mode").is_some_and(|m| m != "OFF");
        if simplified {
            ui.label(theme::caption(
                "The simplified tuning sets the PIDs. Change its sliders, or set Simplified PIDs to OFF.",
            ));
        }
        ui.add_enabled_ui(!simplified, |ui| {
            self.axis_table(ui, s, "bf_pids", &axes, &BF_PID_COLUMNS)
        });
        theme::section(ui, "Simplified tuning");
        self.param_table(ui, s, "bf_simplified", BF_SIMPLIFIED);

        theme::section(ui, "Rates");
        egui::Grid::new("bf_rates_type")
            .num_columns(2)
            .spacing(GRID)
            .show(ui, |ui| {
                self.param_row(ui, s, "rates_type", "Rate type", "", None);
            });
        self.axis_table(ui, s, "bf_rates", &axes, &BF_RATE_COLUMNS);
        self.betaflight_rate_curves(ui, s, &axes);

        theme::section(ui, "Filters");
        self.param_table(ui, s, "bf_filters", BF_FILTERS);
        theme::section(ui, "Other");
        self.param_table(ui, s, "bf_tuning_other", BF_TUNING_OTHER);
    }

    /// A table with one row for each axis and one setting in each cell.
    fn axis_table(&mut self, ui: &mut egui::Ui, s: &VehicleCtx, id: &str, axes: &[&str], columns: &[(&str, &str)]) {
        let columns: Vec<_> = columns
            .iter()
            .filter(|(_, p)| axes.iter().any(|a| s.params.params.contains_key(&p.replace("{}", a))))
            .collect();
        egui::Grid::new(id)
            .num_columns(columns.len() + 1)
            .spacing(GRID)
            .show(ui, |ui| {
                ui.label("");
                for (title, _) in &columns {
                    ui.label(theme::caption(*title));
                }
                ui.end_row();
                for axis in axes {
                    let mut chars = axis.chars();
                    let label: String = chars
                        .next()
                        .into_iter()
                        .flat_map(char::to_uppercase)
                        .chain(chars)
                        .collect();
                    ui.label(label);
                    for (_, pattern) in &columns {
                        let name = pattern.replace("{}", axis);
                        ui.scope(|ui| {
                            ui.set_max_width(90.0);
                            self.param_value(ui, s, &name, "", None);
                        })
                        .response
                        .on_hover_text(&name);
                    }
                    ui.end_row();
                }
            });
    }

    /// The rate of each axis over the stick position, with the values that are shown (staged or of the board).
    fn betaflight_rate_curves(&self, ui: &mut egui::Ui, s: &VehicleCtx, axes: &[&str]) {
        let kind = self.shown_name(s, "rates_type").unwrap_or_default();
        let quick_expo = self.shown_name(s, "quickrates_rc_expo").is_some_and(|v| v == "ON");
        let colors = [theme::command(), theme::engaged(), theme::text()];
        let curves: Vec<Vec<(f32, f32)>> = axes
            .iter()
            .filter_map(|axis| {
                let get = |p: &str| self.shown_value(s, &p.replace("{}", axis)).map(|v| v as f32);
                let (rc, rate, expo) = (get("{}_rc_rate")?, get("{}_srate")?, get("{}_expo")?);
                let limit = get("{}_rate_limit").unwrap_or(1998.0);
                (0..=50)
                    .map(|i| {
                        let x = i as f32 / 50.0;
                        crate::betaflight::setpoint(&kind, rc, rate, expo, quick_expo, x).map(|r| (x, r.min(limit)))
                    })
                    .collect()
            })
            .collect();
        if curves.len() != axes.len() {
            ui.label(theme::caption(format!("No preview for the rate type {kind}.")));
            return;
        }
        let peak = curves.iter().flatten().map(|(_, r)| *r).fold(MIN_GRAPH_SCALE, f32::max);
        ui.add_space(theme::SPACE_2);
        ui.horizontal(|ui| {
            for ((axis, color), curve) in axes.iter().zip(colors).zip(&curves) {
                let max = curve.last().map_or(0.0, |(_, r)| *r);
                ui.label(RichText::new(format!("━ {axis} {max:.0} °/s")).color(color));
            }
        });
        let size = egui::vec2(ui.available_width().min(GRAPH_WIDTH), GRAPH_HEIGHT);
        let (rect, _) = ui.allocate_exact_size(size, egui::Sense::hover());
        let painter = ui.painter_at(rect);
        painter.rect_filled(rect, theme::RADIUS_CONTROL, ui.visuals().extreme_bg_color);
        for (curve, color) in curves.iter().zip(colors) {
            let points = curve
                .iter()
                .map(|(x, r)| egui::pos2(rect.left() + x * rect.width(), rect.bottom() - r / peak * rect.height()))
                .collect();
            painter.add(egui::Shape::line(points, egui::Stroke::new(2.0, color)));
        }
        let font = egui::FontId::monospace(theme::TYPE_CAPTION);
        let at = egui::pos2(rect.left() + theme::SPACE_1, rect.top() + theme::SPACE_2);
        painter.text(
            at,
            Align2::LEFT_CENTER,
            format!("{peak:.0} °/s"),
            font.clone(),
            theme::muted(),
        );
        let at = egui::pos2(rect.right() - theme::SPACE_1, rect.bottom() - theme::SPACE_2);
        painter.text(at, Align2::RIGHT_CENTER, "full stick", font, theme::muted());
    }

    /// The channel map of a Betaflight board, with the usual orders to select.
    fn betaflight_map(&mut self, ui: &mut egui::Ui, s: &VehicleCtx) {
        let Some(modes) = &s.betaflight_modes else { return };
        let current = map_text(&modes.rx_map);
        egui::Grid::new("rx_map").num_columns(2).spacing(GRID).show(ui, |ui| {
            ui.label("Channel map")
                .on_hover_text("The function of each receiver channel, as the CLI command map");
            ui.add_enabled_ui(!s.vehicle.armed, |ui| {
                egui::ComboBox::from_id_salt("rx_map")
                    .selected_text(theme::data(&current))
                    .width(160.0)
                    .show_ui(ui, |ui| {
                        for order in ["AETR1234", "TAER1234"] {
                            if ui.selectable_label(current == order, order).clicked()
                                && current != order
                                && let (Some(map), Some(system)) = (map_from_text(order), self.active)
                            {
                                self.manager
                                    .send(Command::BetaflightModes(system, Vec::new(), Vec::new(), Some(map)));
                            }
                        }
                    });
            });
            ui.end_row();
        });
        ui.add_space(theme::SPACE_2);
    }

    /// The modes of a Betaflight board: each mode with its ranges on the AUX channels, the live channel value and
    /// whether the mode is on.
    fn betaflight_modes_tab(&mut self, ui: &mut egui::Ui, s: &VehicleCtx) {
        use crate::msp::{Adjustment, ModeRange};
        let v = &s.vehicle;
        let Some(modes) = &s.betaflight_modes else {
            ui.label(theme::caption("The board did not send its modes."));
            return;
        };
        let (Some(system), key) = (self.active, (self.active.unwrap_or(0), s.generation)) else {
            return;
        };
        if self.mode_edits.as_ref().is_some_and(|(k, ..)| *k != key) {
            self.mode_edits = None;
        }
        let (mut ranges, mut adjustments) = self.mode_edits.as_ref().map_or_else(
            || (modes.ranges.clone(), modes.adjustments.clone()),
            |(_, r, a)| (r.clone(), a.clone()),
        );
        fn changes<T: Copy + PartialEq>(now: &[T], board: &[T]) -> Vec<(u8, T)> {
            now.iter()
                .zip(board)
                .enumerate()
                .filter(|(_, (a, b))| a != b)
                .map(|(i, (a, _))| (i as u8, *a))
                .collect()
        }
        let changed = changes(&ranges, &modes.ranges);
        let changed_adjustments = changes(&adjustments, &modes.adjustments);
        if !changed.is_empty() || !changed_adjustments.is_empty() {
            ui.horizontal(|ui| {
                let n = changed.len() + changed_adjustments.len();
                let label = format!("Save {n} {}", if n == 1 { "change" } else { "changes" });
                if ui
                    .add_enabled(!v.armed && v.connected(), theme::primary(&label))
                    .on_disabled_hover_text("Disarm the vehicle")
                    .clicked()
                {
                    self.manager.send(Command::BetaflightModes(
                        system,
                        changed.clone(),
                        changed_adjustments.clone(),
                        None,
                    ));
                    self.mode_edits = None;
                }
                if ui.button("Discard").clicked() {
                    self.mode_edits = None;
                }
            });
            ui.add_space(theme::SPACE_2);
        }
        if !ranges.iter().any(ModeRange::used) {
            ui.label(theme::caption(
                "No mode has a range. The board arms only with a range for ARM.",
            ));
        }
        let aux_count = v.rc.len().saturating_sub(4).max(4);
        let box_name = |id: u8| {
            modes
                .boxes
                .iter()
                .find(|(b, _)| *b == id)
                .map_or(format!("Mode {id}"), |(_, n)| n.clone())
        };
        let mut edited = false;
        egui::Grid::new("bf_modes")
            .num_columns(6)
            .spacing([theme::SPACE_3, theme::SPACE_2])
            .show(ui, |ui| {
                for (bit, (id, name)) in modes.boxes.iter().enumerate() {
                    let slots: Vec<usize> = (0..ranges.len())
                        .filter(|&i| ranges[i].id == *id && ranges[i].used())
                        .collect();
                    if slots.is_empty() {
                        continue;
                    }
                    let on = bit < 128 && v.betaflight_modes_on & (1 << bit) != 0;
                    // All ranges of one mode have the logic of the first.
                    let mut logic = ranges[slots[0]].logic;
                    for (row, &i) in slots.iter().enumerate() {
                        let label = if row == 0 { name.as_str() } else { "" };
                        ui.label(if on {
                            RichText::new(label).strong().color(theme::engaged())
                        } else {
                            RichText::new(label)
                        });
                        if row == 0 && slots.len() > 1 {
                            egui::ComboBox::from_id_salt(("bf_logic", i))
                                .selected_text(if logic == 1 { "AND" } else { "OR" })
                                .width(60.0)
                                .show_ui(ui, |ui| {
                                    edited |= ui.selectable_value(&mut logic, 0, "OR").changed();
                                    edited |= ui.selectable_value(&mut logic, 1, "AND").changed();
                                })
                                .response
                                .on_hover_text("OR: one range is enough. AND: all ranges must be active.");
                        } else {
                            ui.label("");
                        }
                        let r = &mut ranges[i];
                        let source = if r.linked != 0 {
                            format!("Linked: {}", box_name(r.linked))
                        } else {
                            betaflight_channel(usize::from(r.aux) + 4)
                        };
                        egui::ComboBox::from_id_salt(("bf_aux", i))
                            .selected_text(source)
                            .width(110.0)
                            .show_ui(ui, |ui| {
                                for aux in 0..aux_count as u8 {
                                    let text = betaflight_channel(usize::from(aux) + 4);
                                    if ui.selectable_label(r.linked == 0 && r.aux == aux, text).clicked() {
                                        (r.aux, r.linked) = (aux, 0);
                                        if r.start >= r.end {
                                            (r.start, r.end) = (ModeRange::step(1700), ModeRange::step(2100));
                                        }
                                        edited = true;
                                    }
                                }
                                // A mode can follow another mode; ARM (ID 0) is not a link target.
                                for (other, other_name) in modes.boxes.iter().filter(|(b, _)| *b != 0 && b != id) {
                                    let text = format!("Linked: {other_name}");
                                    if ui.selectable_label(r.linked == *other, text).clicked() {
                                        r.linked = *other;
                                        edited = true;
                                    }
                                }
                            });
                        if r.linked == 0 {
                            let mut us = [ModeRange::us(r.start), ModeRange::us(r.end)];
                            let mut moved = false;
                            ui.horizontal(|ui| {
                                for u in &mut us {
                                    moved |= ui
                                        .add(egui::DragValue::new(u).range(900..=2100).speed(5.0).suffix(" µs"))
                                        .changed();
                                }
                            });
                            if moved {
                                (r.start, r.end) = (
                                    ModeRange::step(us[0]),
                                    ModeRange::step(us[1]).max(ModeRange::step(us[0]) + 1),
                                );
                                edited = true;
                            }
                            let value = v.rc.get(usize::from(r.aux) + 4).copied();
                            range_bar(ui, *r, value, on);
                        } else {
                            ui.label(theme::caption("Follows the link"));
                            ui.label("");
                        }
                        if ui.button("Remove").clicked() {
                            *r = ModeRange::default();
                            edited = true;
                        }
                        ui.end_row();
                    }
                    for &i in &slots {
                        ranges[i].logic = logic;
                    }
                }
            });
        ui.add_space(theme::SPACE_2);
        // A new range takes the first slot that is not used.
        if let Some(free) = ranges.iter().position(|r| !r.used()) {
            egui::ComboBox::from_id_salt("bf_add_mode")
                .selected_text("Add a range…")
                .width(200.0)
                .show_ui(ui, |ui| {
                    for (id, name) in &modes.boxes {
                        if ui.selectable_label(false, name).clicked() {
                            ranges[free] = ModeRange {
                                id: *id,
                                start: ModeRange::step(1700),
                                end: ModeRange::step(2100),
                                ..Default::default()
                            };
                            edited = true;
                        }
                    }
                });
        } else {
            ui.label(theme::caption(format!("All {} range slots are used.", ranges.len())));
        }

        theme::section(ui, "Adjustments");
        ui.label(theme::caption(
            "While a channel is in the range, a second channel changes a setting in flight, for example the rate \
             profile from a switch.",
        ));
        let functions = if v.version.is_some_and(|(major, ..)| major >= 25) {
            BF_ADJUSTMENTS
        } else {
            &BF_ADJUSTMENTS[..BF_ADJUSTMENTS.len() - 1]
        };
        let function_name = |f: u8| {
            functions
                .get(usize::from(f))
                .map_or(format!("Function {f}"), |n| n.to_string())
        };
        egui::Grid::new("bf_adjustments")
            .num_columns(5)
            .spacing([theme::SPACE_3, theme::SPACE_2])
            .show(ui, |ui| {
                for (i, a) in adjustments.iter_mut().enumerate().filter(|(_, a)| a.used()) {
                    egui::ComboBox::from_id_salt(("bf_adj_aux", i))
                        .selected_text(betaflight_channel(usize::from(a.aux) + 4))
                        .width(90.0)
                        .show_ui(ui, |ui| {
                            for aux in 0..aux_count as u8 {
                                let text = betaflight_channel(usize::from(aux) + 4);
                                edited |= ui.selectable_value(&mut a.aux, aux, text).changed();
                            }
                        });
                    let mut us = [ModeRange::us(a.start), ModeRange::us(a.end)];
                    let mut moved = false;
                    ui.horizontal(|ui| {
                        for u in &mut us {
                            moved |= ui
                                .add(egui::DragValue::new(u).range(900..=2100).speed(5.0).suffix(" µs"))
                                .changed();
                        }
                    });
                    if moved {
                        (a.start, a.end) = (
                            ModeRange::step(us[0]),
                            ModeRange::step(us[1]).max(ModeRange::step(us[0]) + 1),
                        );
                        edited = true;
                    }
                    egui::ComboBox::from_id_salt(("bf_adj_fn", i))
                        .selected_text(function_name(a.function))
                        .width(170.0)
                        .show_ui(ui, |ui| {
                            for (f, name) in functions.iter().enumerate() {
                                edited |= ui.selectable_value(&mut a.function, f as u8, *name).changed();
                            }
                        });
                    egui::ComboBox::from_id_salt(("bf_adj_switch", i))
                        .selected_text(format!("from {}", betaflight_channel(usize::from(a.switch_aux) + 4)))
                        .width(110.0)
                        .show_ui(ui, |ui| {
                            for aux in 0..aux_count as u8 {
                                let text = betaflight_channel(usize::from(aux) + 4);
                                edited |= ui.selectable_value(&mut a.switch_aux, aux, text).changed();
                            }
                        });
                    if ui.button("Remove").clicked() {
                        *a = Adjustment::default();
                        edited = true;
                    }
                    ui.end_row();
                }
            });
        if let Some(free) = adjustments.iter().position(|a| !a.used()) {
            if ui.button("Add an adjustment").clicked() {
                adjustments[free] = Adjustment {
                    start: ModeRange::step(1700),
                    end: ModeRange::step(2100),
                    ..Default::default()
                };
                edited = true;
            }
        } else if !adjustments.is_empty() {
            ui.label(theme::caption(format!(
                "All {} adjustment slots are used.",
                adjustments.len()
            )));
        }
        if edited {
            self.mode_edits = Some((key, ranges, adjustments));
        }
    }

    fn modes_tab(&mut self, ui: &mut egui::Ui, s: &VehicleCtx) {
        let v = &s.vehicle;
        if v.firmware == Firmware::Betaflight {
            return self.betaflight_modes_tab(ui, s);
        }
        let has = |n: &str| s.params.params.contains_key(n);
        let (channel_param, slot_prefix, options): (&str, &str, Vec<(f64, &str)>) = match v.firmware {
            Firmware::Px4 => ("RC_MAP_FLTMODE", "COM_FLTMODE", PX4_FLIGHT_MODES.to_vec()),
            _ if has("MODE_CH") => ("MODE_CH", "MODE", ardupilot_modes(s)),
            _ => ("FLTMODE_CH", "FLTMODE", ardupilot_modes(s)),
        };
        if !has(&format!("{slot_prefix}1")) {
            ui.label(theme::caption("This vehicle has no flight-mode switch parameters."));
            return;
        }
        let channel = s.params.params.get(channel_param).map(|p| p.value as usize);
        let active = channel
            .filter(|&c| c > 0)
            .and_then(|c| v.rc.get(c - 1))
            .map(|&pwm| match v.firmware {
                Firmware::Px4 => {
                    let n = channel.unwrap_or(0);
                    let p = |name: &str, default: f32| {
                        s.params
                            .params
                            .get(&format!("RC{n}_{name}"))
                            .map_or(default, |p| p.value as f32)
                    };
                    let range = [p("MIN", 1000.0), p("TRIM", 1500.0), p("MAX", 2000.0), p("DZ", 10.0)];
                    px4_mode_slot(pwm, range, p("REV", 1.0) < 0.0)
                }
                _ => mode_slot(pwm),
            });
        let channels: Vec<(f64, String)> = (0..=16)
            .map(|c| {
                (
                    c as f64,
                    if c == 0 {
                        "Not assigned".into()
                    } else {
                        format!("Channel {c}")
                    },
                )
            })
            .collect();
        egui::Grid::new("modes").num_columns(2).spacing(GRID).show(ui, |ui| {
            ui.label("Mode switch").on_hover_text(channel_param);
            let current = channel.map_or("—".into(), |c| channels.get(c).map_or(c.to_string(), |o| o.1.clone()));
            egui::ComboBox::from_id_salt("mode_ch")
                .selected_text(current)
                .width(200.0)
                .show_ui(ui, |ui| {
                    for (value, name) in &channels {
                        if ui.selectable_label(channel == Some(*value as usize), name).clicked() {
                            self.cmd(VehicleCmd::SetParam(channel_param.into(), *value));
                        }
                    }
                });
            ui.end_row();
            for slot in 0..6 {
                let name = format!("{slot_prefix}{}", slot + 1);
                let Some(value) = s.params.params.get(&name).map(|p| p.value) else {
                    continue;
                };
                let selected = active == Some(slot);
                let label = RichText::new(format!("Position {}", slot + 1));
                ui.label(if selected {
                    label.color(theme::engaged()).strong()
                } else {
                    label
                });
                ui.horizontal(|ui| {
                    if selected {
                        let frame = egui::Stroke::new(1.5, theme::engaged());
                        let w = &mut ui.visuals_mut().widgets;
                        (w.inactive.bg_stroke, w.hovered.bg_stroke, w.open.bg_stroke) = (frame, frame, frame);
                    }
                    let shown = options
                        .iter()
                        .find(|(v, _)| *v == value)
                        .map_or_else(|| format!("{value}"), |(_, n)| n.to_string());
                    egui::ComboBox::from_id_salt(("mode_slot", slot))
                        .selected_text(shown)
                        .width(200.0)
                        .show_ui(ui, |ui| {
                            for (v, n) in &options {
                                if ui.selectable_label(*v == value, *n).clicked() {
                                    self.cmd(VehicleCmd::SetParam(name.clone(), *v));
                                }
                            }
                        });
                    if selected {
                        theme::chip(ui, "Selected by the switch", theme::engaged());
                    }
                });
                ui.end_row();
            }
        });
    }

    fn frame_tab(&mut self, ui: &mut egui::Ui, s: &VehicleCtx) {
        let v = &s.vehicle;
        if v.firmware == Firmware::Px4 {
            egui::Grid::new("frame").num_columns(2).spacing(GRID).show(ui, |ui| {
                self.param_row(ui, s, "SYS_AUTOSTART", "Airframe", "", Some(PX4_AIRFRAMES));
                self.param_row(ui, s, "SYS_AUTOSTART", "Airframe id", "", None);
            });
            ui.label(theme::caption(
                "A new airframe resets the parameters to its defaults when the vehicle restarts.",
            ));
            ui.horizontal(|ui| {
                if ui.button("Reset to airframe defaults on restart").clicked() {
                    self.cmd(VehicleCmd::SetParam("SYS_AUTOCONFIG".into(), 1.0));
                }
                let saved = !s.params.is_pending("SYS_AUTOSTART") && !s.params.is_pending("SYS_AUTOCONFIG");
                if ui
                    .add_enabled(saved && !v.armed, egui::Button::new("Reboot vehicle"))
                    .clicked()
                {
                    self.cmd(VehicleCmd::Reboot { bootloader: false });
                }
            });
            return;
        }
        let rover = matches!(
            v.mav_type,
            MavType::MAV_TYPE_GROUND_ROVER | MavType::MAV_TYPE_SURFACE_BOAT
        );
        egui::Grid::new("frame").num_columns(2).spacing(GRID).show(ui, |ui| {
            let classes = if rover { AP_ROVER_FRAMES } else { AP_COPTER_FRAMES };
            self.param_row(ui, s, "FRAME_CLASS", "Frame class", "", Some(classes));
            if !rover {
                self.param_row(ui, s, "FRAME_TYPE", "Frame type", "", Some(AP_FRAME_TYPES));
            }
            self.param_row(
                ui,
                s,
                "Q_FRAME_CLASS",
                "QuadPlane frame class",
                "",
                Some(AP_COPTER_FRAMES),
            );
            self.param_row(ui, s, "Q_FRAME_TYPE", "QuadPlane frame type", "", Some(AP_FRAME_TYPES));
        });
        ui.label(theme::caption("Frame changes take effect after a reboot."));
    }

    fn firmware_tab(&mut self, ui: &mut egui::Ui, sh: &Shared, s: &VehicleCtx) {
        let stage = self.flash.as_ref().map(|f| f.stage.lock().unwrap().clone());
        let busy = stage.as_ref().is_some_and(|st| !st.finished());
        if stage.as_ref().is_some_and(|st| st.finished()) && sh.serial_paused {
            self.manager.send(Command::PauseSerial(false));
        }
        // A Betaflight board has the ROM DFU bootloader, not the PX4 bootloader of PX4 and ArduPilot.
        let bf_vehicle = s.vehicle.firmware == Firmware::Betaflight && s.vehicle.connected();
        if bf_vehicle && matches!(self.firmware_stack, Some(Stack::Px4 | Stack::ArduPilot(_))) {
            self.firmware_stack = Some(Stack::Betaflight);
        }
        ui.label("Flash PX4, ArduPilot or Betaflight firmware over USB.");
        ui.add_space(theme::SPACE_2);
        ui.add_enabled_ui(!busy, |ui| {
            egui::Grid::new("firmware_source")
                .num_columns(2)
                .spacing(GRID)
                .show(ui, |ui| {
                    ui.label("Firmware");
                    ui.horizontal(|ui| {
                        let ardupilot = Stack::ArduPilot(Vehicle::Copter);
                        let is_ardupilot = matches!(self.firmware_stack, Some(Stack::ArduPilot(_)));
                        let no_px4_bootloader =
                            "A Betaflight board has no PX4 bootloader. For ArduPilot, flash its .hex file with the \
                             bootloader (with_bl.hex) as a local file.";
                        ui.add_enabled_ui(!bf_vehicle, |ui| {
                            ui.selectable_value(&mut self.firmware_stack, Some(Stack::Px4), "PX4")
                                .on_disabled_hover_text(no_px4_bootloader);
                            if ui
                                .selectable_label(is_ardupilot, "ArduPilot")
                                .on_disabled_hover_text(no_px4_bootloader)
                                .clicked()
                                && !is_ardupilot
                            {
                                self.firmware_stack = Some(ardupilot);
                            }
                        });
                        ui.selectable_value(&mut self.firmware_stack, Some(Stack::Betaflight), "Betaflight");
                        ui.selectable_value(&mut self.firmware_stack, None, "Local file");
                    });
                    ui.end_row();
                    if let Some(Stack::ArduPilot(vehicle)) = &mut self.firmware_stack {
                        ui.label("Vehicle");
                        egui::ComboBox::from_id_salt("firmware_vehicle")
                            .selected_text(vehicle.name())
                            .show_ui(ui, |ui| {
                                for v in Vehicle::ALL {
                                    ui.selectable_value(vehicle, v, v.name());
                                }
                            });
                        ui.end_row();
                    }
                    if self.firmware_stack.is_some() {
                        ui.label("Release");
                        ui.horizontal(|ui| {
                            ui.selectable_value(&mut self.firmware_channel, Channel::Stable, "Stable");
                            ui.selectable_value(&mut self.firmware_channel, Channel::Beta, "Beta");
                        });
                        ui.end_row();
                    } else {
                        ui.label("File");
                        ui.horizontal(|ui| {
                            if ui.button("Choose file…").clicked()
                                && let Some(path) = rfd::FileDialog::new()
                                    .add_filter("Firmware", &["px4", "apj", "hex"])
                                    .set_title("Choose firmware")
                                    .pick_file()
                            {
                                let hex = path.extension().is_some_and(|e| e.eq_ignore_ascii_case("hex"));
                                let name = path.display().to_string();
                                let loaded = if hex {
                                    read_hex(&path).map(|data| self.firmware_hex = Some((name, data)))
                                } else {
                                    Image::load(&path).map(|img| self.firmware_file = Some((name, img)))
                                };
                                match loaded {
                                    Ok(()) if hex => self.firmware_file = None,
                                    Ok(()) => self.firmware_hex = None,
                                    Err(e) => self.notify(format!("Could not read firmware: {e}")),
                                }
                            }
                            if let Some((path, img)) = &self.firmware_file {
                                ui.label(RichText::new(path).monospace());
                                ui.label(theme::caption(format!(
                                    "Board {}, {} kB {}",
                                    img.board_id,
                                    img.data.len() / 1024,
                                    img.description
                                )));
                            }
                            if let Some((path, data)) = &self.firmware_hex {
                                ui.label(RichText::new(path).monospace());
                                ui.label(theme::caption(format!(
                                    "{} kB for the STM32 DFU bootloader",
                                    data.len() / 1024
                                )));
                            }
                        });
                        ui.end_row();
                    }
                });
        });
        match self.firmware_stack {
            Some(Stack::Betaflight) => ui.label(theme::caption(
                "Oxide reads the target and the build options of the connected board. The Betaflight build server \
                 builds the release with these options. Before the flash, Oxide saves the settings (CLI diff all). \
                 The flash keeps the settings, but a new version can reset them to the defaults.",
            )),
            Some(_) => ui.label(theme::caption(
                "The software finds the board, then downloads the firmware for it from the release server.",
            )),
            None => ui.label(theme::caption(
                "A .hex file goes to the STM32 DFU bootloader (Betaflight, or ArduPilot with_bl.hex). Oxide flashes \
                 it only if it has the name of the connected Betaflight board.",
            )),
        };
        ui.add_space(theme::SPACE_4);
        self.firmware_versions(ui, s);
        ui.add_space(theme::SPACE_2);
        let betaflight_source = self.firmware_stack == Some(Stack::Betaflight)
            || (self.firmware_stack.is_none() && self.firmware_hex.is_some());
        let ready = match self.firmware_stack {
            Some(Stack::Betaflight) => bf_vehicle,
            Some(_) => true,
            None => self.firmware_file.is_some() || self.firmware_hex.is_some(),
        } && !busy;
        ui.horizontal(|ui| {
            let flash = theme::primary("Flash");
            let build = self.firmware_stack == Some(Stack::Betaflight);
            let plug = ui
                .add_enabled(ready && !build, flash)
                .on_hover_text(if betaflight_source {
                    "Unplug the board first, press Flash, then hold its boot button while you plug it in"
                } else {
                    "Unplug the board first, press Flash, then plug it in"
                })
                .on_disabled_hover_text(if build {
                    "The build needs the target and the options of the connected board: use Reboot vehicle and flash"
                } else {
                    "Choose the firmware"
                });
            let usb = sh.on_usb(s.link);
            let reboot = ui
                .add_enabled(
                    ready && usb && s.vehicle.connected() && !s.vehicle.armed && betaflight_source == bf_vehicle,
                    egui::Button::new("Reboot vehicle and flash"),
                )
                .on_hover_text("Restarts the vehicle into its bootloader and flashes it")
                .on_disabled_hover_text(if !usb {
                    "Only for a flight controller on USB: on another link, the bootloader cannot be reached"
                } else if s.vehicle.connected() && betaflight_source != bf_vehicle {
                    "This firmware needs another bootloader than the connected vehicle has"
                } else {
                    "Connect the vehicle, disarmed"
                });
            if !(plug.clicked() || reboot.clicked()) {
                return;
            }
            if betaflight_source {
                let target = s
                    .vehicle
                    .board
                    .as_ref()
                    .map(|(name, _)| name.clone())
                    .filter(|_| bf_vehicle);
                let firmware = match (self.firmware_stack, target.clone()) {
                    (Some(Stack::Betaflight), Some(target)) => {
                        let fv = &self.firmware_versions;
                        let release = fv.bf_release.clone();
                        // Options chosen in the tab, for the release that is built.
                        let options = fv
                            .bf_chosen
                            .as_ref()
                            .filter(|(r, _)| release.as_ref() == Some(r))
                            .map(|(_, c)| c.iter().cloned().collect());
                        firmware::Betaflight::Build {
                            target,
                            channel: self.firmware_channel,
                            keys: s.vehicle.build_options.clone(),
                            release,
                            options,
                        }
                    }
                    (None, target) => match self.firmware_hex.take() {
                        Some((_, data)) => firmware::Betaflight::Hex { data, target },
                        None => return,
                    },
                    _ => return,
                };
                let reboot = match (reboot.clicked(), self.active) {
                    (true, Some(system)) => Some(betaflight_reboot(self.manager.sender(), system)),
                    _ => {
                        self.manager.send(Command::PauseSerial(true));
                        None
                    }
                };
                let source = firmware::Source::Betaflight { firmware, reboot };
                self.flash = Some(firmware::start(source, ui.ctx().clone()));
                return;
            }
            let source = match self.firmware_stack {
                Some(stack) => firmware::Source::Release(stack, self.firmware_channel),
                None => match self.firmware_file.take() {
                    Some((_, img)) => firmware::Source::File(img),
                    None => return,
                },
            };
            if reboot.clicked() {
                self.cmd(VehicleCmd::Reboot { bootloader: true });
            }
            self.manager.send(Command::PauseSerial(true));
            self.flash = Some(firmware::start(source, ui.ctx().clone()));
        });
        let Some(stage) = stage else {
            return;
        };
        ui.add_space(theme::SPACE_2);
        let (text, color, frac): (String, Color32, f32) = match &stage {
            Stage::Searching => (
                "Waiting for the bootloader. Plug in the board now.".into(),
                theme::command(),
                0.0,
            ),
            Stage::Downloading(what) => (format!("Downloading {what}…"), theme::command(), 0.0),
            Stage::Choose(_) => (
                "More than one firmware fits this board. Select one.".into(),
                theme::command(),
                0.0,
            ),
            Stage::Rebooting => (
                "Saving the settings and restarting the board into its DFU bootloader…".into(),
                theme::command(),
                0.0,
            ),
            Stage::Erasing => ("Erasing… do not unplug".into(), theme::caution(), 0.0),
            Stage::Programming(f) => ("Programming… do not unplug".into(), theme::caution(), *f),
            Stage::Verifying => ("Verifying".into(), theme::caution(), 1.0),
            Stage::Done(note) => (
                format!("Firmware flashed. The board is restarting. {note}")
                    .trim_end()
                    .to_string(),
                theme::engaged(),
                1.0,
            ),
            Stage::Failed(why) => (why.clone(), theme::warning(), 0.0),
        };
        if busy {
            ui.add(theme::bar(frac).show_percentage().animate(true));
        }
        ui.label(RichText::new(text).color(color));
        if let (Stage::Choose(candidates), Some(flash)) = (&stage, &self.flash) {
            for (i, c) in candidates.iter().enumerate() {
                if ui.button(format!("{} {}", c.name, c.version)).clicked() {
                    flash.choose(i);
                }
            }
            if ui.button("Cancel").clicked() {
                flash.cancel();
            }
        }
        if stage.finished() && ui.button("Dismiss").clicked() {
            self.flash = None;
        }
    }
}

impl App {
    /// The installed firmware and the versions on the release server for the selected firmware.
    fn firmware_versions(&mut self, ui: &mut egui::Ui, s: &VehicleCtx) {
        let v = &s.vehicle;
        let connected = v.connected();
        let installed = v.release_version().filter(|_| connected);
        let board = v.autopilot.as_ref().map(|a| a.board_id).filter(|_| connected);
        let mut rows: Vec<(&str, RichText, Option<RichText>)> = Vec::new();
        // The name from the ArduPilot banner, else from the board ID.
        let listed = || -> Option<String> {
            let id = board?;
            let ardupilot = self
                .firmware_versions
                .ardupilot
                .as_ref()
                .and_then(|p| match &*p.lock().unwrap() {
                    Some(Ok(versions)) => versions.board_name(id).map(str::to_string),
                    _ => None,
                });
            ardupilot.or_else(|| releases::px4_board_name(id).map(str::to_string))
        };
        let name = v
            .board
            .as_ref()
            .map(|(name, _)| name.clone())
            .filter(|_| connected)
            .or_else(listed);
        if connected {
            rows.push((
                if v.firmware == Firmware::Betaflight {
                    "Betaflight target"
                } else {
                    "Flight controller"
                },
                match name {
                    Some(name) => theme::data(name),
                    None => theme::caption("Not known"),
                },
                None,
            ));
        }
        rows.push((
            "Installed",
            match installed {
                Some([a, b, c]) => {
                    let release = v.autopilot.as_ref().map_or("", |i| i.release);
                    let board = board.map_or(String::new(), |b| format!(", board {b}"));
                    theme::data(format!("{} {a}.{b}.{c} {release}{board}", v.firmware_name()))
                }
                None if connected => theme::caption("The vehicle does not send its version (AUTOPILOT_VERSION)."),
                None => theme::caption("Connect the vehicle to see its firmware."),
            },
            None,
        ));
        // Compares with the installed firmware of the same kind. Pre-release suffixes do not count.
        let same_kind = match self.firmware_stack {
            Some(Stack::Px4) => v.firmware == Firmware::Px4,
            Some(Stack::ArduPilot(_)) => v.firmware == Firmware::ArduPilot,
            Some(Stack::Betaflight) => v.firmware == Firmware::Betaflight,
            None => false,
        };
        let compare = |available: &str| -> Option<RichText> {
            let installed = installed.filter(|_| same_kind)?;
            let mut key = releases::version_key(available);
            key.truncate(3);
            Some(match key[..].cmp(&installed[..]) {
                std::cmp::Ordering::Greater => theme::caption("Newer than installed").color(theme::command()),
                std::cmp::Ordering::Equal => theme::caption("Installed"),
                std::cmp::Ordering::Less => theme::caption("Older than installed"),
            })
        };
        let mut error = None;
        let mut note = None;
        match self.firmware_stack {
            Some(Stack::ArduPilot(vehicle)) => {
                let pending = self
                    .firmware_versions
                    .ardupilot
                    .get_or_insert_with(|| {
                        fetch(ui.ctx(), || {
                            releases::ArduPilotManifest::download().map(|m| m.versions())
                        })
                    })
                    .clone();
                match &*pending.lock().unwrap() {
                    None => rows.push((
                        "Available",
                        theme::caption("Downloading the ArduPilot firmware list…"),
                        None,
                    )),
                    Some(Err(e)) => error = Some(e.clone()),
                    Some(Ok(versions)) => {
                        for (name, channel) in [("Stable", Channel::Stable), ("Beta", Channel::Beta)] {
                            match versions.latest(board, vehicle, channel) {
                                Some(version) => rows.push((name, theme::data(version), compare(version))),
                                None => rows.push((name, theme::caption("None for this board"), None)),
                            }
                        }
                        note = Some(match board {
                            Some(b) => format!("ArduPilot {} for board {b}.", vehicle.name()),
                            None => format!(
                                "The newest ArduPilot {} of all boards. Connect the vehicle to see the versions for \
                                 its board.",
                                vehicle.name()
                            ),
                        });
                    }
                }
            }
            Some(Stack::Px4) => {
                let pending = self
                    .firmware_versions
                    .px4
                    .get_or_insert_with(|| fetch(ui.ctx(), releases::px4_versions))
                    .clone();
                match &*pending.lock().unwrap() {
                    None => rows.push(("Available", theme::caption("Downloading the PX4 release list…"), None)),
                    Some(Err(e)) => error = Some(e.clone()),
                    Some(Ok((stable, beta))) => {
                        rows.push(("Stable", theme::data(stable), compare(stable)));
                        match beta {
                            Some(beta) => rows.push(("Beta", theme::data(beta), compare(beta))),
                            None => rows.push(("Beta", theme::caption("No pre-release newer than Stable"), None)),
                        }
                        note = Some(
                            "The newest PX4 releases on GitHub. The release server has them for all boards.".into(),
                        );
                    }
                }
            }
            Some(Stack::Betaflight) => {
                let target = v
                    .board
                    .as_ref()
                    .map(|(name, _)| name.clone())
                    .filter(|_| connected && v.firmware == Firmware::Betaflight);
                match target {
                    None => {
                        note = Some(
                            "Connect the Betaflight board: the build server has the releases for each board.".into(),
                        )
                    }
                    Some(target) => {
                        if self
                            .firmware_versions
                            .betaflight
                            .as_ref()
                            .is_none_or(|(t, _)| *t != target)
                        {
                            let t = target.clone();
                            let pending = fetch(ui.ctx(), move || releases::betaflight_releases(&t));
                            self.firmware_versions.betaflight = Some((target.clone(), pending));
                        }
                        let pending = self.firmware_versions.betaflight.as_ref().map(|(_, p)| p.clone());
                        match pending.as_ref().map(|p| p.lock().unwrap().clone()) {
                            Some(None) | None => rows.push((
                                "Available",
                                theme::caption("Downloading the Betaflight release list…"),
                                None,
                            )),
                            Some(Some(Err(e))) => error = Some(e),
                            Some(Some(Ok(list))) => {
                                for (name, channel) in [("Stable", Channel::Stable), ("Beta", Channel::Beta)] {
                                    match releases::betaflight_pick(&list, channel) {
                                        Some(r) => rows.push((name, theme::data(&r.release), compare(&r.release))),
                                        None => rows.push((name, theme::caption("None for this board"), None)),
                                    }
                                }
                                note = Some(format!(
                                    "Betaflight for {target}. Beta is the newest release candidate. The build gets the \
                                     {} build options of the firmware on the board.",
                                    v.build_options.len()
                                ));
                            }
                        }
                    }
                }
            }
            None => {}
        }

        ui.label(RichText::new("Versions").strong());
        ui.add_space(theme::SPACE_1);
        egui::Grid::new("firmware_versions")
            .num_columns(2)
            .spacing(GRID)
            .show(ui, |ui| {
                for (name, value, status) in rows {
                    ui.label(name);
                    ui.horizontal(|ui| {
                        ui.label(value);
                        if let Some(status) = status {
                            ui.label(status);
                        }
                    });
                    ui.end_row();
                }
            });
        if let Some(note) = note {
            ui.label(theme::caption(note));
        }
        if let Some(e) = error {
            ui.horizontal(|ui| {
                ui.label(RichText::new(format!("⚠ {e}")).color(theme::warning()));
                if ui.button("Retry").clicked() {
                    match self.firmware_stack {
                        Some(Stack::Px4) => self.firmware_versions.px4 = None,
                        Some(Stack::Betaflight) => self.firmware_versions.betaflight = None,
                        _ => self.firmware_versions.ardupilot = None,
                    }
                }
            });
        }
        if self.firmware_stack == Some(Stack::Betaflight) {
            self.betaflight_build_choice(ui, s);
        }
    }

    /// The release and the build options of a Betaflight build. Without a choice, the build is the newest release of
    /// the channel with the options of the firmware on the board.
    fn betaflight_build_choice(&mut self, ui: &mut egui::Ui, s: &VehicleCtx) {
        let fv = &mut self.firmware_versions;
        let Some(Some(Ok(list))) = fv.betaflight.as_ref().map(|(_, p)| p.lock().unwrap().clone()) else {
            return;
        };
        let listed: Vec<String> = releases::betaflight_listed(&list)
            .iter()
            .map(|r| r.release.clone())
            .collect();
        ui.add_space(theme::SPACE_2);
        egui::Grid::new("bf_build").num_columns(2).spacing(GRID).show(ui, |ui| {
            ui.label("Version to build");
            let text = fv.bf_release.clone().unwrap_or_else(|| "Newest of the channel".into());
            egui::ComboBox::from_id_salt("bf_release")
                .selected_text(text)
                .width(200.0)
                .show_ui(ui, |ui| {
                    ui.selectable_value(&mut fv.bf_release, None, "Newest of the channel");
                    for r in &listed {
                        ui.selectable_value(&mut fv.bf_release, Some(r.clone()), r);
                    }
                });
            ui.end_row();
        });
        let Some(release) = fv.bf_release.clone() else {
            ui.label(theme::caption("Choose a version to change the build options."));
            return;
        };
        if fv.bf_options.as_ref().is_none_or(|(r, _)| *r != release) {
            let (r, keys) = (release.clone(), s.vehicle.build_options.clone());
            fv.bf_options = Some((
                release.clone(),
                fetch(ui.ctx(), move || releases::betaflight_options(&r, &keys)),
            ));
        }
        let Some((_, pending)) = &fv.bf_options else { return };
        let (all, preselected) = match pending.lock().unwrap().clone() {
            None => {
                ui.label(theme::caption("Downloading the build options…"));
                return;
            }
            Some(Err(e)) => {
                ui.label(RichText::new(format!("⚠ {e}")).color(theme::warning()));
                return;
            }
            Some(Ok(o)) => o,
        };
        if fv.bf_chosen.as_ref().is_none_or(|(r, _)| *r != release) {
            fv.bf_chosen = Some((release.clone(), preselected.into_iter().collect()));
        }
        let Some((_, chosen)) = &mut fv.bf_chosen else { return };
        egui::CollapsingHeader::new(format!("Build options ({} chosen)", chosen.len())).show(ui, |ui| {
            ui.label(theme::caption(
                "Preselected: the options of the firmware on the board. The server refuses a build without a radio \
                 protocol or with options that do not fit in the flash.",
            ));
            let mut groups: Vec<&str> = all.iter().map(|o| o.group.as_str()).collect();
            groups.dedup();
            for group in groups {
                ui.label(RichText::new(group).strong());
                ui.horizontal_wrapped(|ui| {
                    for o in all.iter().filter(|o| o.group == group) {
                        let mut on = chosen.contains(&o.value);
                        if ui.checkbox(&mut on, &o.value).changed() {
                            if on {
                                chosen.insert(o.value.clone());
                            } else {
                                chosen.remove(&o.value);
                            }
                        }
                    }
                });
            }
        });
    }
}

/// Reads a HEX file of at most 16 MB.
fn read_hex(path: &std::path::Path) -> Result<std::collections::BTreeMap<u32, u8>, String> {
    let size = std::fs::metadata(path).map_err(|e| e.to_string())?.len();
    if size > 16 << 20 {
        return Err("The file is larger than 16 MB.".into());
    }
    crate::ihex::parse(&std::fs::read_to_string(path).map_err(|e| e.to_string())?)
}

/// Saves the settings of the Betaflight vehicle and restarts it into DFU, then keeps the serial ports closed for the
/// flash.
fn betaflight_reboot(sender: crate::manager::CommandSender, system: u8) -> firmware::Reboot {
    Box::new(move || {
        let (tx, rx) = std::sync::mpsc::channel();
        sender.send(Command::BetaflightBootloader(system, tx));
        let result = rx
            .recv_timeout(std::time::Duration::from_secs(20))
            .map_err(|_| "The Betaflight board did not answer.".to_string())?;
        if result.is_ok() {
            sender.send(Command::PauseSerial(true));
        }
        result
    })
}

fn ardupilot_modes(s: &VehicleCtx) -> Vec<(f64, &'static str)> {
    s.vehicle.modes().iter().map(|(n, m)| (*m as f64, *n)).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reboot_and_flash_only_on_the_usb_port_of_a_flight_controller() {
        use crate::comms::{LinkKind, PortInfo};
        use crate::manager::LinkView;
        let port = |name: &str, flight_controller| PortInfo {
            name: name.into(),
            label: String::new(),
            autoconnect_baud: None,
            bootloader: false,
            flight_controller,
            usb: None,
        };
        let link = |id, kind| LinkView {
            id,
            kind,
            auto: false,
            info: Default::default(),
        };
        let serial = |port: &str| LinkKind::Serial {
            port: port.into(),
            baud: 115_200,
        };
        let sh = Shared {
            links: vec![
                link(1, serial("/dev/ttyACM0")),
                link(2, serial("/dev/ttyUSB0")),
                link(3, LinkKind::UdpListen { port: 14550 }),
            ],
            ports: vec![port("/dev/ttyACM0", true), port("/dev/ttyUSB0", false)],
            ..Default::default()
        };
        assert!(sh.on_usb(1));
        assert!(!sh.on_usb(2), "a telemetry radio");
        assert!(!sh.on_usb(3), "UDP");
        assert!(!sh.on_usb(4), "no link");
    }

    #[test]
    fn betaflight_channel_map() {
        // AETR: roll on channel 1, pitch 2, throttle 3, yaw 4.
        assert_eq!(map_text(&[0, 1, 3, 2, 4, 5, 6, 7]), "AETR1234");
        assert_eq!(map_from_text("TAER1234"), Some(vec![1, 2, 3, 0, 4, 5, 6, 7]));
        assert_eq!(map_text(&map_from_text("TAER1234").unwrap()), "TAER1234");
        assert_eq!(map_from_text("TAE"), None);
        assert_eq!(
            (betaflight_channel(3), betaflight_channel(4)),
            ("Throttle".into(), "AUX 1".into())
        );
    }

    #[test]
    fn rc_bars_glide_to_the_received_values() {
        let mut shown = ShownRc::default();
        let t = Instant::now();
        assert!(
            !shown.follow(&[1000, 1500], t),
            "the first frame starts at the received values"
        );
        assert_eq!(shown.values, [1000.0, 1500.0]);
        assert!(shown.follow(&[2000, 1500], t + std::time::Duration::from_millis(16)));
        assert!((1100.0..1200.0).contains(&shown.values[0]), "{:?}", shown.values);
        let mut at = t + std::time::Duration::from_millis(16);
        for _ in 0..60 {
            at += std::time::Duration::from_millis(16);
            shown.follow(&[2000, 1500], at);
        }
        assert!(!shown.follow(&[2000, 1500], at + std::time::Duration::from_millis(16)));
        assert!((shown.values[0] - 2000.0).abs() < 0.5);
        shown.follow(&[1000, 1500], at + std::time::Duration::from_secs(5));
        assert_eq!(shown.values[0], 1000.0, "after a pause it starts at the received value");
    }

    #[test]
    fn radio_calibration_skips_unmoved_channels() {
        let cal = RcCal {
            min: vec![1000, 1490, 1100],
            max: vec![2000, 1510, 1900],
        };
        let params = rc_params(&cal, &[1502, 1500, 1050]);
        assert_eq!(
            params,
            vec![
                ("RC1_MIN".into(), 1000.0),
                ("RC1_MAX".into(), 2000.0),
                ("RC1_TRIM".into(), 1502.0),
                ("RC3_MIN".into(), 1100.0),
                ("RC3_MAX".into(), 1900.0),
                ("RC3_TRIM".into(), 1100.0),
            ]
        );
    }

    #[test]
    fn compasses_are_internal_or_external() {
        let p = |name: &str| match name {
            "COMPASS_EXTERNAL" => Some(1.0),
            "COMPASS_EXTERN2" | "CAL_MAG1_ROT" => Some(0.0),
            "CAL_MAG0_ROT" => Some(-1.0),
            _ => None,
        };
        assert_eq!(compass_mount("COMPASS_DEV_ID", p), Some("External"));
        assert_eq!(compass_mount("COMPASS_DEV_ID2", p), Some("Internal"));
        assert_eq!(compass_mount("COMPASS_DEV_ID4", p), None);
        assert_eq!(compass_mount("CAL_MAG0_ID", p), Some("Internal"));
        assert_eq!(compass_mount("CAL_MAG1_ID", p), Some("External"));
    }

    #[test]
    fn compass_rows_follow_the_priorities() {
        // Priority 1 moved to the compass in slot 2; the slots are sorted again only at boot.
        let p = |name: &str| match name {
            "COMPASS_DEV_ID" | "COMPASS_PRIO2_ID" => Some(10.0),
            "COMPASS_DEV_ID2" | "COMPASS_PRIO1_ID" => Some(20.0),
            "COMPASS_PRIO3_ID" => Some(30.0),
            _ => None,
        };
        assert_eq!(
            ap_compass_rows(p),
            vec![(1, 20.0, Some(1)), (2, 10.0, Some(0)), (3, 30.0, None)]
        );
        // Firmware without priorities.
        let old = |name: &str| (name == "COMPASS_DEV_ID2").then_some(20.0);
        assert_eq!(ap_compass_rows(old), vec![(2, 20.0, Some(1))]);
    }

    #[test]
    fn mode_slots_follow_ardupilot_pwm_bands() {
        assert_eq!(mode_slot(1000), 0);
        assert_eq!(mode_slot(1300), 1);
        assert_eq!(mode_slot(1500), 3);
        assert_eq!(mode_slot(2000), 5);
    }

    #[test]
    fn px4_mode_slots_follow_the_channel_calibration() {
        let range = [1000.0, 1500.0, 2000.0, 10.0];
        // The slot edges of PX4 for this range and dead zone: about 1105, 1276, 1448, 1639 and 1811 µs.
        let slots: Vec<usize> = [1000, 1103, 1107, 1274, 1278, 1446, 1450, 1637, 1641, 1809, 1813, 2000]
            .iter()
            .map(|&pwm| px4_mode_slot(pwm, range, false))
            .collect();
        assert_eq!(slots, [0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5]);
        // A three-position switch at 1000, 1500 and 2000 µs gives slots 1, 4 and 6 in PX4 (0, 3 and 5 here).
        let three: Vec<usize> = [1000, 1500, 2000]
            .iter()
            .map(|&p| px4_mode_slot(p, range, false))
            .collect();
        assert_eq!(three, [0, 3, 5]);
        assert_eq!(px4_mode_slot(1000, range, true), 5, "reversed");
        assert_eq!(
            px4_mode_slot(1900, [1000.0, 1500.0, 1500.0, 0.0], false),
            5,
            "bad calibration"
        );
    }
}
