//! Flight review: the signals of a log for the charts, the summary, the filter review and MagFit.

use super::{FlightLog, Format, Series};

pub struct Line {
    pub name: String,
    pub s: Series,
    /// A setpoint: drawn dashed in the colour of the value it commands.
    pub dashed: bool,
}

#[derive(Clone, Copy, PartialEq)]
pub enum Axis {
    Time,
    Hz,
}

pub struct Plot {
    pub title: String,
    pub unit: String,
    pub axis: Axis,
    pub lines: Vec<Line>,
    /// Vertical lines: x and a label (filter frequencies).
    pub marks: Vec<(f64, String)>,
}

impl Plot {
    fn new(title: &str, unit: &str) -> Self {
        Plot {
            title: title.into(),
            unit: unit.into(),
            axis: Axis::Time,
            lines: Vec::new(),
            marks: Vec::new(),
        }
    }

    fn add(mut self, name: &str, s: Option<Series>) -> Self {
        if let Some(s) = s.filter(|s| !s.is_empty()) {
            self.lines.push(Line {
                name: name.into(),
                s,
                dashed: false,
            });
        }
        self
    }

    /// A setpoint line, shown only with its value line before it.
    fn setpoint(mut self, name: &str, s: Option<Series>) -> Self {
        if let Some(s) = s.filter(|s| !s.is_empty()) {
            self.lines.push(Line {
                name: name.into(),
                s,
                dashed: true,
            });
        }
        self
    }
}

fn map(s: Option<Series>, f: impl Fn(f64) -> f64) -> Option<Series> {
    s.map(|mut s| {
        s.v.iter_mut().for_each(|v| *v = f(*v));
        s
    })
}

/// `f(a, b)` at the times of `a`; `b` is sampled at or before each time.
fn combine(a: &Series, b: &Series, f: impl Fn(f64, f64) -> f64) -> Series {
    let same = a.t == b.t;
    let mut out = Series::default();
    for (i, (&t, &x)) in a.t.iter().zip(&a.v).enumerate() {
        let y = if same { Some(b.v[i]) } else { b.at(t) };
        if let Some(y) = y {
            out.t.push(t);
            out.v.push(f(x, y));
        }
    }
    out
}

/// Roll, pitch and yaw in degrees from the quaternion fields `{prefix}[0..4]` (w, x, y, z).
fn euler(log: &FlightLog, topic: &str, prefix: &str) -> Option<[Series; 3]> {
    let q: Vec<Series> = (0..4)
        .map(|i| log.series(topic, &format!("{prefix}[{i}]")))
        .collect::<Option<_>>()?;
    if q[0].is_empty() || q.iter().any(|s| s.v.len() != q[0].v.len()) {
        return None;
    }
    let mut out = [q[0].clone(), q[0].clone(), q[0].clone()];
    for i in 0..q[0].v.len() {
        let (w, x, y, z) = (q[0].v[i], q[1].v[i], q[2].v[i], q[3].v[i]);
        out[0].v[i] = (2.0 * (w * x + y * z)).atan2(1.0 - 2.0 * (x * x + y * y)).to_degrees();
        out[1].v[i] = (2.0 * (w * y - z * x)).clamp(-1.0, 1.0).asin().to_degrees();
        out[2].v[i] = (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z)).to_degrees();
    }
    Some(out)
}

/// The value of a numbered field `name[i]` for each i that changes in the log (used outputs and channels).
fn used_channels(log: &FlightLog, topic: &str, name: impl Fn(usize) -> String, n: usize) -> Vec<(usize, Series)> {
    (0..n)
        .filter_map(|i| Some((i, log.series(topic, &name(i))?)))
        .filter(|(_, s)| s.max().zip(s.min()).is_some_and(|(a, b)| a - b > 1e-6 && a != 0.0))
        .collect()
}

/// The topic instance with the most records: `actuator_outputs`, `actuator_outputs[1]`…
fn busiest(log: &FlightLog, topic: &str) -> Option<String> {
    log.topics
        .iter()
        .filter(|(n, _)| *n == topic || n.strip_prefix(topic).is_some_and(|r| r.starts_with('[')))
        .max_by_key(|(_, t)| t.records.len())
        .filter(|(_, t)| !t.records.is_empty())
        .map(|(n, _)| n.clone())
}

/// Intervals of seconds where `armed(value)` holds.
fn intervals(s: &Series, end: f64, on: impl Fn(f64) -> bool) -> Vec<(f64, f64)> {
    let mut out = Vec::new();
    let mut start = None;
    for (&t, &v) in s.t.iter().zip(&s.v) {
        match (start, on(v)) {
            (None, true) => start = Some(t),
            (Some(a), false) => {
                out.push((a, t));
                start = None;
            }
            _ => {}
        }
    }
    if let Some(a) = start {
        out.push((a, end));
    }
    out
}

/// The armed intervals of the log.
pub fn armed(log: &FlightLog) -> Vec<(f64, f64)> {
    match log.format {
        Format::DataFlash => log
            .series("ARM", "ArmState")
            .map(|s| intervals(&s, log.duration, |v| v >= 1.0))
            .unwrap_or_default(),
        Format::ULog => log
            .series("vehicle_status", "arming_state")
            .map(|s| intervals(&s, log.duration, |v| v == 2.0))
            .unwrap_or_default(),
        // Bit 0 of the active modes is ARM. Without slow frames: Betaflight logs only while armed by default.
        Format::Blackbox => log
            .series("slow", "flightModeFlags")
            .map(|s| intervals(&s, log.duration, |v| v as u32 & 1 != 0))
            .unwrap_or_else(|| vec![(0.0, log.duration)]),
    }
}

/// Mode changes: the start time and the mode name.
pub fn modes(log: &FlightLog) -> Vec<(f64, String)> {
    let (s, name): (Option<Series>, Box<dyn Fn(u32) -> String>) = match log.format {
        Format::DataFlash => {
            let table = crate::vehicle::Vehicle::ardupilot_modes_of(log.info.get("vehicle").map_or("", |v| v));
            (
                log.series("MODE", "ModeNum").or_else(|| log.series("MODE", "Mode")),
                Box::new(move |n| {
                    table
                        .iter()
                        .find(|(_, m)| *m == n)
                        .map_or(format!("Mode {n}"), |(s, _)| s.to_string())
                }),
            )
        }
        Format::ULog => (log.series("vehicle_status", "nav_state"), Box::new(px4_nav_state)),
        // The active modes of Betaflight: bit 1 ANGLE, bit 2 HORIZON; else the rate mode.
        Format::Blackbox => (
            log.series("slow", "flightModeFlags"),
            Box::new(|n| {
                match () {
                    () if n & 2 != 0 => "Angle",
                    () if n & 4 != 0 => "Horizon",
                    () => "Acro",
                }
                .into()
            }),
        ),
    };
    let mut out: Vec<(f64, String)> = Vec::new();
    let Some(s) = s else { return out };
    for (&t, &v) in s.t.iter().zip(&s.v) {
        let n = name(v as u32);
        if out.last().is_none_or(|(_, last)| *last != n) {
            out.push((t.max(0.0), n));
        }
    }
    out
}

fn px4_nav_state(n: u32) -> String {
    match n {
        0 => "Manual",
        1 => "Altitude",
        2 => "Position",
        3 => "Mission",
        4 => "Hold",
        5 => "Return",
        10 => "Acro",
        12 => "Descend",
        13 => "Termination",
        14 => "Offboard",
        15 => "Stabilized",
        17 => "Takeoff",
        18 => "Land",
        19 => "Follow",
        20 => "Precision land",
        21 => "Orbit",
        22 => "VTOL takeoff",
        _ => return format!("Mode {n}"),
    }
    .into()
}

/// The time charts of the log.
pub fn plots(log: &FlightLog) -> Vec<Plot> {
    let mut p = match log.format {
        Format::DataFlash => ardupilot_plots(log),
        Format::ULog => px4_plots(log),
        Format::Blackbox => betaflight_plots(log),
    };
    p.retain(|p| !p.lines.is_empty());
    p
}

fn betaflight_plots(log: &FlightLog) -> Vec<Plot> {
    let s = |f: &str| log.series("main", f);
    let mut out = Vec::new();
    for (i, axis) in ["Roll", "Pitch", "Yaw"].iter().enumerate() {
        out.push(
            Plot::new(&format!("{axis} rate"), "°/s")
                .add(&format!("{axis} rate"), s(&format!("gyroADC[{i}]")))
                .setpoint(&format!("{axis} rate setpoint"), s(&format!("setpoint[{i}]"))),
        );
    }
    out.push(Plot::new("Battery voltage", "V").add("Voltage", s("vbatLatest")));
    out.push(Plot::new("Battery current", "A").add("Current", s("amperageLatest")));
    out.push(Plot::new("GPS satellites", "").add("Satellites", log.series("gps", "GPS_numSat")));
    let mut rc = Plot::new("RC command", "");
    for (i, name) in ["Roll", "Pitch", "Yaw", "Throttle"].iter().enumerate() {
        rc = rc.add(name, s(&format!("rcCommand[{i}]")));
    }
    out.push(rc);
    let mut motors = Plot::new("Outputs", "");
    for i in 0..8 {
        motors = motors.add(&format!("Motor {}", i + 1), s(&format!("motor[{i}]")));
    }
    out.push(motors);
    out
}

fn ardupilot_plots(log: &FlightLog) -> Vec<Plot> {
    let s = |t: &str, f: &str| log.series(t, f);
    let mut out = vec![
        Plot::new("Roll", "°")
            .add("Roll", s("ATT", "Roll"))
            .setpoint("Roll setpoint", s("ATT", "DesRoll")),
        Plot::new("Pitch", "°")
            .add("Pitch", s("ATT", "Pitch"))
            .setpoint("Pitch setpoint", s("ATT", "DesPitch")),
        Plot::new("Yaw", "°")
            .add("Yaw", s("ATT", "Yaw"))
            .setpoint("Yaw setpoint", s("ATT", "DesYaw")),
        Plot::new("Roll rate", "°/s")
            .add("Roll rate", s("RATE", "R"))
            .setpoint("Roll rate setpoint", s("RATE", "RDes")),
        Plot::new("Pitch rate", "°/s")
            .add("Pitch rate", s("RATE", "P"))
            .setpoint("Pitch rate setpoint", s("RATE", "PDes")),
        Plot::new("Yaw rate", "°/s")
            .add("Yaw rate", s("RATE", "Y"))
            .setpoint("Yaw rate setpoint", s("RATE", "YDes")),
        Plot::new("Altitude", "m")
            .add("Altitude (EKF)", s("CTUN", "Alt"))
            .add("Barometer", s("CTUN", "BAlt"))
            .setpoint("Altitude setpoint", s("CTUN", "DAlt")),
        Plot::new("Climb rate", "m/s")
            .add("Climb rate", s("CTUN", "CRt"))
            .setpoint("Climb rate setpoint", s("CTUN", "DCRt")),
        Plot::new("Ground speed", "m/s").add("GPS", s("GPS", "Spd")),
        Plot::new("Throttle", "%")
            .add("Throttle out", map(s("CTUN", "ThO"), |v| v * 100.0))
            .add("Hover throttle", map(s("CTUN", "ThH"), |v| v * 100.0)),
        Plot::new("Battery voltage", "V").add("Voltage", s("BAT", "Volt")),
        Plot::new("Battery current", "A").add("Current", s("BAT", "Curr")),
        Plot::new("Vibration", "m/s²")
            .add("X", s("VIBE", "VibeX"))
            .add("Y", s("VIBE", "VibeY"))
            .add("Z", s("VIBE", "VibeZ")),
        Plot::new("GPS satellites", "").add("Satellites", s("GPS", "NSats")),
    ];
    let mut rc = Plot::new("RC input", "µs");
    for (i, name) in ["Roll", "Pitch", "Throttle", "Yaw"].iter().enumerate() {
        rc = rc.add(&format!("{name} (C{})", i + 1), s("RCIN", &format!("C{}", i + 1)));
    }
    out.push(rc);
    let mut motors = Plot::new("Outputs", "µs");
    for (i, s) in used_channels(log, "RCOU", |i| format!("C{}", i + 1), 16) {
        motors = motors.add(&format!("C{}", i + 1), Some(s));
    }
    out.push(motors);
    out
}

fn px4_plots(log: &FlightLog) -> Vec<Plot> {
    let s = |t: &str, f: &str| log.series(t, f);
    let deg = |t: &str, f: &str| map(log.series(t, f), f64::to_degrees);
    let [r, p, y] = euler(log, "vehicle_attitude", "q")
        .map(|e| e.map(Some))
        .unwrap_or_default();
    let [rd, pd, yd] = euler(log, "vehicle_attitude_setpoint", "q_d")
        .map(|e| e.map(Some))
        .unwrap_or_default();
    let up = |t: &str, f: &str| map(log.series(t, f), |v| -v);
    let ground = match (s("vehicle_local_position", "vx"), s("vehicle_local_position", "vy")) {
        (Some(a), Some(b)) => Some(combine(&a, &b, f64::hypot)),
        _ => None,
    };
    let mut out = vec![
        Plot::new("Roll", "°").add("Roll", r).setpoint("Roll setpoint", rd),
        Plot::new("Pitch", "°").add("Pitch", p).setpoint("Pitch setpoint", pd),
        Plot::new("Yaw", "°").add("Yaw", y).setpoint("Yaw setpoint", yd),
        Plot::new("Roll rate", "°/s")
            .add("Roll rate", deg("vehicle_angular_velocity", "xyz[0]"))
            .setpoint("Roll rate setpoint", deg("vehicle_rates_setpoint", "roll")),
        Plot::new("Pitch rate", "°/s")
            .add("Pitch rate", deg("vehicle_angular_velocity", "xyz[1]"))
            .setpoint("Pitch rate setpoint", deg("vehicle_rates_setpoint", "pitch")),
        Plot::new("Yaw rate", "°/s")
            .add("Yaw rate", deg("vehicle_angular_velocity", "xyz[2]"))
            .setpoint("Yaw rate setpoint", deg("vehicle_rates_setpoint", "yaw")),
        Plot::new("Altitude", "m")
            .add("Altitude (EKF)", up("vehicle_local_position", "z"))
            .setpoint("Altitude setpoint", up("vehicle_local_position_setpoint", "z")),
        Plot::new("Climb rate", "m/s")
            .add("Climb rate", up("vehicle_local_position", "vz"))
            .setpoint("Climb rate setpoint", up("vehicle_local_position_setpoint", "vz")),
        Plot::new("Ground speed", "m/s").add("Ground speed", ground),
        Plot::new("Thrust", "%").add(
            "Thrust setpoint",
            map(s("vehicle_thrust_setpoint", "xyz[2]"), |v| -v * 100.0),
        ),
        Plot::new("Battery voltage", "V").add("Voltage", s("battery_status", "voltage_v")),
        Plot::new("Battery current", "A").add("Current", s("battery_status", "current_a")),
        Plot::new("Vibration", "m/s²").add(
            "Accelerometer vibration",
            s("vehicle_imu_status", "accel_vibration_metric"),
        ),
        Plot::new("GPS satellites", "").add(
            "Satellites",
            log.first_series(&[
                ("vehicle_gps_position", "satellites_used"),
                ("sensor_gps", "satellites_used"),
            ]),
        ),
    ];
    let mut rc = Plot::new("RC input", "µs");
    for i in 0..4 {
        rc = rc.add(&format!("Channel {}", i + 1), s("input_rc", &format!("values[{i}]")));
    }
    out.push(rc);
    if let Some(topic) = busiest(log, "actuator_outputs") {
        let mut motors = Plot::new("Outputs", "");
        for (i, s) in used_channels(log, &topic, |i| format!("output[{i}]"), 16) {
            motors = motors.add(&format!("Output {}", i + 1), Some(s));
        }
        out.push(motors);
    }
    out
}

/// The GPS track in metres north and east of the first fix, while armed when the log tells.
pub struct Track {
    pub north: Vec<f64>,
    pub east: Vec<f64>,
}

pub fn track(log: &FlightLog, armed: &[(f64, f64)]) -> Option<Track> {
    let (lat, lon, fix) = match log.format {
        Format::DataFlash => (
            log.series("GPS", "Lat")?,
            log.series("GPS", "Lng")?,
            log.series("GPS", "Status")?,
        ),
        Format::ULog => {
            let topic = ["vehicle_gps_position", "sensor_gps"]
                .into_iter()
                .find(|t| log.has(t))?;
            let (lat, lon) = match (log.series(topic, "latitude_deg"), log.series(topic, "longitude_deg")) {
                (Some(a), Some(b)) => (a, b),
                _ => (
                    map(log.series(topic, "lat"), |v| v * 1e-7)?,
                    map(log.series(topic, "lon"), |v| v * 1e-7)?,
                ),
            };
            (lat, lon, log.series(topic, "fix_type")?)
        }
        // No fix type in the log: 3 for a 3D fix from 4 satellites.
        Format::Blackbox => (
            log.series("gps", "GPS_coord[0]")?,
            log.series("gps", "GPS_coord[1]")?,
            map(log.series("gps", "GPS_numSat"), |n| if n >= 4.0 { 3.0 } else { 0.0 })?,
        ),
    };
    let in_flight = |t: f64| armed.is_empty() || armed.iter().any(|(a, b)| t >= *a && t <= *b);
    let points: Vec<(f64, f64)> = (0..lat.v.len().min(lon.v.len()).min(fix.v.len()))
        .filter(|&i| fix.v[i] >= 3.0 && in_flight(lat.t[i]) && lat.v[i] != 0.0)
        .map(|i| (lat.v[i], lon.v[i]))
        .collect();
    let &(lat0, lon0) = points.first()?;
    // Metres for each degree; good to 0.5 % over the size of a flight.
    let m = 111_320.0;
    Some(Track {
        north: points.iter().map(|p| (p.0 - lat0) * m).collect(),
        east: points
            .iter()
            .map(|p| (p.1 - lon0) * m * lat0.to_radians().cos())
            .collect(),
    })
}

impl Track {
    pub fn length(&self) -> f64 {
        (1..self.north.len())
            .map(|i| (self.north[i] - self.north[i - 1]).hypot(self.east[i] - self.east[i - 1]))
            .sum()
    }

    pub fn farthest(&self) -> f64 {
        self.north
            .iter()
            .zip(&self.east)
            .map(|(n, e)| n.hypot(*e))
            .fold(0.0, f64::max)
    }
}

// ---------------------------------------------------------------- Filter review

/// Gyro samples at one rate without gaps, in °/s.
struct Block {
    rate: f64,
    axes: [Vec<f64>; 3],
}

pub struct Spectrum {
    /// What the samples are, for example "batch sampler, before the filters".
    pub source: String,
    pub rate: f64,
    pub hz: Vec<f64>,
    /// Power spectral density of X, Y, Z in dB((°/s)²/Hz).
    pub db: [Vec<f64>; 3],
    /// Frequency and dB of the strongest peaks of the sum of the axes, strongest first.
    pub peaks: Vec<(f64, f64)>,
}

/// Splits samples at gaps into blocks with one rate.
fn blocks_of(t: &[f64], axes: [&[f64]; 3], out: &mut Vec<Block>) {
    if t.len() < 64 {
        return;
    }
    let mut dt: Vec<f64> = t.windows(2).map(|w| w[1] - w[0]).filter(|d| *d > 0.0).collect();
    if dt.is_empty() {
        return;
    }
    dt.sort_by(f64::total_cmp);
    let step = dt[dt.len() / 2];
    let mut start = 0;
    for i in 1..=t.len() {
        if i == t.len() || t[i] - t[i - 1] > 3.0 * step || t[i] <= t[i - 1] {
            out.push(Block {
                rate: 1.0 / step,
                axes: axes.map(|a| a[start..i].to_vec()),
            });
            start = i;
        }
    }
}

fn in_any(t: f64, armed: &[(f64, f64)]) -> bool {
    armed.is_empty() || armed.iter().any(|(a, b)| t >= *a && t <= *b)
}

/// Below this sample rate, the spectrum shows nothing of the motors.
const MIN_RATE: f64 = 100.0;

/// Gyro data in the best source of the log: high-rate samples before the filters when logged.
fn gyro_blocks(log: &FlightLog, armed: &[(f64, f64)]) -> Option<(String, Vec<Block>)> {
    let mut blocks = Vec::new();
    match log.format {
        Format::DataFlash => {
            // The batch sampler: an ISBH head for each batch, its samples in ISBD records of 32.
            if let (Some(n), Some(ty), Some(mul), Some(rate)) = (
                log.series("ISBH", "N"),
                log.series("ISBH", "type"),
                log.series("ISBH", "mul"),
                log.series("ISBH", "smp_rate"),
            ) {
                let gyro: std::collections::HashMap<u64, (f64, f64)> = (0..n.v.len())
                    .filter(|&i| ty.v[i] == 1.0 && mul.v[i] > 0.0)
                    .map(|i| (n.v[i] as u64, (mul.v[i], rate.v[i])))
                    .collect();
                let dn = log.series("ISBD", "N").unwrap_or_default();
                let cols: Vec<Vec<Series>> = ["x", "y", "z"]
                    .iter()
                    .map(|a| {
                        (0..32)
                            .filter_map(|i| log.series("ISBD", &format!("{a}[{i}]")))
                            .collect()
                    })
                    .collect();
                if cols.iter().all(|c| c.len() == 32) {
                    let mut batches: std::collections::BTreeMap<u64, Block> = Default::default();
                    for (j, (&t, &batch)) in dn.t.iter().zip(&dn.v).enumerate() {
                        let Some(&(mul, rate)) = gyro.get(&(batch as u64)) else {
                            continue;
                        };
                        if !in_any(t, armed) {
                            continue;
                        }
                        let b = batches.entry(batch as u64).or_insert(Block {
                            rate,
                            axes: Default::default(),
                        });
                        for (axis, col) in cols.iter().enumerate() {
                            b.axes[axis].extend(col.iter().map(|s| (s.v[j] / mul).to_degrees()));
                        }
                    }
                    blocks.extend(batches.into_values());
                    if !blocks.is_empty() {
                        return Some(("batch sampler (ISBD), IMU 1, before the filters".into(), blocks));
                    }
                }
            }
            for (topic, source) in [
                ("GYR", "raw IMU log (GYR), IMU 1"),
                ("IMU", "IMU log at the log rate, IMU 1, after the filters"),
            ] {
                let axes = ["GyrX", "GyrY", "GyrZ"].map(|f| log.series(topic, f));
                if let [Some(x), Some(y), Some(z)] = axes {
                    let keep: Vec<usize> = (0..x.t.len()).filter(|&i| in_any(x.t[i], armed)).collect();
                    let pick = |s: &Series| keep.iter().map(|&i| s.v[i].to_degrees()).collect::<Vec<_>>();
                    let t: Vec<f64> = keep.iter().map(|&i| x.t[i]).collect();
                    blocks_of(&t, [&pick(&x), &pick(&y), &pick(&z)], &mut blocks);
                    if blocks.iter().any(|b| b.rate > MIN_RATE) {
                        return Some((source.into(), blocks));
                    }
                    blocks.clear();
                }
            }
            None
        }
        Format::Blackbox => {
            for (field, source) in [
                ("gyroUnfilt", "gyroUnfilt at the log rate, before the filters"),
                ("gyroADC", "gyroADC at the log rate, after the filters"),
            ] {
                if let [Some(x), Some(y), Some(z)] = [0, 1, 2].map(|i| log.series("main", &format!("{field}[{i}]"))) {
                    let keep: Vec<usize> = (0..x.t.len()).filter(|&i| in_any(x.t[i], armed)).collect();
                    let pick = |s: &Series| keep.iter().map(|&i| s.v[i]).collect::<Vec<_>>();
                    let t: Vec<f64> = keep.iter().map(|&i| x.t[i]).collect();
                    blocks_of(&t, [&pick(&x), &pick(&y), &pick(&z)], &mut blocks);
                    if blocks.iter().any(|b| b.rate > MIN_RATE) {
                        return Some((source.into(), blocks));
                    }
                    blocks.clear();
                }
            }
            None
        }
        Format::ULog => {
            // sensor_gyro_fifo: up to 32 samples in each record, `dt` µs apart, value × scale in rad/s.
            if let (Some(dt), Some(scale), Some(count)) = (
                log.series("sensor_gyro_fifo", "dt"),
                log.series("sensor_gyro_fifo", "scale"),
                log.series("sensor_gyro_fifo", "samples"),
            ) {
                let cols: Vec<Vec<Series>> = ["x", "y", "z"]
                    .iter()
                    .map(|a| {
                        (0..32)
                            .filter_map(|i| log.series("sensor_gyro_fifo", &format!("{a}[{i}]")))
                            .collect()
                    })
                    .collect();
                if cols.iter().all(|c| c.len() == 32) {
                    let (mut t, mut axes) = (Vec::new(), [Vec::new(), Vec::new(), Vec::new()]);
                    for j in 0..dt.v.len() {
                        if !in_any(dt.t[j], armed) {
                            continue;
                        }
                        let n = (count.v[j] as usize).min(32);
                        t.extend((0..n).map(|k| dt.t[j] + (k as f64 - n as f64 + 1.0) * dt.v[j] / 1e6));
                        for (axis, col) in axes.iter_mut().zip(&cols) {
                            axis.extend(col[..n].iter().map(|s| (s.v[j] * scale.v[j]).to_degrees()));
                        }
                    }
                    blocks_of(&t, [&axes[0], &axes[1], &axes[2]], &mut blocks);
                    if !blocks.is_empty() {
                        return Some(("sensor_gyro_fifo, before the filters".into(), blocks));
                    }
                }
            }
            for (topic, field, source) in [
                (
                    "sensor_gyro",
                    ["x", "y", "z"],
                    "sensor_gyro at the log rate, before the filters",
                ),
                (
                    "sensor_combined",
                    ["gyro_rad[0]", "gyro_rad[1]", "gyro_rad[2]"],
                    "sensor_combined at the log rate, after the filters",
                ),
            ] {
                if let [Some(x), Some(y), Some(z)] = field.map(|f| log.series(topic, f)) {
                    let keep: Vec<usize> = (0..x.t.len()).filter(|&i| in_any(x.t[i], armed)).collect();
                    let pick = |s: &Series| keep.iter().map(|&i| s.v[i].to_degrees()).collect::<Vec<_>>();
                    let t: Vec<f64> = keep.iter().map(|&i| x.t[i]).collect();
                    blocks_of(&t, [&pick(&x), &pick(&y), &pick(&z)], &mut blocks);
                    if blocks.iter().any(|b| b.rate > MIN_RATE) {
                        return Some((source.into(), blocks));
                    }
                    blocks.clear();
                }
            }
            None
        }
    }
}

/// In-place radix-2 FFT. `re.len()` must be a power of two.
fn fft(re: &mut [f64], im: &mut [f64]) {
    let n = re.len();
    let mut j = 0;
    for i in 1..n {
        let mut bit = n >> 1;
        while j & bit != 0 {
            j ^= bit;
            bit >>= 1;
        }
        j |= bit;
        if i < j {
            re.swap(i, j);
            im.swap(i, j);
        }
    }
    let mut len = 2;
    while len <= n {
        let a = -2.0 * std::f64::consts::PI / len as f64;
        for start in (0..n).step_by(len) {
            for k in 0..len / 2 {
                let (wr, wi) = ((a * k as f64).cos(), (a * k as f64).sin());
                let (p, q) = (start + k, start + k + len / 2);
                let (xr, xi) = (re[q] * wr - im[q] * wi, re[q] * wi + im[q] * wr);
                (re[q], im[q]) = (re[p] - xr, im[p] - xi);
                (re[p], im[p]) = (re[p] + xr, im[p] + xi);
            }
        }
        len <<= 1;
    }
}

/// Welch's method: Hann window, half overlap, one-sided density. Returns the linear PSD for each axis.
fn welch(blocks: &[Block], n: usize) -> ([Vec<f64>; 3], usize) {
    let window: Vec<f64> = (0..n)
        .map(|i| 0.5 - 0.5 * (2.0 * std::f64::consts::PI * i as f64 / n as f64).cos())
        .collect();
    let power: f64 = window.iter().map(|w| w * w).sum();
    let mut psd = [vec![0.0; n / 2 + 1], vec![0.0; n / 2 + 1], vec![0.0; n / 2 + 1]];
    let mut segments = 0;
    for b in blocks {
        let len = b.axes[0].len();
        let mut start = 0;
        while start + n <= len {
            for (axis, out) in psd.iter_mut().enumerate() {
                let x = &b.axes[axis][start..start + n];
                let mean = x.iter().sum::<f64>() / n as f64;
                let mut re: Vec<f64> = x.iter().zip(&window).map(|(v, w)| (v - mean) * w).collect();
                let mut im = vec![0.0; n];
                fft(&mut re, &mut im);
                for (k, o) in out.iter_mut().enumerate() {
                    let one_sided = if k == 0 || k == n / 2 { 1.0 } else { 2.0 };
                    *o += one_sided * (re[k] * re[k] + im[k] * im[k]) / (b.rate * power);
                }
            }
            segments += 1;
            start += n / 2;
        }
    }
    for out in &mut psd {
        out.iter_mut().for_each(|v| *v /= segments.max(1) as f64);
    }
    (psd, segments)
}

pub fn spectrum(log: &FlightLog, armed: &[(f64, f64)]) -> Option<Spectrum> {
    let (source, mut blocks) = gyro_blocks(log, armed)?;
    let rate = blocks.first()?.rate;
    // One rate for all: a log can change it (a new parameter value) in the middle.
    blocks.retain(|b| (b.rate - rate).abs() < rate * 0.05);
    // About 1 Hz to 2 Hz for each bin.
    let n = (rate.log2().floor().exp2() as usize).clamp(128, 1024);
    let (psd, segments) = welch(&blocks, n);
    if segments == 0 {
        return None;
    }
    let hz: Vec<f64> = (0..=n / 2).map(|k| k as f64 * rate / n as f64).collect();
    let sum: Vec<f64> = (0..hz.len()).map(|k| psd[0][k] + psd[1][k] + psd[2][k]).collect();
    let db = |v: f64| 10.0 * v.max(1e-12).log10();
    Some(Spectrum {
        source,
        rate,
        peaks: peaks(&hz, &sum.iter().map(|v| db(*v)).collect::<Vec<_>>()),
        db: psd.map(|p| p.into_iter().map(db).collect()),
        hz,
    })
}

/// The strongest local maxima above 25 Hz that stand 10 dB over the median, at least 10 Hz apart.
fn peaks(hz: &[f64], db: &[f64]) -> Vec<(f64, f64)> {
    let range: Vec<usize> = (1..hz.len() - 1)
        .filter(|&k| hz[k] >= 25.0 && hz[k] < hz[hz.len() - 1] * 0.95)
        .collect();
    let mut sorted: Vec<f64> = range.iter().map(|&k| db[k]).collect();
    if sorted.is_empty() {
        return Vec::new();
    }
    sorted.sort_by(f64::total_cmp);
    let floor = sorted[sorted.len() / 2];
    let mut candidates: Vec<(f64, f64)> = range
        .iter()
        .filter(|&&k| db[k] >= db[k - 1] && db[k] >= db[k + 1] && db[k] > floor + 10.0)
        .map(|&k| (hz[k], db[k]))
        .collect();
    candidates.sort_by(|a, b| b.1.total_cmp(&a.1));
    let mut out: Vec<(f64, f64)> = Vec::new();
    for c in candidates {
        if out.iter().all(|p| (p.0 - c.0).abs() > 10.0) {
            out.push(c);
        }
        if out.len() == 3 {
            break;
        }
    }
    out
}

/// Filter parameters of the log that are set, with a short meaning.
pub fn filter_params(log: &FlightLog) -> Vec<(&'static str, f64, &'static str)> {
    let names: &[(&str, &str)] = match log.format {
        Format::DataFlash => &[
            ("INS_GYRO_FILTER", "Gyro low-pass cutoff (Hz)"),
            ("INS_HNTCH_ENABLE", "Harmonic notch 1 on"),
            (
                "INS_HNTCH_MODE",
                "Notch 1 follows: 0 fixed, 1 throttle, 3 ESC RPM, 4 in-flight FFT",
            ),
            ("INS_HNTCH_FREQ", "Notch 1 centre (Hz)"),
            ("INS_HNTCH_BW", "Notch 1 bandwidth (Hz)"),
            ("INS_HNTCH_REF", "Notch 1 reference (hover throttle)"),
            ("INS_HNTCH_HMNCS", "Notch 1 harmonics (bit mask)"),
            ("INS_HNTCH_ATT", "Notch 1 attenuation (dB)"),
            ("INS_HNTC2_ENABLE", "Harmonic notch 2 on"),
            ("INS_HNTC2_FREQ", "Notch 2 centre (Hz)"),
            ("ATC_RAT_RLL_FLTD", "Roll rate D-term filter (Hz)"),
            ("ATC_RAT_PIT_FLTD", "Pitch rate D-term filter (Hz)"),
        ],
        Format::ULog => &[
            ("IMU_GYRO_CUTOFF", "Gyro low-pass cutoff (Hz)"),
            ("IMU_DGYRO_CUTOFF", "D-term low-pass cutoff (Hz)"),
            ("IMU_GYRO_NF0_FRQ", "Static notch 1 centre (Hz, 0 off)"),
            ("IMU_GYRO_NF0_BW", "Static notch 1 bandwidth (Hz)"),
            ("IMU_GYRO_NF1_FRQ", "Static notch 2 centre (Hz, 0 off)"),
            ("IMU_GYRO_NF1_BW", "Static notch 2 bandwidth (Hz)"),
            ("IMU_GYRO_DNF_EN", "Dynamic notch: 1 ESC RPM, 2 FFT"),
            ("IMU_GYRO_DNF_MIN", "Dynamic notch lowest frequency (Hz)"),
            ("IMU_GYRO_FFT_EN", "Onboard gyro FFT on"),
        ],
        Format::Blackbox => &[
            ("gyro_lowpass_hz", "Gyro low-pass 1 cutoff (Hz, 0 off)"),
            ("gyro_lowpass2_hz", "Gyro low-pass 2 cutoff (Hz, 0 off)"),
            ("dterm_lowpass_hz", "D-term low-pass 1 cutoff (Hz)"),
            ("dyn_notch_min_hz", "Dynamic notch lowest frequency (Hz)"),
            ("dyn_notch_max_hz", "Dynamic notch highest frequency (Hz)"),
            ("dshot_bidir", "Bidirectional DShot (RPM telemetry) on"),
            ("gyro_rpm_notch_harmonics", "RPM filter harmonics (0 off)"),
        ],
    };
    names
        .iter()
        .filter_map(|(n, what)| Some((*n, log.param(n)?, *what)))
        .collect()
}

/// Vertical lines for the filter frequencies in the spectrum.
pub fn filter_marks(log: &FlightLog) -> Vec<(f64, String)> {
    let mut out = Vec::new();
    let mut add = |name: &str, label: &str| {
        if let Some(v) = log.param(name).filter(|v| *v > 0.0) {
            out.push((v, label.to_owned()));
        }
    };
    match log.format {
        Format::DataFlash => {
            add("INS_GYRO_FILTER", "Low-pass");
            if log.param("INS_HNTCH_ENABLE") == Some(1.0) {
                add("INS_HNTCH_FREQ", "Notch");
            }
        }
        Format::ULog => {
            add("IMU_GYRO_CUTOFF", "Low-pass");
            add("IMU_GYRO_NF0_FRQ", "Notch 1");
            add("IMU_GYRO_NF1_FRQ", "Notch 2");
        }
        Format::Blackbox => {
            add("gyro_lowpass_hz", "Low-pass 1");
            add("gyro_lowpass2_hz", "Low-pass 2");
        }
    }
    out
}

/// Findings and parameter suggestions from the spectrum.
pub fn filter_findings(log: &FlightLog, s: &Spectrum) -> Vec<String> {
    let mut out = Vec::new();
    let Some(&(f, db)) = s.peaks.first() else {
        out.push("No strong noise peak above 25 Hz. The filters need no change for this flight.".into());
        return out;
    };
    let f = f.round();
    out.push(format!("The strongest noise is at {f} Hz ({db:.0} dB)."));
    if s.peaks.iter().any(|p| (p.0 - 2.0 * f).abs() < 0.1 * f) {
        out.push(format!("There is also noise at the second harmonic ({} Hz).", 2.0 * f));
    }
    if s.rate < 2.0 * f * 1.2 {
        out.push(
            "The sample rate is close to twice the peak frequency: log faster samples for a better result.".into(),
        );
    }
    let esc_rpm = match log.format {
        Format::DataFlash => log.series("ESC", "RPM").and_then(|s| s.max()).is_some_and(|m| m > 0.0),
        Format::ULog => log.has("esc_status"),
        Format::Blackbox => log.param("dshot_bidir") == Some(1.0),
    };
    match log.format {
        Format::DataFlash => {
            if let Some(lpf) = log.param("INS_GYRO_FILTER").filter(|c| *c > f) {
                out.push(format!(
                    "The gyro low-pass cutoff ({lpf} Hz) is above the peak: it does not remove this noise."
                ));
            }
            if log.param("INS_HNTCH_ENABLE") != Some(1.0) {
                let (mode, why) = if esc_rpm {
                    (3, "ESC telemetry RPM")
                } else {
                    (1, "throttle")
                };
                let hover = log
                    .param("MOT_THST_HOVER")
                    .map_or(String::new(), |h| format!(", INS_HNTCH_REF = {h:.2}"));
                out.push(format!(
                    "Suggestion: enable the harmonic notch, which follows the {why}: INS_HNTCH_ENABLE = 1 (then \
                     refresh the parameters), INS_HNTCH_MODE = {mode}, INS_HNTCH_FREQ = {}, INS_HNTCH_BW = {}{hover}, \
                     INS_HNTCH_HMNCS = 3.",
                    (f * 0.8).round(),
                    (f / 2.0).round()
                ));
            } else if let Some(nf) = log.param("INS_HNTCH_FREQ")
                && log.param("INS_HNTCH_MODE").is_some_and(|m| m <= 1.0)
                && (nf - f).abs() > 0.3 * f
            {
                out.push(format!(
                    "The notch centre ({nf} Hz) is far from the peak. Suggestion: INS_HNTCH_FREQ = {}.",
                    (f * 0.8).round()
                ));
            } else {
                out.push(
                    "The harmonic notch is on. If the noise is before the filters, this is what the notch removes."
                        .into(),
                );
            }
        }
        Format::ULog => {
            if let Some(lpf) = log.param("IMU_GYRO_CUTOFF").filter(|c| *c > f) {
                out.push(format!(
                    "The gyro low-pass cutoff ({lpf} Hz) is above the peak: it does not remove this noise."
                ));
            }
            let dnf = log.param("IMU_GYRO_DNF_EN").unwrap_or(0.0) as u32;
            if dnf == 0 && esc_rpm {
                out.push(
                    "Suggestion: the log has ESC RPM. Set IMU_GYRO_DNF_EN = 1 for a notch that follows the motors."
                        .into(),
                );
            } else if dnf == 0 && log.param("IMU_GYRO_NF0_FRQ").unwrap_or(0.0) == 0.0 {
                out.push(format!(
                    "Suggestion: a static notch, IMU_GYRO_NF0_FRQ = {f}, IMU_GYRO_NF0_BW = {}. Or IMU_GYRO_DNF_EN = 2 \
                     (the onboard FFT) if the frequency changes with the throttle.",
                    (f / 4.0).round().max(10.0)
                ));
            }
        }
        Format::Blackbox => {
            if let Some(lpf) = log.param("gyro_lowpass_hz").filter(|c| *c > f) {
                out.push(format!(
                    "The gyro low-pass cutoff ({lpf} Hz) is above the peak: it does not remove this noise."
                ));
            }
            if !esc_rpm {
                out.push(
                    "Suggestion: the RPM filter follows the motor noise. It needs ESCs with bidirectional DShot: \
                     set dshot_bidir = ON and rpm_filter_harmonics = 3."
                        .into(),
                );
            } else if log.param("dyn_notch_max_hz").is_some_and(|m| m < f) {
                out.push(format!(
                    "The peak is above the dynamic notch range. Suggestion: dyn_notch_max_hz = {}.",
                    (f * 1.2).round()
                ));
            }
        }
    }
    out
}

// ---------------------------------------------------------------- MagFit

pub struct MagFit {
    pub samples: usize,
    /// The earth field of the EKF in the units of the log (mGauss ArduPilot, Gauss PX4).
    pub earth: f64,
    pub unit: &'static str,
    /// The field that is left after the earth field, constant part (bias) for X, Y, Z.
    pub bias: [f64; 3],
    /// The part for each ampere (or each unit of throttle): the motor and power interference.
    pub per_unit: [f64; 3],
    /// "A" (current) or "throttle".
    pub interference: &'static str,
    /// RMS of the error before and after the fit.
    pub rms: (f64, f64),
    /// The field length over time: measured, measured with the fit, and the EKF earth field.
    pub length: [Series; 3],
    pub suggestions: Vec<String>,
}

/// The body field of earth field `e` (NED) at roll, pitch, yaw in degrees.
fn body_field([roll, pitch, yaw]: [f64; 3], e: [f64; 3]) -> [f64; 3] {
    let (sr, cr) = roll.to_radians().sin_cos();
    let (sp, cp) = pitch.to_radians().sin_cos();
    let (sy, cy) = yaw.to_radians().sin_cos();
    // Rows of the body-to-NED matrix; the body field is its transpose times `e`.
    let r = [
        [cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy],
        [cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy],
        [-sp, sr * cp, cr * cp],
    ];
    [0, 1, 2].map(|i| (0..3).map(|j| r[j][i] * e[j]).sum())
}

/// Fits a bias and a current (or throttle) part for each axis of compass 1: the field that the compass measures
/// minus the EKF earth field, turned into the body frame with the attitude. As ArduPilot MagFit does, this trusts
/// the attitude of the EKF.
pub fn magfit(log: &FlightLog, armed: &[(f64, f64)]) -> Option<MagFit> {
    let ap = log.format == Format::DataFlash;
    let (mag, att, earth, unit): ([Series; 3], [Series; 3], [f64; 3], &'static str) = if ap {
        let mag = ["MagX", "MagY", "MagZ"].map(|f| log.series("MAG", f));
        let att = ["Roll", "Pitch", "Yaw"].map(|f| log.series("ATT", f));
        let earth = ["MN", "ME", "MD"].map(|f| mean_in(log.series("XKF2", f), armed));
        (unwrap3(mag)?, unwrap3(att)?, unwrap3(earth)?, "mGauss")
    } else {
        let mag = [0, 1, 2].map(|i| log.series("vehicle_magnetometer", &format!("magnetometer_ga[{i}]")));
        let earth = [16, 17, 18].map(|i| mean_in(log.series("estimator_states", &format!("states[{i}]")), armed));
        (
            unwrap3(mag)?,
            euler(log, "vehicle_attitude", "q")?,
            unwrap3(earth)?,
            "Gauss",
        )
    };
    let e_len = earth.iter().map(|v| v * v).sum::<f64>().sqrt();
    if e_len <= 0.0 {
        return None;
    }
    let throttle_based = ap && log.param("COMPASS_MOTCT") == Some(1.0);
    let (c, interference) = if throttle_based {
        (log.series("CTUN", "ThO"), "throttle")
    } else if ap {
        (log.series("BAT", "Curr"), "A")
    } else {
        (log.series("battery_status", "current_a"), "A")
    };
    // At most 20000 samples: enough for the fit, fast for long logs.
    let step = (mag[0].t.len() / 20_000).max(1);
    let mut rows: Vec<(f64, [f64; 3], [f64; 3], f64)> = Vec::new();
    for i in (0..mag[0].t.len().min(mag[1].t.len()).min(mag[2].t.len())).step_by(step) {
        let t = mag[0].t[i];
        if !in_any(t, armed) {
            continue;
        }
        let (Some(r), Some(p), Some(y)) = (att[0].at(t), att[1].at(t), att[2].at(t)) else {
            continue;
        };
        let m = [mag[0].v[i], mag[1].v[i], mag[2].v[i]];
        let expected = body_field([r, p, y], earth);
        let ci = c.as_ref().and_then(|c| c.at(t)).unwrap_or(0.0);
        rows.push((t, m, [0, 1, 2].map(|a| m[a] - expected[a]), ci));
    }
    if rows.len() < 100 {
        return None;
    }
    let n = rows.len() as f64;
    let c_mean = rows.iter().map(|r| r.3).sum::<f64>() / n;
    let c_var = rows.iter().map(|r| (r.3 - c_mean).powi(2)).sum::<f64>() / n;
    let mut bias = [0.0; 3];
    let mut per_unit = [0.0; 3];
    for a in 0..3 {
        let e_mean = rows.iter().map(|r| r.2[a]).sum::<f64>() / n;
        // Least squares e = bias + k c; without a change of c, only the bias.
        let k = if c_var > 1e-6 {
            rows.iter().map(|r| (r.3 - c_mean) * (r.2[a] - e_mean)).sum::<f64>() / n / c_var
        } else {
            0.0
        };
        per_unit[a] = k;
        bias[a] = e_mean - k * c_mean;
    }
    let rms = |fit: bool| {
        (rows
            .iter()
            .map(|r| {
                (0..3)
                    .map(|a| {
                        let e = r.2[a] - if fit { bias[a] + per_unit[a] * r.3 } else { 0.0 };
                        e * e
                    })
                    .sum::<f64>()
            })
            .sum::<f64>()
            / n)
            .sqrt()
    };
    let mut length = [Series::default(), Series::default(), Series::default()];
    for r in &rows {
        let fixed: f64 = (0..3)
            .map(|a| (r.1[a] - bias[a] - per_unit[a] * r.3).powi(2))
            .sum::<f64>()
            .sqrt();
        for (s, v) in length
            .iter_mut()
            .zip([r.1.iter().map(|v| v * v).sum::<f64>().sqrt(), fixed, e_len])
        {
            s.t.push(r.0);
            s.v.push(v);
        }
    }
    let mut fit = MagFit {
        samples: rows.len(),
        earth: e_len,
        unit,
        bias,
        per_unit,
        interference,
        rms: (rms(false), rms(true)),
        length,
        suggestions: Vec::new(),
    };
    fit.suggestions = magfit_suggestions(log, &fit, c_var > 1e-6);
    Some(fit)
}

fn unwrap3<T>(a: [Option<T>; 3]) -> Option<[T; 3]> {
    let [a, b, c] = a;
    Some([a?, b?, c?])
}

fn mean_in(s: Option<Series>, armed: &[(f64, f64)]) -> Option<f64> {
    let s = s?;
    let v: Vec<f64> = (0..s.v.len())
        .filter(|&i| in_any(s.t[i], armed))
        .map(|i| s.v[i])
        .collect();
    (!v.is_empty()).then(|| v.iter().sum::<f64>() / v.len() as f64)
}

fn magfit_suggestions(log: &FlightLog, f: &MagFit, varied: bool) -> Vec<String> {
    let mut out = Vec::new();
    let worth = f.rms.0 - f.rms.1 > 0.05 * f.earth;
    if !worth {
        out.push(format!(
            "The fit makes the error only a little smaller ({:.3} to {:.3} {}). The compass calibration is good.",
            f.rms.0, f.rms.1, f.unit
        ));
        return out;
    }
    if log.format == Format::ULog {
        out.push(format!(
            "The compass has a bias of {:.3}, {:.3}, {:.3} Gauss (body X, Y, Z) after its calibration. Calibrate the \
             compass again, away from metal. PX4 cannot take this value directly: CAL_MAG0_xOFF is in the sensor \
             frame.",
            f.bias[0], f.bias[1], f.bias[2]
        ));
        return out;
    }
    let p = |n: &str| log.param(n).unwrap_or(0.0);
    let mut set: Vec<String> = ["X", "Y", "Z"]
        .iter()
        .enumerate()
        .map(|(a, x)| format!("COMPASS_OFS_{x} = {:.0}", p(&format!("COMPASS_OFS_{x}")) - f.bias[a]))
        .collect();
    let motct = p("COMPASS_MOTCT");
    if varied && f.per_unit.iter().any(|k| k.abs() > 0.5) {
        if motct == 0.0 {
            set.push("COMPASS_MOTCT = 2".into());
        }
        for (a, x) in ["X", "Y", "Z"].iter().enumerate() {
            set.push(format!(
                "COMPASS_MOT_{x} = {:.2}",
                p(&format!("COMPASS_MOT_{x}")) - f.per_unit[a]
            ));
        }
    }
    out.push(format!("Suggestion for compass 1: {}.", set.join(", ")));
    out.push(
        "Check the result in a second flight. A large change can also come from a compass orientation error \
         (COMPASS_ORIENT) or a magnet near the compass."
            .into(),
    );
    out
}

// ---------------------------------------------------------------- Summary

/// Rows for the summary table.
pub fn summary(log: &FlightLog, armed: &[(f64, f64)], plots: &[Plot], track: Option<&Track>) -> Vec<(String, String)> {
    let mut out: Vec<(String, String)> = Vec::new();
    let mut row = |k: &str, v: String| out.push((k.into(), v));
    for (key, label) in [
        ("firmware", "Firmware"),
        ("sys_name", "System"),
        ("ver_hw", "Hardware"),
        ("sys_mcu", "Processor"),
    ] {
        if let Some(v) = log.info.get(key) {
            row(label, v.clone());
        }
    }
    row("Log duration", clock(log.duration));
    if !armed.is_empty() {
        let t: f64 = armed.iter().map(|(a, b)| b - a).sum();
        let periods = match armed.len() {
            1 => String::new(),
            n => format!(" in {n} periods"),
        };
        row("Armed", format!("{}{periods}", clock(t)));
    }
    let line_max = |title: &str| {
        plots
            .iter()
            .find(|p| p.title == title)
            .and_then(|p| p.lines.first())
            .and_then(|l| Some((l.s.min()?, l.s.max()?)))
    };
    if let Some((lo, hi)) = line_max("Altitude") {
        row("Altitude", format!("{lo:.1} m to {hi:.1} m"));
    }
    if let Some((_, hi)) = line_max("Ground speed") {
        row("Highest ground speed", format!("{hi:.1} m/s"));
    }
    if let Some(t) = track {
        row("Distance flown (GPS)", format!("{:.0} m", t.length()));
        row("Farthest from the start", format!("{:.0} m", t.farthest()));
    }
    if let Some((lo, hi)) = line_max("Battery voltage") {
        row("Battery voltage", format!("{lo:.2} V to {hi:.2} V"));
    }
    if let Some((_, hi)) = line_max("Battery current") {
        row("Highest current", format!("{hi:.1} A"));
    }
    let used = match log.format {
        Format::DataFlash => log.series("BAT", "CurrTot"),
        Format::ULog => log.series("battery_status", "discharged_mah"),
        Format::Blackbox => None,
    };
    if let Some(used) = used.and_then(|s| s.max()).filter(|v| *v > 0.0) {
        row("Battery used", format!("{used:.0} mAh"));
    }
    if let Some(p) = plots.iter().find(|p| p.title == "Vibration") {
        let max = p.lines.iter().filter_map(|l| l.s.max()).fold(0.0, f64::max);
        let note = if max > 60.0 {
            " (too high: above 60 m/s² the position estimate fails)"
        } else if max > 30.0 {
            " (high: below 30 m/s² is good)"
        } else {
            ""
        };
        row("Highest vibration", format!("{max:.1} m/s²{note}"));
    }
    if let Some(clip) = log.series("VIBE", "Clip").and_then(|s| s.max()).filter(|c| *c > 0.0) {
        row("Accelerometer clipping", format!("{clip:.0} samples"));
    }
    if let Some((lo, _)) = line_max("GPS satellites") {
        row("Fewest GPS satellites", format!("{lo:.0}"));
    }
    let errors = log.texts.iter().filter(|t| t.severity <= 3).count();
    let warnings = log.texts.iter().filter(|t| t.severity == 4).count();
    row(
        "Messages",
        format!("{} ({errors} errors, {warnings} warnings)", log.texts.len()),
    );
    if log.damaged > 0 {
        row("Damaged records", format!("{} (skipped)", log.damaged));
    }
    out
}

pub fn clock(s: f64) -> String {
    let s = s.max(0.0).round() as u64;
    if s >= 3600 {
        format!("{}:{:02}:{:02}", s / 3600, s / 60 % 60, s % 60)
    } else {
        format!("{}:{:02}", s / 60, s % 60)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn welch_finds_a_sine() {
        let rate = 1000.0;
        let x: Vec<f64> = (0..8192)
            .map(|i| {
                5.0 * (2.0 * std::f64::consts::PI * 120.0 * i as f64 / rate).sin() + 0.01 * ((i * 7919) % 13) as f64
            })
            .collect();
        let blocks = vec![Block {
            rate,
            axes: [x.clone(), x.clone(), x],
        }];
        let (psd, segments) = welch(&blocks, 512);
        assert_eq!(segments, 31);
        let hz: Vec<f64> = (0..=256).map(|k| k as f64 * rate / 512.0).collect();
        let db: Vec<f64> = psd[0].iter().map(|v| 10.0 * v.log10()).collect();
        let p = peaks(&hz, &db);
        assert!((p[0].0 - 120.0).abs() < 2.0, "{p:?}");
        // Parseval: the power of a sine of amplitude A is A²/2.
        let total: f64 = psd[0].iter().sum::<f64>() * rate / 512.0;
        assert!((total - 12.5).abs() < 0.5, "{total}");
    }

    #[test]
    fn gaps_split_blocks() {
        let t: Vec<f64> = (0..100)
            .map(|i| i as f64 * 0.01)
            .chain((0..100).map(|i| 5.0 + i as f64 * 0.01))
            .collect();
        let v = vec![0.0; 200];
        let mut b = Vec::new();
        blocks_of(&t, [&v, &v, &v], &mut b);
        assert_eq!(b.len(), 2);
        assert!((b[0].rate - 100.0).abs() < 1e-6);
    }

    #[test]
    fn body_field_follows_the_attitude() {
        let e = [200.0, 0.0, 400.0];
        let near = |a: [f64; 3], b: [f64; 3]| a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-9);
        assert!(near(body_field([0.0, 0.0, 0.0], e), e));
        // Nose east: north is on the left (body -Y).
        assert!(near(body_field([0.0, 0.0, 90.0], e), [0.0, -200.0, 400.0]));
        // Upside down (roll 180): down is body -Z.
        assert!(near(body_field([180.0, 0.0, 0.0], e), [200.0, 0.0, -400.0]));
    }

    #[test]
    fn armed_intervals_close_at_the_end() {
        let s = Series {
            t: vec![0.0, 1.0, 2.0, 3.0],
            v: vec![0.0, 1.0, 0.0, 1.0],
        };
        assert_eq!(intervals(&s, 10.0, |v| v == 1.0), vec![(1.0, 2.0), (3.0, 10.0)]);
    }
}
