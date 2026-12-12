//! Betaflight flight controllers on USB, over MSP.
//!
//! Autoconnect listens first on the USB port of a flight controller. When no MAVLink comes in, the manager asks the
//! port for MSP_API_VERSION. A Betaflight board then shows as a vehicle with [`Firmware::Betaflight`]: the board
//! thread polls its attitude, battery and armed state, and it runs the ESC pass-through on the same port.

use std::collections::BTreeMap;
use std::time::{Duration, Instant};

use mavlink::dialects::ardupilotmega::MavParamType;

use crate::comms::RawPort;
use crate::msp;
use crate::param_meta::{Meta, MetaMap};
use crate::params::Param;
use crate::vehicle::{Firmware, Vehicle};

/// The wait for a reply. Betaflight answers on USB in some milliseconds.
const REPLY_TIMEOUT: Duration = Duration::from_millis(500);
/// The time between two attitude requests. The battery and the status are read at each fifth.
pub const POLL: Duration = Duration::from_millis(100);
const SLOW_EVERY: u32 = 5;
/// The time without an answer after which the board is lost. After an ESC session, Betaflight 4.5 can take
/// 3 s before it reads its USB port again (DAKEFPVF722, 2026-12-08).
pub const LOST_AFTER: Duration = Duration::from_secs(6);
/// The extra time after a CLI session that can restart the board: Betaflight 4.5.2 answered MSP again 5 s after
/// `exit` (OMNIBUSF4SD, 2026-12-09).
pub const RESTART: Duration = Duration::from_secs(10);

#[derive(Debug, PartialEq)]
pub struct Board {
    /// MSP_FC_VARIANT: `BTFL` for Betaflight.
    pub variant: String,
    pub version: (u8, u8, u8),
    pub api: (u8, u8),
    pub board: msp::BoardInfo,
    /// The craft name of the pilot.
    pub name: String,
    /// The keys of the build options (MSP_BUILD_INFO, from API 1.46).
    pub options: Vec<u16>,
}

impl Board {
    pub fn is_betaflight(&self) -> bool {
        self.variant == "BTFL"
    }
}

/// Asks the port for MSP identification. An error when the port does not speak MSP.
pub fn identify(port: &mut RawPort) -> Result<Board, String> {
    port.clear();
    let mut ask = |cmd| msp::ask(port, cmd, &[], REPLY_TIMEOUT);
    let api = msp::api_version(&ask(msp::API_VERSION)?).ok_or("short MSP_API_VERSION")?;
    let variant = msp::fc_variant(&ask(msp::FC_VARIANT)?).ok_or("short MSP_FC_VARIANT")?;
    let version = msp::fc_version(&ask(msp::FC_VERSION)?).ok_or("short MSP_FC_VERSION")?;
    // ArduPilot answers the identification for its BLHeli pass-through, but not the rest.
    let board = ask(msp::BOARD_INFO)
        .ok()
        .and_then(|d| msp::board_info(&d))
        .unwrap_or_default();
    let name = ask(msp::NAME)
        .map(|d| String::from_utf8_lossy(&d).trim().to_string())
        .unwrap_or_default();
    let options = if api >= (1, 46) {
        ask(msp::BUILD_INFO).map(|d| msp::build_options(&d)).unwrap_or_default()
    } else {
        Vec::new()
    };
    Ok(Board {
        variant,
        version,
        api,
        board,
        name,
        options,
    })
}

/// Starts a calibration in the board: the accelerometer (Accel or Level, the board level and still) or the compass.
/// Returns the time that Betaflight takes, as the Betaflight configurator waits it. The board saves the result.
pub fn calibrate(port: &mut RawPort, sensor: crate::calibration::Sensor) -> Result<Duration, String> {
    use crate::calibration::Sensor;
    let (cmd, time) = match sensor {
        Sensor::Accel | Sensor::Level => (msp::ACC_CALIBRATION, Duration::from_secs(2)),
        Sensor::Compass => (msp::MAG_CALIBRATION, Duration::from_secs(30)),
        Sensor::Gyro | Sensor::Baro => return Err("Betaflight calibrates this sensor at each start.".into()),
    };
    msp::ask(port, cmd, &[], REPLY_TIMEOUT)?;
    Ok(time)
}

/// The prompt of the Betaflight CLI, after the output of each command.
const PROMPT: &[u8] = b"\r\n# ";
/// No more CLI text for this time after a prompt: the command has ended.
const CLI_QUIET: Duration = Duration::from_millis(100);

fn find(b: &[u8], what: &[u8]) -> Option<usize> {
    b.windows(what.len()).position(|w| w == what)
}

fn write(port: &mut RawPort, data: &[u8]) -> Result<(), String> {
    port.write(data).map_err(|e| format!("USB: {e}"))
}

/// Starts the CLI. MSP stops until the CLI ends with `exit` or `save`.
fn cli_enter(port: &mut RawPort) -> Result<(), String> {
    port.clear();
    write(port, b"#")?;
    // The text of an earlier `exit noreboot` can come late: its "# " is not the prompt.
    port.read(Duration::from_secs(2), |b| {
        let start = find(b, b"Entering CLI Mode")?;
        find(&b[start..], PROMPT).map(|i| ((), start + i + PROMPT.len()))
    })
    .ok_or_else(|| "The board did not start its CLI.".into())
}

/// Runs one CLI command. Returns its output without the echo of the command and without the prompt.
fn cli_run(port: &mut RawPort, line: &str, timeout: Duration) -> Result<String, String> {
    write(port, format!("{line}\r\n").as_bytes())?;
    let until = Instant::now() + timeout;
    let fail = || format!("The board did not answer the CLI command {line}.");
    // A comment line ("# profile 1") also starts with "\r\n# ": the prompt is the "\r\n# " after which no more
    // text comes.
    loop {
        let left = until.checked_duration_since(Instant::now()).ok_or_else(fail)?;
        port.read(left, |b| b.ends_with(PROMPT).then_some(((), 0)))
            .ok_or_else(fail)?;
        if port.quiet(CLI_QUIET) {
            break;
        }
    }
    let out = port
        .read(Duration::ZERO, |b| {
            b.ends_with(PROMPT).then(|| {
                (
                    String::from_utf8_lossy(&b[..b.len() - PROMPT.len()]).into_owned(),
                    b.len(),
                )
            })
        })
        .ok_or_else(|| format!("The board did not answer the CLI command {line}."))?;
    Ok(out
        .split_once("\r\n")
        .map_or(String::new(), |(_, rest)| rest.to_string()))
}

/// Leaves the CLI. Betaflight 4.5.4 and 2025.12 keep running; an older Betaflight does not know `noreboot` and
/// restarts.
fn cli_exit(port: &mut RawPort) {
    let _ = write(port, b"exit noreboot\r\n");
}

/// Reads all settings with the CLI command `get`. The numbers and the selection lists become parameters; their
/// ranges, values and defaults become the documentation. Text and array settings are not in the result.
pub fn read_settings(port: &mut RawPort) -> Result<(BTreeMap<String, Param>, MetaMap), String> {
    cli_enter(port)?;
    let all = read_all(port);
    cli_exit(port);
    all
}

/// In the CLI: the settings (`get`), the serial ports and the features.
fn read_all(port: &mut RawPort) -> Result<(BTreeMap<String, Param>, MetaMap), String> {
    let got = cli_run(port, "get", Duration::from_secs(10))?;
    let (mut params, mut docs) = parse_settings(&got);
    let mut run = |line| cli_run(port, line, Duration::from_secs(2));
    let (serial, available, enabled) = (run("serial")?, run("feature list")?, run("feature")?);
    let vtx = run("vtxtable")?;
    let (mixer, mixers) = (run("mixer")?, run("mixer list")?);
    let (more, more_docs) = command_settings(&serial, &available, &enabled);
    params.extend(more);
    docs.extend(more_docs);
    if let Some(meta) = mixer_setting(&mixers) {
        let current = mixer.lines().find_map(|l| l.trim().strip_prefix("Mixer: "));
        if let Some((value, _)) = meta.values.iter().find(|(_, n)| Some(n.as_str()) == current) {
            params.insert(
                "mixer".into(),
                Param {
                    value: *value,
                    ptype: MavParamType::MAV_PARAM_TYPE_INT32,
                },
            );
            docs.insert("mixer".into(), meta);
        }
    }
    let dump = cli_run(port, "dump all", Duration::from_secs(10))?;
    let (more, more_docs) = profile_settings(&dump, &docs);
    params.extend(more);
    docs.extend(more_docs);
    // A label in `values` would go into `set`, so the VTX table is the description of `vtx_band`.
    if let Some(meta) = docs.get_mut("vtx_band") {
        meta.description = vtx
            .lines()
            .filter(|l| l.starts_with("vtxtable "))
            .collect::<Vec<_>>()
            .join("\n");
    }
    Ok((params, docs))
}

/// The flash chip and the SD card of the board.
pub fn read_storage(port: &mut RawPort) -> Result<msp::Storage, String> {
    let t = Duration::from_millis(500);
    let flash = msp::ask(port, msp::DATAFLASH_SUMMARY, &[], t)?;
    let sd = msp::ask(port, msp::SDCARD_SUMMARY, &[], t)?;
    Ok(msp::Storage {
        flash: msp::dataflash_summary(&flash),
        sd: msp::sdcard_summary(&sd),
    })
}

/// Reads the first `used` bytes of the flash. `progress` gets the number of bytes read.
pub fn download_flash(port: &mut RawPort, used: u32, mut progress: impl FnMut(u32)) -> Result<Vec<u8>, String> {
    let mut data = Vec::with_capacity(used as usize);
    let mut tries = 0;
    while (data.len() as u32) < used {
        let address = data.len() as u32;
        let request = msp::dataflash_request(address, (used - address).min(4096) as u16);
        let reply = msp::ask_v2(port, msp::DATAFLASH_READ, &request, Duration::from_secs(1));
        match reply.as_deref().ok().and_then(msp::dataflash_data) {
            Some((at, chunk)) if at == address && !chunk.is_empty() => {
                data.extend_from_slice(chunk);
                progress(data.len() as u32);
                tries = 0;
            }
            _ if tries < 3 => tries += 1,
            _ => return Err(format!("The board sent no flash data at byte {address}.")),
        }
    }
    Ok(data)
}

/// Erases the flash, and waits until the flash is ready again (a large flash takes more than a minute).
pub fn erase_flash(port: &mut RawPort) -> Result<(), String> {
    msp::ask(port, msp::DATAFLASH_ERASE, &[], Duration::from_secs(1))?;
    let start = Instant::now();
    while start.elapsed() < Duration::from_secs(180) {
        std::thread::sleep(Duration::from_millis(500));
        let ready = msp::ask(port, msp::DATAFLASH_SUMMARY, &[], Duration::from_millis(500))
            .ok()
            .and_then(|d| msp::dataflash_summary(&d));
        if let Some((true, _, 0)) = ready {
            return Ok(());
        }
    }
    Err("The flash did not become ready after the erase.".into())
}

/// The VTX table of the board (CLI `vtxtable`): the bands with name, letter and the frequency of each channel
/// (MHz, 0 for a channel that is not in use), and the power levels with the label.
#[derive(Debug, Default, PartialEq)]
pub struct VtxTable {
    pub bands: Vec<(String, String, Vec<u16>)>,
    pub powers: Vec<String>,
}

pub fn parse_vtxtable(text: &str) -> VtxTable {
    let mut table = VtxTable::default();
    for line in text.lines() {
        let words: Vec<&str> = line.split_whitespace().collect();
        match words.as_slice() {
            ["vtxtable", "band", _, name, letter, _, freqs @ ..] => table.bands.push((
                (*name).into(),
                (*letter).into(),
                freqs.iter().map(|f| f.parse().unwrap_or(0)).collect(),
            )),
            ["vtxtable", "powerlabels", labels @ ..] => table.powers = labels.iter().map(|l| (*l).into()).collect(),
            _ => {}
        }
    }
    table
}

/// The outcome of a write: the errors of the board, and all settings as the board has them before the save.
pub type Written = (Vec<String>, Option<(BTreeMap<String, Param>, MetaMap)>);

/// Runs CLI commands (`set`, `feature`, `serial`), then saves with `save`. The board then restarts. A change of a
/// simplified tuning slider also applies the sliders to the PIDs and filters (CLI `simplified_tuning apply`). All
/// settings are read again before the save, so that the result shows what the board saves.
pub fn write_settings(port: &mut RawPort, commands: &[String]) -> Result<Written, String> {
    cli_enter(port)?;
    let mut errors = Vec::new();
    for line in commands {
        match cli_run(port, line, Duration::from_secs(2)) {
            Ok(out) if out.contains("###ERROR") => {
                let first = out.lines().next().unwrap_or_default().trim_matches('#');
                errors.push(format!("{line}: {first}"));
            }
            Ok(_) => {}
            Err(e) => {
                cli_exit(port);
                return Err(e);
            }
        }
    }
    if errors.len() == commands.len() {
        cli_exit(port);
        return Ok((errors, None));
    }
    if commands.iter().any(|c| c.starts_with("set simplified_")) {
        let out = cli_run(port, "simplified_tuning apply", Duration::from_secs(2));
        if !out.as_ref().is_ok_and(|o| o.contains("Applied")) {
            cli_exit(port);
            return Err(format!("The board did not apply the simplified tuning: {out:?}"));
        }
    }
    let settings = read_all(port).ok();
    write(port, b"save\r\n")?;
    // The board restarts at once after it wrote the flash, and its last text often does not come over USB (4.5.2,
    // OMNIBUSF4SD): a link that is closed after the save is a restart.
    let saved = port.read(Duration::from_secs(5), |b| {
        find(b, b"saving")
            .map(|_| Ok(()))
            .or_else(|| find(b, b"###ERROR").map(|i| Err(String::from_utf8_lossy(&b[i..]).trim().to_string())))
            .map(|r| (r, b.len()))
    });
    match saved {
        Some(Err(e)) => return Err(format!("The board did not save the settings: {e}")),
        None if port.write(b"").is_ok() => return Err("The board did not save the settings.".into()),
        _ => {}
    }
    Ok((errors, settings))
}

/// Parses the output of the CLI command `get`: for each setting, `name = value`, an optional `profile N` or
/// `rateprofile N`, `Allowed range: a - b` or `Allowed values: A, B`, and an optional `Default value: x`.
pub fn parse_settings(text: &str) -> (BTreeMap<String, Param>, MetaMap) {
    let (mut params, mut docs) = (BTreeMap::new(), MetaMap::new());
    for block in text.split("\r\n\r\n").flat_map(|b| b.split("\n\n")) {
        let mut lines = block.lines().map(str::trim).filter(|l| !l.is_empty());
        let Some((name, value)) = lines.next().and_then(|l| l.split_once(" = ")) else {
            continue;
        };
        let mut meta = Meta {
            group: name.split('_').next().unwrap_or(name).to_uppercase(),
            ..Default::default()
        };
        let (mut number, mut array, mut text) = (None, false, false);
        for line in lines {
            if let Some(range) = line.strip_prefix("Allowed range: ") {
                // The minimum can be negative: "-1000 - 1000".
                let range = range
                    .split_once(" - ")
                    .and_then(|(a, b)| Some((a.parse().ok()?, b.parse().ok()?)));
                meta.range = range;
                number = value.parse::<f64>().ok();
            } else if let Some(values) = line.strip_prefix("Allowed values: ") {
                meta.values = values
                    .split(", ")
                    .enumerate()
                    .map(|(i, v)| (i as f64, v.to_string()))
                    .collect();
                number = meta.values.iter().find(|(_, v)| v == value).map(|(i, _)| *i);
            } else if line.starts_with("Array length") {
                array = true;
            } else if line.starts_with("String length") {
                text = true;
                meta.description = line.to_string();
            } else if let Some(default) = line.strip_prefix("Default value: ") {
                meta.description = format!("Default: {default}");
            } else if let Some(n) = line.strip_prefix("profile ") {
                meta.group = format!("PID profile {n}");
            } else if let Some(n) = line.strip_prefix("rateprofile ") {
                meta.group = format!("Rate profile {n}");
            }
        }
        let ptype = MavParamType::MAV_PARAM_TYPE_INT32;
        if let Some(value) = number {
            params.insert(name.to_string(), Param { value, ptype });
            docs.insert(name.to_string(), meta);
        } else if array {
            // An array of numbers: one parameter for each element, `name[i]`.
            let values: Option<Vec<f64>> = value.split(',').map(|v| v.trim().parse().ok()).collect();
            for (i, value) in values.into_iter().flatten().enumerate() {
                params.insert(format!("{name}[{i}]"), Param { value, ptype });
                docs.insert(format!("{name}[{i}]"), meta.clone());
            }
        } else if text {
            // `-` is the empty text.
            let value = if value == "-" { "" } else { value };
            docs.insert(
                name.to_string(),
                Meta {
                    text: Some(value.into()),
                    ..meta
                },
            );
        }
    }
    (params, docs)
}

/// The CLI commands of a `diff all` backup that are not settings, in the order of the file: the mode and adjustment
/// ranges, the channel map, the LED strip, the VTX table, the receiver ranges, the beeper and the custom mixer.
const RESTORE: &[&str] = &[
    "aux",
    "adjrange",
    "map",
    "led",
    "color",
    "mode_color",
    "vtxtable",
    "vtx",
    "rxrange",
    "rxfail",
    "beeper",
    "beacon",
    "mmix",
    "smix",
    "servo",
];

/// The lines of a CLI file that restore more than the settings (`aux 0 0 0 1700 2100 0 0`).
pub fn other_lines(text: &str) -> Vec<String> {
    text.lines()
        .map(str::trim)
        .filter(|l| l.split_whitespace().next().is_some_and(|c| RESTORE.contains(&c)))
        .map(str::to_string)
        .collect()
}

/// The frame of the mixer (CLI `mixer`) as a selection list, from the output of `mixer list`.
fn mixer_setting(list: &str) -> Option<Meta> {
    let names = list.lines().find_map(|l| l.trim().strip_prefix("Available: "))?;
    Some(Meta {
        group: "MIXER".into(),
        description: "The frame (CLI `mixer`).".into(),
        values: names
            .split_whitespace()
            .enumerate()
            .map(|(i, n)| (i as f64, n.to_string()))
            .collect(),
        ..Default::default()
    })
}

/// The settings of the PID and rate profiles that are not in use, from the output of CLI `dump all`: `name@N` for
/// profile N. Also the profile selection, `pid_profile` and `rate_profile`, from the groups of the settings in use.
pub fn profile_settings(dump: &str, docs: &MetaMap) -> (BTreeMap<String, Param>, MetaMap) {
    let (mut params, mut more) = (BTreeMap::new(), MetaMap::new());
    let ptype = MavParamType::MAV_PARAM_TYPE_INT32;
    let (mut pids, mut rates) = (0, 0);
    for (name, value) in read_set_lines(dump, docs) {
        if let Some((base, n)) = name.split_once('@') {
            let Some(meta) = docs.get(base) else { continue };
            let (kind, count) = if meta.group.starts_with("PID") {
                ("PID", &mut pids)
            } else {
                ("Rate", &mut rates)
            };
            *count = (*count).max(n.parse::<u32>().unwrap_or(0) + 1);
            let group = format!("{kind} profile {n}");
            more.insert(name.clone(), Meta { group, ..meta.clone() });
            params.insert(name, Param { value, ptype });
        }
    }
    for (setting, kind, count) in [("pid_profile", "PID", pids), ("rate_profile", "Rate", rates)] {
        let prefix = format!("{kind} profile ");
        let active = docs
            .values()
            .find_map(|m| m.group.strip_prefix(&prefix)?.parse::<u32>().ok());
        if let Some(active) = active {
            let count = count.max(active + 1);
            params.insert(
                setting.into(),
                Param {
                    value: f64::from(active),
                    ptype,
                },
            );
            more.insert(
                setting.into(),
                Meta {
                    group: "PROFILE".into(),
                    description: format!(
                        "The {kind} profile in use (CLI `{}`).",
                        if kind == "PID" { "profile" } else { "rateprofile" }
                    ),
                    values: (0..count)
                        .map(|i| (f64::from(i), format!("{kind} profile {i}")))
                        .collect(),
                    ..Default::default()
                },
            );
        }
    }
    (params, more)
}

/// The functions of a serial port (io/serial.h): bit and name.
const PORT_FUNCTIONS: [(u32, &str); 17] = [
    (0, "MSP"),
    (1, "GPS"),
    (2, "FRSKY_HUB"),
    (3, "HOTT"),
    (4, "LTM"),
    (5, "SMARTPORT"),
    (6, "RX_SERIAL"),
    (7, "BLACKBOX"),
    (9, "MAVLINK"),
    (10, "ESC_SENSOR"),
    (11, "VTX_SMARTAUDIO"),
    (12, "IBUS"),
    (13, "VTX_TRAMP"),
    (14, "RCDEVICE"),
    (15, "LIDAR_TF"),
    (16, "FRSKY_OSD"),
    (17, "VTX_MSP"),
];

const BAUDS: [u32; 16] = [
    0, 9600, 19200, 38400, 57600, 115200, 230400, 250000, 400000, 460800, 500000, 921600, 1000000, 1500000, 2000000,
    2470000,
];

/// The fields of the CLI command `serial` after the port: the parameter name of each.
pub const PORT_FIELDS: [&str; 5] = ["functions", "msp_baud", "gps_baud", "telemetry_baud", "blackbox_baud"];

/// The name of a serial port identifier (io/serial.h).
pub fn port_name(id: u32) -> String {
    match id {
        0..=9 => format!("UART{}", id + 1),
        20 => "USB_VCP".into(),
        30..=39 => format!("SOFTSERIAL{}", id - 29),
        40.. => format!("LPUART{}", id - 39),
        _ => format!("PORT{id}"),
    }
}

fn port_id(name: &str) -> Option<u32> {
    let number = |prefix: &str| name.strip_prefix(prefix)?.parse::<u32>().ok();
    match name {
        "USB_VCP" => Some(20),
        _ => number("UART")
            .map(|n| n - 1)
            .or_else(|| number("SOFTSERIAL").map(|n| n + 29))
            .or_else(|| number("LPUART").map(|n| n + 39))
            .or_else(|| number("PORT")),
    }
}

/// The CLI lines `serial ...` and `feature ...` as parameters: `serial_<port>_<field>` and `feature_<NAME>` (1 on,
/// 0 off). Other lines are skipped.
pub fn command_values(text: &str) -> Vec<(String, f64)> {
    let mut out = Vec::new();
    for line in text.lines().map(str::trim) {
        let mut words = line.split_whitespace();
        match (words.next(), words.next()) {
            (Some("serial"), Some(id)) => {
                let numbers: Vec<f64> = words.filter_map(|w| w.parse().ok()).collect();
                // Betaflight 2026.6 and later name the port ("VCP", "UART1"); older versions give its number.
                let port = match id {
                    "VCP" => Some("USB_VCP".to_string()),
                    _ => id
                        .parse()
                        .ok()
                        .map(port_name)
                        .or_else(|| port_id(id).map(|_| id.to_string())),
                };
                if let (Some(port), [_, _, _, _, _]) = (port, numbers.as_slice()) {
                    for (field, value) in PORT_FIELDS.iter().zip(numbers) {
                        out.push((format!("serial_{port}_{field}"), value));
                    }
                }
            }
            (Some("feature"), Some(name)) => match name.strip_prefix('-') {
                Some(name) => out.push((format!("feature_{name}"), 0.0)),
                None => out.push((format!("feature_{name}"), 1.0)),
            },
            _ => {}
        }
    }
    out
}

/// The ports and features as parameters, from the output of the CLI commands `serial`, `feature list` and `feature`
/// (`Available: A B`, `Enabled: A`).
fn command_settings(serial: &str, available: &str, enabled: &str) -> (BTreeMap<String, Param>, MetaMap) {
    let (mut params, mut docs) = (BTreeMap::new(), MetaMap::new());
    let ptype = MavParamType::MAV_PARAM_TYPE_INT32;
    let bauds: Vec<(f64, String)> = BAUDS
        .iter()
        .map(|b| (f64::from(*b), if *b == 0 { "AUTO".into() } else { b.to_string() }))
        .collect();
    for (name, value) in command_values(serial) {
        let meta = if name.ends_with("_functions") {
            Meta {
                bits: PORT_FUNCTIONS.iter().map(|(b, n)| (*b, n.to_string())).collect(),
                range: Some((0.0, f64::from((1u32 << 18) - 1))),
                ..Default::default()
            }
        } else {
            Meta {
                values: bauds.clone(),
                ..Default::default()
            }
        };
        docs.insert(
            name.clone(),
            Meta {
                group: "SERIAL".into(),
                ..meta
            },
        );
        params.insert(name, Param { value, ptype });
    }
    // Before 2026.6, `feature list` gives only "Available:" (all features) and `feature` only "Enabled:". Since then
    // both give "Enabled:", "Available:" (the features that are off) and "Unavailable:".
    let names = |prefix: &str| -> Vec<&str> {
        [available, enabled]
            .iter()
            .flat_map(|t| t.lines())
            .filter_map(|l| l.trim().strip_prefix(prefix))
            .flat_map(str::split_whitespace)
            .collect()
    };
    let on = names("Enabled:");
    let mut all = names("Available:");
    all.extend(&on);
    all.sort_unstable();
    all.dedup();
    for name in all {
        let key = format!("feature_{name}");
        let value = if on.contains(&name) { 1.0 } else { 0.0 };
        let values = vec![(0.0, "OFF".into()), (1.0, "ON".into())];
        docs.insert(
            key.clone(),
            Meta {
                values,
                group: "FEATURE".into(),
                ..Default::default()
            },
        );
        params.insert(key, Param { value, ptype });
    }
    (params, docs)
}

/// The CLI commands for changes of parameters: `set` for a setting, `feature` for a feature and one `serial` for
/// each port, with the values of `current` for its fields that did not change.
pub fn commands(changes: &[(String, f64)], current: impl Fn(&str) -> Option<f64>, docs: &MetaMap) -> Vec<String> {
    let mut out = Vec::new();
    let mut ports = Vec::new();
    let mut arrays = Vec::new();
    // The settings of profiles that are not in use: the CLI command of the profile, then the `set` lines.
    let mut profiles: BTreeMap<(&str, &str), Vec<String>> = BTreeMap::new();
    let selected = |setting: &str| {
        changes
            .iter()
            .find(|(n, _)| n == setting)
            .map(|(_, v)| *v)
            .or_else(|| current(setting))
    };
    for (name, value) in changes {
        if name == "pid_profile" || name == "rate_profile" {
            continue;
        } else if name == "mixer" {
            // First: a new frame can change the motor count.
            out.insert(0, format!("mixer {}", setting_text(docs.get(name), *value)));
        } else if let Some((base, n)) = name.split_once('@') {
            let kind = match docs.get(name).or_else(|| docs.get(base)) {
                Some(m) if m.group.starts_with("PID") => "profile",
                _ => "rateprofile",
            };
            profiles
                .entry((kind, n))
                .or_default()
                .push(format!("set {base} = {}", setting_text(docs.get(name), *value)));
        } else if let Some((base, _)) = name.strip_suffix(']').and_then(|n| n.rsplit_once('[')) {
            if !arrays.contains(&base) {
                arrays.push(base);
            }
        } else if let Some(feature) = name.strip_prefix("feature_") {
            out.push(format!("feature {}{feature}", if *value == 0.0 { "-" } else { "" }));
        } else if let Some(rest) = name.strip_prefix("serial_") {
            let port = PORT_FIELDS.iter().find_map(|f| rest.strip_suffix(&format!("_{f}")));
            if let Some(port) = port.filter(|p| !ports.contains(p)) {
                ports.push(port);
            }
        } else {
            out.push(format!("set {name} = {}", setting_text(docs.get(name), *value)));
        }
    }
    for port in ports {
        let field = |f: &str| {
            let name = format!("serial_{port}_{f}");
            let value = changes
                .iter()
                .find(|(n, _)| *n == name)
                .map(|(_, v)| *v)
                .or_else(|| current(&name));
            value.map(|v| (v as u32).to_string())
        };
        let fields: Option<Vec<String>> = PORT_FIELDS.iter().map(|f| field(f)).collect();
        if let (Some(id), Some(fields)) = (port_id(port), fields) {
            out.push(format!("serial {id} {}", fields.join(" ")));
        }
    }
    for base in arrays {
        let value = |i: usize| {
            let name = format!("{base}[{i}]");
            changes
                .iter()
                .find(|(n, _)| *n == name)
                .map(|(_, v)| *v)
                .or_else(|| current(&name))
        };
        let values: Vec<String> = (0..)
            .map_while(value)
            .map(|v| format!("{}", v.round() as i64))
            .collect();
        out.push(format!("set {base} = {}", values.join(",")));
    }
    let touched: Vec<&str> = profiles.keys().map(|(k, _)| *k).collect();
    for ((kind, n), lines) in &profiles {
        out.push(format!("{kind} {n}"));
        out.extend(lines.iter().cloned());
    }
    // Back to the profile in use, or to a new selection.
    for (kind, setting) in [("profile", "pid_profile"), ("rateprofile", "rate_profile")] {
        let changed = changes.iter().any(|(n, _)| n == setting);
        if let Some(n) = selected(setting).filter(|_| changed || touched.contains(&kind)) {
            out.push(format!("{kind} {}", n as u32));
        }
    }
    out
}

/// The rate in deg/s at stick position `stick` (-1 to 1), as Betaflight calculates it for its rate types
/// (fc/rc.c). `rc_rate`, `rate` and `expo` are the CLI values of the axis. None for an unknown rate type.
pub fn setpoint(kind: &str, rc_rate: f32, rate: f32, expo: f32, quick_rc_expo: bool, stick: f32) -> Option<f32> {
    let (x, abs) = (stick, stick.abs());
    let expo = expo / 100.0;
    let value = match kind {
        "BETAFLIGHT" => {
            let x = x * abs.powi(3) * expo + x * (1.0 - expo);
            let mut rc = rc_rate / 100.0;
            if rc > 2.0 {
                rc += 14.54 * (rc - 2.0);
            }
            let angle = 200.0 * rc * x;
            if rate > 0.0 {
                angle / (1.0 - abs * rate / 100.0).clamp(0.01, 1.0)
            } else {
                angle
            }
        }
        "RACEFLIGHT" => {
            let x = (1.0 + expo * (x * x - 1.0)) * x;
            10.0 * rc_rate * x * (1.0 + abs * rate / 100.0)
        }
        "KISS" => {
            let factor = 1.0 / (1.0 - abs * rate / 100.0).clamp(0.01, 1.0);
            2000.0 * factor * (x.powi(3) * expo + x * (1.0 - expo)) * rc_rate / 1000.0
        }
        "ACTUAL" => {
            let curve = abs * (x.powi(5) * expo + x * (1.0 - expo));
            let center = rc_rate * 10.0;
            x * center + (rate * 10.0 - center).max(0.0) * curve
        }
        "QUICK" => {
            let rc = rc_rate * 2.0;
            let max = (rate * 10.0).max(rc);
            let factor = (max / rc - 1.0) / (max / rc);
            if quick_rc_expo {
                let curve = x.powi(3) * expo + x * (1.0 - expo);
                curve * rc / (1.0 - abs * factor).clamp(0.01, 1.0)
            } else {
                let curve = abs.powi(3) * expo + abs * (1.0 - expo);
                x * rc / (1.0 - curve * factor).clamp(0.01, 1.0)
            }
        }
        _ => return None,
    };
    Some(value.clamp(-1998.0, 1998.0))
}

/// The CLI text of a parameter value: the name of the value in a selection list, else the number.
pub fn setting_text(meta: Option<&Meta>, value: f64) -> String {
    meta.and_then(|m| m.values.iter().find(|(v, _)| *v == value))
        .map_or_else(|| format!("{}", value.round() as i64), |(_, name)| name.clone())
}

/// The `set` lines of a CLI file, such as a `diff all` backup, as parameter values: a value of a selection list
/// becomes its number. A setting of a PID or rate profile counts only in the section of the profile that was read
/// (`profile N`, `rateprofile N`).
pub fn read_set_lines(text: &str, docs: &MetaMap) -> Vec<(String, f64)> {
    let (mut pid, mut rate) = (None, None);
    // After "# restore original profile selection", `profile N` is the selection.
    let mut restore = false;
    let commands = command_values(text).into_iter().filter(|(n, _)| docs.contains_key(n));
    let mut out = Vec::new();
    for line in text.lines().map(str::trim) {
        if line.starts_with("# restore original") {
            restore = true;
        }
        let selection = |n: &str, setting: &str, out: &mut Vec<(String, f64)>| {
            if let (true, Ok(n)) = (restore, n.trim().parse::<f64>()) {
                out.push((setting.to_string(), n));
            }
        };
        if let Some(n) = line.strip_prefix("profile ") {
            selection(n, "pid_profile", &mut out);
            pid = Some(n.trim().to_string());
        } else if let Some(n) = line.strip_prefix("rateprofile ") {
            selection(n, "rate_profile", &mut out);
            rate = Some(n.trim().to_string());
        } else if !line.starts_with('#') {
            restore = false;
        }
        if let Some(frame) = line.strip_prefix("mixer ") {
            let value = docs
                .get("mixer")
                .and_then(|m| m.values.iter().find(|(_, n)| n.eq_ignore_ascii_case(frame.trim())));
            out.extend(value.map(|(v, _)| ("mixer".to_string(), *v)));
            continue;
        }
        let Some((name, value)) = line.strip_prefix("set ").and_then(|l| l.split_once('=')) else {
            continue;
        };
        let (name, value) = (name.trim(), value.trim());
        // A profile that is not in use gives `name@N`.
        let section = docs.get(name).and_then(|meta| {
            let n = if meta.group.starts_with("PID") {
                pid.as_ref()
            } else {
                rate.as_ref()
            }?;
            (meta.group.contains("profile") && !meta.group.ends_with(&format!(" {n}"))).then(|| format!("{name}@{n}"))
        });
        let name = section.unwrap_or_else(|| name.to_string());
        // An array gives its elements `name[i]`.
        if docs.contains_key(&format!("{name}[0]")) {
            for (i, v) in value.split(',').enumerate() {
                if let Ok(v) = v.trim().parse() {
                    out.push((format!("{name}[{i}]"), v));
                }
            }
            continue;
        }
        let Some(meta) = docs
            .get(&name)
            .or_else(|| docs.get(name.split('@').next().unwrap_or_default()))
        else {
            continue;
        };
        let number = if meta.values.is_empty() {
            value.parse().ok()
        } else {
            meta.values
                .iter()
                .find(|(_, v)| v.eq_ignore_ascii_case(value))
                .map(|v| v.0)
        };
        if let Some(number) = number {
            out.push((name, number));
        }
    }
    out.extend(commands);
    out
}

/// The settings as CLI `set` lines, for a file that the CLI can read back.
pub fn write_set_lines(params: &BTreeMap<String, Param>, docs: &MetaMap, saved: &str) -> String {
    let mut out = format!("# Betaflight settings saved by OxideGroundControl on {saved}\n");
    let all: Vec<(String, f64)> = params.iter().map(|(n, p)| (n.clone(), p.value)).collect();
    for line in commands(&all, |n| params.get(n).map(|p| p.value), docs) {
        out.push_str(&line);
        out.push('\n');
    }
    out
}

/// Saves the settings as the text of the CLI command `diff all`, then restarts the board into its ROM DFU bootloader
/// (CLI `bl`). The board must be disarmed. The text can go back into the CLI of the same firmware version.
pub fn diff_and_bootloader(port: &mut RawPort) -> Result<String, String> {
    cli_enter(port)?;
    write(port, b"diff all\r\n")?;
    const END: &[u8] = b"\r\nsave\r\n# ";
    let diff = port.read(Duration::from_secs(10), |b| {
        find(b, END).map(|i| {
            (
                String::from_utf8_lossy(&b[..i + END.len() - 2]).into_owned(),
                i + END.len(),
            )
        })
    });
    let Some(diff) = diff else {
        // Leaves the CLI without a save: the board restarts its firmware.
        let _ = write(port, b"exit\r\n");
        return Err("The board did not send its settings (CLI diff all). It restarts.".into());
    };
    write(port, b"bl\r\n")?;
    // Without the echo of the command.
    Ok(diff
        .split_once("\r\n")
        .map_or(diff.clone(), |(_, rest)| rest.to_string()))
}

/// The modes of the board and their activation ranges, and the channel map of the receiver.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Modes {
    /// The permanent ID and the name of each mode, in the order of the mode bits of MSP_STATUS.
    pub boxes: Vec<(u8, String)>,
    /// All range slots of the board, used or not.
    pub ranges: Vec<msp::ModeRange>,
    /// MSP_RX_MAP: the receiver channel (from 0) of roll, pitch, yaw, throttle and the AUX channels.
    pub rx_map: Vec<u8>,
    /// All adjustment range slots of the board, used or not.
    pub adjustments: Vec<msp::Adjustment>,
}

/// Reads the modes, their ranges and the channel map with MSP.
pub fn read_modes(port: &mut RawPort) -> Result<Modes, String> {
    // The names of 32 modes need more than the 255 bytes of an MSP version 1 frame.
    let mut ask = |cmd, data: &[u8]| msp::ask_v2(port, cmd, data, REPLY_TIMEOUT);
    let (mut names, mut ids) = (Vec::new(), Vec::new());
    // The boxes come in pages of 32.
    for page in 0..4u8 {
        let n = msp::box_names(&ask(msp::BOXNAMES, &[page])?);
        ids.extend(ask(msp::BOXIDS, &[page])?);
        let full = n.len() == 32;
        names.extend(n);
        if !full {
            break;
        }
    }
    if ids.len() != names.len() {
        return Err(format!("{} mode names, but {} mode IDs", names.len(), ids.len()));
    }
    let mut ranges = msp::mode_ranges(&ask(msp::MODE_RANGES, &[])?);
    // Betaflight 4.2 and later: the logic and the linked modes.
    if let Ok(extra) = ask(msp::MODE_RANGES_EXTRA, &[]) {
        msp::mode_ranges_extra(&extra, &mut ranges);
    }
    Ok(Modes {
        boxes: ids.into_iter().zip(names).collect(),
        ranges,
        rx_map: ask(msp::RX_MAP, &[])?,
        adjustments: msp::adjustment_ranges(&ask(msp::ADJUSTMENT_RANGES, &[])?),
    })
}

/// Writes changed mode and adjustment range slots and a new channel map, saves them (MSP_EEPROM_WRITE) and reads
/// all back. No restart.
pub fn write_modes(
    port: &mut RawPort,
    ranges: &[(u8, msp::ModeRange)],
    adjustments: &[(u8, msp::Adjustment)],
    rx_map: Option<&[u8]>,
) -> Result<Modes, String> {
    for (index, range) in ranges {
        msp::ask(port, msp::SET_MODE_RANGE, &range.set(*index), REPLY_TIMEOUT)?;
    }
    for (index, adjustment) in adjustments {
        msp::ask(port, msp::SET_ADJUSTMENT_RANGE, &adjustment.set(*index), REPLY_TIMEOUT)?;
    }
    if let Some(map) = rx_map {
        msp::ask(port, msp::SET_RX_MAP, map, REPLY_TIMEOUT)?;
    }
    // The save takes some 100 ms on a F4.
    msp::ask(port, msp::EEPROM_WRITE, &[], Duration::from_secs(2))?;
    read_modes(port)
}

/// The vehicle as it shows before the first poll.
pub fn vehicle(board: &Board, now: Instant) -> Vehicle {
    let mut v = Vehicle {
        firmware: Firmware::Betaflight,
        version: Some(board.version),
        last_heartbeat: Some(now),
        build_options: board.options.clone(),
        ..Default::default()
    };
    let label = [&board.board.board, &board.board.target, &board.board.id]
        .into_iter()
        .find(|t| !t.is_empty())
        .cloned()
        .unwrap_or_default();
    v.board = Some((label.clone(), String::new()));
    v.log(
        mavlink::dialects::ardupilotmega::MavSeverity::MAV_SEVERITY_INFO,
        format!(
            "Betaflight {} on {label}{}",
            v.version_text().unwrap_or_default(),
            if board.name.is_empty() {
                String::new()
            } else {
                format!(", craft name {}", board.name)
            }
        ),
    );
    v
}

/// One poll of the board. The slow values are read only in some polls.
#[derive(Debug, Default, PartialEq)]
pub struct Sample {
    pub attitude: (f32, f32, f32),
    pub imu: Option<msp::Imu>,
    pub status: Option<msp::Status>,
    pub analog: Option<msp::Analog>,
    /// Altitude above the start point (m) and climb rate (m/s).
    pub altitude: Option<(f32, f32)>,
    pub gps: Option<msp::Gps>,
    /// The poll asked the rangefinder; None in it is no valid reading.
    pub rangefinder: Option<Option<f32>>,
    pub rc: Option<Vec<u16>>,
    pub motors: Option<Vec<u16>>,
}

/// The MAV_SYS_STATUS_SENSOR bit of each Betaflight sensor bit, for the sensor health of the vehicle.
const SENSOR_BITS: [(u16, u32); 6] = [
    (msp::SENSOR_GYRO, 1 << 0),
    (msp::SENSOR_ACC, 1 << 1),
    (msp::SENSOR_MAG, 1 << 2),
    (msp::SENSOR_BARO, 1 << 3),
    (msp::SENSOR_GPS, 1 << 5),
    (msp::SENSOR_RANGEFINDER, 1 << 8),
];

/// The arming flags (`armingDisableFlags_e` of fc/runtime_config.h) to bit 24, the same in 4.5 and 2025.12.
const ARMING_FLAGS: [&str; 25] = [
    "No gyro",
    "Failsafe",
    "No receiver signal",
    "Arm switch on since the last disarm",
    "Failsafe switch on",
    "Runaway takeoff protection",
    "Crash detected",
    "Throttle not low",
    "Not level",
    "Just started",
    "Prearm switch off",
    "Processor load too high",
    "Sensors calibrating",
    "CLI open",
    "OSD menu open",
    "BST",
    "Disabled over MSP",
    "Paralyze mode",
    "GPS Rescue: no GPS fix",
    "GPS Rescue switch on",
    "No DShot telemetry",
    "Restart required",
    "DShot bitbang error",
    "Accelerometer not calibrated",
    "Motor protocol not set",
];

/// The reasons of the arming flags. The last flag is always the arm switch; 2025.12 has three flags before it.
pub fn arming_problems(count: u8, flags: u32) -> Vec<String> {
    const LATER: [&str; 3] = ["Crash flip mode on", "Altitude hold mode on", "Position hold mode on"];
    (0..u32::from(count).min(32))
        .filter(|bit| flags & (1 << bit) != 0)
        .map(|bit| match bit as usize {
            b if b + 1 == usize::from(count) => "Arm switch on: switch it off first".to_string(),
            b if b < ARMING_FLAGS.len() => ARMING_FLAGS[b].to_string(),
            b => LATER
                .get(b - ARMING_FLAGS.len())
                .map_or(format!("Flag {b}"), |n| n.to_string()),
        })
        .collect()
}

impl Sample {
    pub fn apply(&self, v: &mut Vehicle, now: Instant) {
        use mavlink::dialects::ardupilotmega::GpsFixType;
        (v.roll_deg, v.pitch_deg, v.heading_deg) = self.attitude;
        v.attitude_at = Some(now);
        if self.imu.is_some() {
            v.imu = self.imu;
        }
        if let Some(s) = &self.status {
            v.armed = s.armed;
            v.betaflight_modes_on = s.modes;
            v.betaflight_arming = s.arming.map(|(count, flags)| arming_problems(count, flags));
            v.cpu_load = s.cpu_load.map(f32::from);
            // Betaflight sends the sensors that it found and uses: present, enabled and healthy are the same.
            let bits = SENSOR_BITS
                .iter()
                .filter(|(bf, _)| s.sensors & bf != 0)
                .fold(0, |all, (_, mav)| all | mav);
            v.sensors = Some((bits, bits, bits));
        }
        if let Some(a) = &self.analog {
            v.battery_v = Some(a.volts);
            v.battery_a = Some(a.amps);
            v.battery_used_mah = Some(f32::from(a.used_mah));
        }
        if let Some((alt, climb)) = self.altitude {
            (v.alt_rel_m, v.climb_rate) = (alt, climb);
        }
        if let Some(g) = &self.gps {
            v.satellites = g.satellites;
            v.gps_fix = if g.fix {
                GpsFixType::GPS_FIX_TYPE_3D_FIX
            } else {
                GpsFixType::GPS_FIX_TYPE_NO_FIX
            };
            if g.fix {
                v.set_position((g.lat, g.lon));
                v.alt_amsl_m = g.alt_m;
                v.ground_speed = g.speed;
            }
        }
        if let Some(r) = self.rangefinder {
            v.rangefinder = r.map(|m| (m, now));
        }
        if let Some(rc) = &self.rc {
            v.rc.clone_from(rc);
        }
        if let Some(m) = &self.motors {
            v.betaflight_motors.clone_from(m);
        }
        v.last_heartbeat = Some(now);
    }
}

/// Polls the board. `round` counts the polls: the attitude, the IMU and the RC channels each time, the rest at each
/// fifth.
pub fn poll(port: &mut RawPort, round: u32) -> Result<Sample, String> {
    let mut ask = |cmd| msp::ask(port, cmd, &[], REPLY_TIMEOUT);
    let attitude = msp::attitude(&ask(msp::ATTITUDE)?).ok_or("short MSP_ATTITUDE")?;
    let mut sample = Sample {
        attitude,
        imu: ask(msp::RAW_IMU).ok().and_then(|d| msp::raw_imu(&d)),
        ..Default::default()
    };
    if round.is_multiple_of(SLOW_EVERY) {
        sample.status = ask(msp::STATUS).ok().and_then(|d| msp::status(&d));
        sample.analog = ask(msp::ANALOG).ok().and_then(|d| msp::analog(&d));
        let sensors = sample.status.as_ref().map_or(0, |s| s.sensors);
        if sensors & msp::SENSOR_BARO != 0 || sensors & msp::SENSOR_GPS != 0 {
            sample.altitude = ask(msp::ALTITUDE).ok().and_then(|d| msp::altitude(&d));
        }
        if sensors & msp::SENSOR_GPS != 0 {
            sample.gps = ask(msp::RAW_GPS).ok().and_then(|d| msp::raw_gps(&d));
        }
        if sensors & msp::SENSOR_RANGEFINDER != 0 {
            sample.rangefinder = ask(msp::SONAR_ALTITUDE).ok().map(|d| msp::rangefinder(&d));
        }
    }
    // Each round: the Radio and Modes tabs show the sticks and switches live.
    sample.rc = ask(msp::RC).ok().map(|d| msp::rc(&d));
    if round.is_multiple_of(SLOW_EVERY) {
        sample.motors = ask(msp::MOTOR).ok().map(|d| msp::motors(&d));
    }
    Ok(sample)
}

#[cfg(test)]
pub mod tests {
    use super::*;

    #[cfg(unix)]
    #[test]
    fn blackbox_flash_on_fake_board() {
        with_fake_board(false, |mut port| {
            let storage = read_storage(&mut port).unwrap();
            assert_eq!(storage.flash, Some((true, 65_536, 10_000)));
            assert_eq!(storage.sd, Some((0, 0, 0)));
            let mut steps = Vec::new();
            let data = download_flash(&mut port, 10_000, |n| steps.push(n)).unwrap();
            assert_eq!(steps, [4096, 8192, 10_000]);
            assert!(data.iter().enumerate().all(|(i, b)| *b == (i % 251) as u8));
            erase_flash(&mut port).unwrap();
            assert_eq!(read_storage(&mut port).unwrap().flash, Some((true, 65_536, 0)));
        });
    }

    #[test]
    fn arming_flags() {
        // 4.5: 26 flags; no receiver signal and the arm switch.
        assert_eq!(
            arming_problems(26, (1 << 2) | (1 << 25)),
            ["No receiver signal", "Arm switch on: switch it off first"]
        );
        // 2025.12: 29 flags; bit 26 is the altitude hold mode.
        assert_eq!(arming_problems(29, 1 << 26), ["Altitude hold mode on"]);
        assert!(arming_problems(29, 0).is_empty());
    }

    #[test]
    fn other_lines_of_a_backup() {
        let diff = "# diff all\nset p_pitch = 50\naux 0 0 0 1700 2100 0 0\nfeature GPS\nmap AETR1234\n\
            led 0 0,0::C:0\nvtxtable bands 5\nsave\n";
        assert_eq!(
            other_lines(diff),
            [
                "aux 0 0 0 1700 2100 0 0",
                "map AETR1234",
                "led 0 0,0::C:0",
                "vtxtable bands 5"
            ]
        );
    }

    #[test]
    fn mixer_frame() {
        let mut docs = MetaMap::new();
        docs.insert(
            "mixer".into(),
            mixer_setting("mixer list\r\nAvailable: TRI QUADP QUADX\r\n").unwrap(),
        );
        assert_eq!(read_set_lines("mixer quadp\n", &docs), [("mixer".to_string(), 1.0)]);
        let changes = [("gyro_lpf1_type".to_string(), 1.0), ("mixer".to_string(), 2.0)];
        assert_eq!(
            commands(&changes, |_| None, &docs),
            ["mixer QUADX", "set gyro_lpf1_type = 1"]
        );
    }

    #[test]
    fn vtx_table() {
        let text = "vtxtable bands 2\r\nvtxtable channels 8\r\n\
            vtxtable band 1 BOSCAM_A A FACTORY 5865 5845 5825 5805 5785 5765 5745 5725\r\n\
            vtxtable band 2 RACEBAND R CUSTOM 5658 5695 5732 5769 5806 5843 0 0\r\n\
            vtxtable powerlevels 3\r\nvtxtable powervalues 14 20 26\r\nvtxtable powerlabels 25 100 400\r\n";
        let table = parse_vtxtable(text);
        assert_eq!(table.bands.len(), 2);
        assert_eq!(table.bands[1].0, "RACEBAND");
        assert_eq!(table.bands[1].1, "R");
        assert_eq!(table.bands[1].2[6], 0);
        assert_eq!(table.bands[0].2[0], 5865);
        assert_eq!(table.powers, ["25", "100", "400"]);
        assert_eq!(
            parse_vtxtable("vtxtable bands 0\r\nvtxtable powerlabels\r\n"),
            VtxTable::default()
        );
    }

    /// The CLI output of `get` (Betaflight 4.5.2, OMNIBUSF4SD), shortened.
    const GET: &str = "get\r\ngyro_lpf1_type = PT1\r\nAllowed values: PT1, BIQUAD, PT2, PT3\r\n\r\n\
        gyro_lpf1_static_hz = 250\r\nAllowed range: 0 - 1000\r\n\r\n\
        gyro_offset_yaw = -20\r\nAllowed range: -1000 - 1000\r\nDefault value: 0\r\n\r\n\
        acc_calibration = -7,62,414,1\r\nArray length: 4\r\nDefault value: 0,0,0,0\r\n\r\n\
        p_pitch = 47\r\nprofile 0\r\nAllowed range: 0 - 250\r\n\r\n\
        rateprofile_name = -\r\nrateprofile 0\r\nString length: 1 - 8\r\n\r\n\
        roll_rc_rate = 7\r\nrateprofile 0\r\nAllowed range: 1 - 255\r\n\r\n# ";

    /// A fake board on a pseudo-terminal. Dropping it stops the board.
    #[cfg(unix)]
    pub struct FakeBoard {
        /// The port to open, as a link would.
        pub port: String,
        /// Keeps the port open.
        _host: serialport::TTYPort,
        stop: std::sync::Arc<std::sync::atomic::AtomicBool>,
        thread: Option<std::thread::JoinHandle<()>>,
    }

    #[cfg(unix)]
    impl Drop for FakeBoard {
        fn drop(&mut self) {
            self.stop.store(true, std::sync::atomic::Ordering::Relaxed);
            if let Some(t) = self.thread.take() {
                let _ = t.join();
            }
        }
    }

    /// A Betaflight 4.5.1 board. It answers the MSP requests it knows and refuses the rest. With `ardupilot`, it
    /// answers as the BLHeli emulation of ArduPilot: variant ARDU, nothing after FC_VERSION.
    #[cfg(unix)]
    pub fn fake_board(ardupilot: bool) -> FakeBoard {
        use std::io::{Read, Write};

        use serialport::SerialPort;

        let (mut fc, host) = serialport::TTYPort::pair().unwrap();
        fc.set_timeout(Duration::from_millis(50)).unwrap();
        let stop = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
        let thread = std::thread::spawn({
            let stop = stop.clone();
            move || {
                let mut buf = Vec::new();
                let mut lpf_pt2 = false;
                let mut motor_out = [1000u16, 1000, 1000, 1000, 0, 0, 0, 0];
                // A 64 kB flash with 10000 bytes of log; byte i is i % 251.
                let mut flash_used = 10_000u32;
                while !stop.load(std::sync::atomic::Ordering::Relaxed) {
                    let mut chunk = [0u8; 256];
                    if let Ok(n) = fc.read(&mut chunk) {
                        buf.extend_from_slice(&chunk[..n]);
                    }
                    // The CLI, as far as Oxide uses it. A set of gyro_lpf1_type shows in the next get.
                    let get = if lpf_pt2 {
                        GET.replace("gyro_lpf1_type = PT1", "gyro_lpf1_type = PT2")
                    } else {
                        GET.into()
                    };
                    if buf.starts_with(b"set gyro_lpf1_type = PT2\r\n") {
                        lpf_pt2 = true;
                    }
                    for (cmd, answer) in [
                        (&b"#"[..], &b"\r\nEntering CLI Mode, type 'exit' to return, or 'help'\r\n\r\n# "[..]),
                        (b"diff all\r\n", b"diff all\r\n\r\n# version\r\n# Betaflight / STM32F7X2\r\n\r\nset gyro_lpf1_static_hz = 0\r\n\r\n# save configuration\r\nsave\r\n# "),
                        (b"bl\r\n", b"bl\r\n\r\nRebooting to bootloader"),
                        (b"get\r\n", get.as_bytes()),
                        (b"serial\r\n", b"serial\r\nserial 20 1 115200 57600 0 115200\r\nserial 1 64 115200 57600 0 115200\r\n# "),
                        (b"feature list\r\n", b"feature list\r\nAvailable: RX_PPM GPS TELEMETRY OSD\r\n# "),
                        (b"feature\r\n", b"feature\r\nEnabled: TELEMETRY OSD \r\n# "),
                        (
                            b"dump all\r\n",
                            b"dump all\r\n\r\n# profile 0\r\nprofile 0\r\nset p_pitch = 47\r\n\r\nprofile 1\r\n\r\n\
                              # profile 1\r\nset p_pitch = 52\r\n\r\n# restore original profile selection\r\nprofile 0\r\n\r\n\
                              rateprofile 0\r\nset roll_rc_rate = 7\r\n\r\nrateprofile 1\r\nset roll_rc_rate = 9\r\n\r\n\
                              # restore original rateprofile selection\r\nrateprofile 0\r\n\r\n# ",
                        ),
                        (b"mixer\r\n", b"mixer\r\nMixer: QUADX\r\n\r\n# "),
                        (b"mixer list\r\n", b"mixer list\r\nAvailable: TRI QUADP QUADX\r\n\r\n# "),
                        (b"vtxtable\r\n", b"vtxtable\r\nvtxtable bands 0\r\nvtxtable powerlabels\r\n# "),
                        (b"feature GPS\r\n", b"feature GPS\r\nEnabled GPS\r\n# "),
                        (b"serial 1 66 115200 57600 0 115200\r\n", b"serial 1 66 115200 57600 0 115200\r\n# "),
                        (b"set gyro_lpf1_type = PT2\r\n", b"set gyro_lpf1_type = PT2\r\ngyro_lpf1_type set to PT2\r\n# "),
                        (
                            b"set gyro_lpf1_static_hz = 2000\r\n",
                            b"set gyro_lpf1_static_hz = 2000\r\n###ERROR IN set: INVALID VALUE###\r\nAllowed range: 0 - 1000\r\n# ",
                        ),
                        (b"save\r\n", b"save\r\n\r\n# saving\r\n"),
                        (b"exit noreboot\r\n", b"exit noreboot\r\n\r\n# leaving CLI mode, no reboot\r\n"),
                    ] {
                        if buf.starts_with(cmd) {
                            buf.drain(..cmd.len());
                            // The real board sent a USB packet that ended in the "\r\n# " of a comment line.
                            let split = if cmd == b"dump all\r\n" { 14 } else { answer.len() };
                            let _ = fc.write_all(&answer[..split]);
                            if split < answer.len() {
                                let _ = fc.flush();
                                std::thread::sleep(Duration::from_millis(30));
                                let _ = fc.write_all(&answer[split..]);
                            }
                        }
                    }
                    while let Some(start) = buf.windows(3).position(|w| w == b"$M<" || w == b"$X<") {
                        let v2 = buf[start + 1] == b'X';
                        let header = if v2 { 8 } else { 5 };
                        if buf.len() < start + header {
                            break;
                        }
                        let (cmd, end) = if v2 {
                            let len = usize::from(u16::from_le_bytes([buf[start + 6], buf[start + 7]]));
                            (u16::from_le_bytes([buf[start + 4], buf[start + 5]]), start + 9 + len)
                        } else {
                            (u16::from(buf[start + 4]), start + 6 + usize::from(buf[start + 3]))
                        };
                        if buf.len() < end {
                            break;
                        }
                        let payload = buf[start + header..end - 1].to_vec();
                        buf.drain(..end);
                        let mut board = b"S7X2\0\0\x02\x37".to_vec();
                        board.push(9);
                        board.extend_from_slice(b"STM32F7X2");
                        board.push(13);
                        board.extend_from_slice(b"SPEEDYBEEF7V3");
                        let data: Option<Vec<u8>> = match cmd {
                            msp::API_VERSION => Some(vec![0, 1, 46]),
                            msp::FC_VARIANT if ardupilot => Some(b"ARDU".to_vec()),
                            msp::FC_VARIANT => Some(b"BTFL".to_vec()),
                            msp::FC_VERSION => Some(vec![4, 5, 1]),
                            _ if ardupilot => None,
                            msp::BOARD_INFO => Some(board),
                            msp::NAME => Some(b"Whoop".to_vec()),
                            msp::BUILD_INFO => Some(b"Aug 15 202500:39:14024f8e1\x01\x10\x27\x20".to_vec()),
                            msp::ATTITUDE => Some([-125i16, 300, 270].iter().flat_map(|v| v.to_le_bytes()).collect()),
                            // Disarmed; gyro, accelerometer, barometer and GPS; 41 % CPU load.
                            msp::STATUS => Some(vec![0x7d, 0, 0, 0, 0x2b, 0, 0, 0, 0, 0, 0, 41, 0]),
                            msp::RAW_IMU => Some(
                                [-1281i16, 60, 1628, -3, -56, 8, 0, 0, 0]
                                    .iter()
                                    .flat_map(|v| v.to_le_bytes())
                                    .collect(),
                            ),
                            msp::ALTITUDE => Some(vec![0xa7, 0, 0, 0, 0x32, 0]),
                            msp::RAW_GPS => {
                                let mut d = vec![2, 14];
                                d.extend(512_345_678i32.to_le_bytes());
                                d.extend(70_123_456i32.to_le_bytes());
                                d.extend([123, 0, 0xf4, 0x01, 0, 0]);
                                Some(d)
                            }
                            msp::ACC_CALIBRATION
                            | msp::MAG_CALIBRATION
                            | msp::SET_MODE_RANGE
                            | msp::SET_RX_MAP
                            | msp::SET_ADJUSTMENT_RANGE
                            | msp::EEPROM_WRITE => Some(Vec::new()),
                            msp::SET_MOTOR => {
                                for (m, v) in motor_out.iter_mut().zip(msp::motors(&payload)).take(4) {
                                    *m = v;
                                }
                                Some(Vec::new())
                            }
                            msp::DATAFLASH_SUMMARY => {
                                let mut d = vec![3];
                                for v in [16u32, 65_536, flash_used] {
                                    d.extend(v.to_le_bytes());
                                }
                                Some(d)
                            }
                            msp::DATAFLASH_READ => {
                                let address = u32::from_le_bytes([payload[0], payload[1], payload[2], payload[3]]);
                                let len = u16::from_le_bytes([payload[4], payload[5]]).min(4096);
                                let len = u32::from(len).min(65_536 - address) as u16;
                                let mut d = address.to_le_bytes().to_vec();
                                d.extend(len.to_le_bytes());
                                d.push(0);
                                d.extend((address..address + u32::from(len)).map(|i| (i % 251) as u8));
                                Some(d)
                            }
                            msp::DATAFLASH_ERASE => {
                                flash_used = 0;
                                Some(Vec::new())
                            }
                            msp::SDCARD_SUMMARY => Some(vec![1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]),
                            msp::MOTOR => Some(motor_out.iter().flat_map(|v| v.to_le_bytes()).collect()),
                            msp::BOXNAMES => Some(b"ARM;ANGLE;HORIZON;".to_vec()),
                            msp::BOXIDS => Some(vec![0, 1, 2]),
                            // ARM on AUX 1 high, ANGLE on AUX 2 low, one empty slot.
                            msp::MODE_RANGES => Some(vec![0, 0, 36, 48, 1, 1, 0, 12, 0, 0, 0, 0]),
                            // ANGLE with AND; two empty adjustment slots.
                            msp::MODE_RANGES_EXTRA => Some(vec![3, 0, 0, 0, 1, 1, 0, 0, 0, 0]),
                            msp::ADJUSTMENT_RANGES => Some(vec![0; 12]),
                            msp::RX_MAP => Some(vec![0, 1, 3, 2, 4, 5, 6, 7]),
                            msp::RC => Some(
                                [1500u16, 1500, 1500, 885]
                                    .iter()
                                    .flat_map(|v| v.to_le_bytes())
                                    .collect(),
                            ),
                            msp::ANALOG => Some(vec![168, 0xdc, 0x05, 0, 2, 0xd2, 0x04, 0x93, 0x06]),
                            _ => None,
                        };
                        let mut frame = match (v2, &data) {
                            (true, d) => msp::request_v2(cmd, d.as_deref().unwrap_or_default()),
                            (false, d) => msp::request_v1(cmd as u8, d.as_deref().unwrap_or_default()),
                        };
                        frame[2] = if data.is_some() { b'>' } else { b'!' };
                        let _ = fc.write_all(&frame);
                    }
                }
            }
        });
        FakeBoard {
            port: host.name().unwrap_or_default(),
            _host: host,
            stop,
            thread: Some(thread),
        }
    }

    #[cfg(unix)]
    fn with_fake_board<T>(ardupilot: bool, test: impl FnOnce(RawPort) -> T) -> T {
        use crate::comms::{LinkHandle, LinkKind, LinkState};

        let board = fake_board(ardupilot);
        let kind = LinkKind::Serial {
            port: board.port.clone(),
            baud: 115200,
        };
        let link = LinkHandle::spawn(1, kind, true, Box::new(|_, _| true));
        let until = Instant::now() + Duration::from_secs(3);
        while link.info.lock().unwrap().state != LinkState::Open {
            assert!(Instant::now() < until, "link did not open");
            std::thread::sleep(Duration::from_millis(20));
        }
        test(link.raw().unwrap())
    }

    #[cfg(unix)]
    #[test]
    fn identifies_and_polls_a_betaflight_board() {
        let (board, samples) = with_fake_board(false, |mut port| {
            let board = identify(&mut port).unwrap();
            (board, [poll(&mut port, 0).unwrap(), poll(&mut port, 1).unwrap()])
        });
        assert!(board.is_betaflight());
        assert_eq!(
            (board.version, board.api, board.name.as_str()),
            ((4, 5, 1), (1, 46), "Whoop")
        );
        assert_eq!(board.board.board, "SPEEDYBEEF7V3");
        assert_eq!(board.options, [0x1001, 0x2027]);

        let [first, second] = samples;
        assert_eq!(first.attitude, (-12.5, -30.0, 270.0));
        assert!(!first.status.as_ref().unwrap().armed);
        assert_eq!(first.analog.as_ref().unwrap().volts, 16.83);
        assert_eq!(
            (second.status, second.analog),
            (None, None),
            "status and battery at each fifth poll"
        );

        let now = Instant::now();
        let mut v = vehicle(&board, now);
        assert_eq!(v.firmware, Firmware::Betaflight);
        assert_eq!(v.board.as_ref().unwrap().0, "SPEEDYBEEF7V3");
        assert_eq!(v.version_text().as_deref(), Some("4.5.1"));
        v.version = Some((26, 6, 2));
        assert_eq!(
            v.release_version(),
            Some([2026, 6, 2]),
            "Betaflight sends 2026.6.2 as 26.6.2"
        );
        first.apply(&mut v, now);
        assert!(!v.armed && v.connected());
        assert_eq!((v.roll_deg, v.battery_v), (-12.5, Some(16.83)));
        assert_eq!(v.cpu_load, Some(41.0));
        assert_eq!(
            v.sensors,
            Some((0b10_1011, 0b10_1011, 0b10_1011)),
            "gyro, acc, baro, GPS"
        );
        assert_eq!(v.imu.unwrap().acc[2], 1628.0 / 2048.0);
        assert_eq!((v.alt_rel_m, v.climb_rate), (1.67, 0.5));
        assert_eq!((v.satellites, v.alt_amsl_m, v.ground_speed), (14, 123.0, 5.0));
        let (lat, lon) = v.position.unwrap();
        assert!((lat - 51.2345678).abs() < 1e-9 && (lon - 7.0123456).abs() < 1e-9);
        assert_eq!(v.trail.len(), 1);
        assert_eq!(v.rc, [1500, 1500, 1500, 885]);
        assert!(
            second.imu.is_some() && second.gps.is_none(),
            "the IMU each poll, the GPS at each fifth"
        );
    }

    #[cfg(unix)]
    #[test]
    fn starts_a_calibration() {
        use crate::calibration::Sensor;
        let times = with_fake_board(false, |mut port| {
            [Sensor::Level, Sensor::Compass, Sensor::Gyro].map(|s| calibrate(&mut port, s))
        });
        assert_eq!(times[0], Ok(Duration::from_secs(2)));
        assert_eq!(times[1], Ok(Duration::from_secs(30)));
        assert!(times[2].as_ref().is_err_and(|e| e.contains("at each start")));
    }

    #[cfg(unix)]
    #[test]
    fn parses_the_settings() {
        let (params, docs) = parse_settings(GET.split_once("\r\n").unwrap().1);
        let values: Vec<_> = params.iter().map(|(n, p)| (n.as_str(), p.value)).collect();
        assert_eq!(
            values,
            [
                ("acc_calibration[0]", -7.0),
                ("acc_calibration[1]", 62.0),
                ("acc_calibration[2]", 414.0),
                ("acc_calibration[3]", 1.0),
                ("gyro_lpf1_static_hz", 250.0),
                ("gyro_lpf1_type", 0.0),
                ("gyro_offset_yaw", -20.0),
                ("p_pitch", 47.0),
                ("roll_rc_rate", 7.0)
            ],
            "an array gives one parameter for each element; a text is no parameter"
        );
        assert_eq!(docs["rateprofile_name"].text.as_deref(), Some(""));
        assert_eq!(docs["gyro_offset_yaw"].range, Some((-1000.0, 1000.0)));
        assert_eq!(docs["gyro_offset_yaw"].description, "Default: 0");
        assert_eq!(docs["gyro_offset_yaw"].group, "GYRO");
        assert_eq!(docs["p_pitch"].group, "PID profile 0");
        assert_eq!(docs["roll_rc_rate"].group, "Rate profile 0");
        assert_eq!(setting_text(docs.get("gyro_lpf1_type"), 2.0), "PT2");
        assert_eq!(setting_text(docs.get("p_pitch"), 52.0), "52");
    }

    #[test]
    fn reads_a_settings_file() {
        let (params, docs) = parse_settings(GET.split_once("\r\n").unwrap().1);
        let file = write_set_lines(&params, &docs, "now");
        let mut read = read_set_lines(&file, &docs);
        read.sort_by(|a, b| a.0.cmp(&b.0));
        let all: Vec<_> = params.iter().map(|(n, p)| (n.clone(), p.value)).collect();
        assert_eq!(read, all);
        let diff = "# diff all\nset gyro_lpf1_type = pt3\nset name_of_nothing = 1\nprofile 1\nset p_pitch = 60\n\
            profile 0\nset p_pitch = 50\nrateprofile 2\nset roll_rc_rate = 9\n";
        let read = read_set_lines(diff, &docs);
        let expected = [
            ("gyro_lpf1_type", 3.0),
            ("p_pitch@1", 60.0),
            ("p_pitch", 50.0),
            ("roll_rc_rate@2", 9.0),
        ];
        assert_eq!(read, expected.map(|(n, v)| (n.to_string(), v)));

        // The profiles that are not in use, the selection and the arrays.
        let dump = "profile 0\nset p_pitch = 47\nprofile 1\nset p_pitch = 52\n# restore original profile selection\n\
            profile 0\n\nrateprofile 0\nset roll_rc_rate = 7\nrateprofile 1\nset roll_rc_rate = 9\n";
        let (more, more_docs) = profile_settings(dump, &docs);
        let values: Vec<_> = more.iter().map(|(n, p)| (n.as_str(), p.value)).collect();
        assert_eq!(
            values,
            [
                ("p_pitch@1", 52.0),
                ("pid_profile", 0.0),
                ("rate_profile", 0.0),
                ("roll_rc_rate@1", 9.0)
            ]
        );
        assert_eq!(more_docs["p_pitch@1"].group, "PID profile 1");
        assert_eq!(more_docs["pid_profile"].values.len(), 2);
        let mut all_docs = docs.clone();
        all_docs.extend(more_docs);
        let current = |n: &str| params.get(n).or_else(|| more.get(n)).map(|p| p.value);
        let changes = [
            ("p_pitch@1".to_string(), 55.0),
            ("acc_calibration[2]".to_string(), 400.0),
            ("p_pitch".to_string(), 48.0),
            ("pid_profile".to_string(), 1.0),
        ];
        assert_eq!(
            commands(&changes, current, &all_docs),
            [
                "set p_pitch = 48",
                "set acc_calibration = -7,62,400,1",
                "profile 1",
                "set p_pitch = 55",
                "profile 1"
            ]
        );
        let changes = [("roll_rc_rate@1".to_string(), 10.0)];
        assert_eq!(
            commands(&changes, current, &all_docs),
            ["rateprofile 1", "set roll_rc_rate = 10", "rateprofile 0"]
        );

        // The ports and features of a diff.
        let (ports, port_docs) = command_settings(
            "serial 20 1 115200 57600 0 115200",
            "Available: GPS OSD",
            "Enabled: OSD",
        );
        let file = write_set_lines(&ports, &port_docs, "now");
        assert!(
            file.contains("\nfeature -GPS\nfeature OSD\nserial 20 1 115200 57600 0 115200\n"),
            "{file}"
        );
        let diff = "feature GPS\nfeature -OSD\nfeature -NOT_THERE\nserial 20 1 115200 57600 0 230400\n";
        let read = read_set_lines(diff, &port_docs);
        assert!(read.contains(&("feature_GPS".into(), 1.0)) && read.contains(&("feature_OSD".into(), 0.0)));
        assert!(read.contains(&("serial_USB_VCP_blackbox_baud".into(), 230400.0)));
        assert_eq!(read.len(), 2 + 5);
        assert_eq!(port_id(&port_name(31)), Some(31));

        // Betaflight 2026.6.2 (OMNIBUSF4SD): port names, and the same three lists from both feature commands.
        let lists =
            "Enabled:  RX_SERIAL OSD AIRMODE\r\nAvailable:  GPS MOTOR_STOP\r\nUnavailable: RX_PPM SOFTSERIAL\r\n";
        let (ports, _) = command_settings(
            "serial VCP 1 115200 57600 0 115200\r\nserial UART1 64 115200 57600 0 115200\r\nserial UART6 0 115200 57600 0 115200\r\n",
            lists,
            lists,
        );
        let value = |name: &str| ports.get(name).map(|p| p.value);
        assert_eq!(value("serial_USB_VCP_functions"), Some(1.0));
        assert_eq!(value("serial_UART1_functions"), Some(64.0));
        assert_eq!(value("serial_UART6_msp_baud"), Some(115200.0));
        assert_eq!((value("feature_OSD"), value("feature_GPS")), (Some(1.0), Some(0.0)));
        assert_eq!(
            (value("feature_MOTOR_STOP"), value("feature_RX_PPM")),
            (Some(0.0), None)
        );
        assert_eq!(ports.keys().filter(|k| k.starts_with("feature_")).count(), 5);
        assert_eq!(port_id(&port_name(40)), Some(40));
    }

    #[test]
    fn calculates_the_rates() {
        let full = |kind, rc, rate, expo| setpoint(kind, rc, rate, expo, false, 1.0).unwrap().round();
        // The defaults of Betaflight 4.5 (ACTUAL 7, 67, 0) and the configurator's numbers for the old defaults.
        assert_eq!(full("ACTUAL", 7.0, 67.0, 0.0), 670.0);
        assert_eq!(setpoint("ACTUAL", 7.0, 67.0, 0.0, false, 0.5), Some(185.0));
        assert_eq!(full("BETAFLIGHT", 100.0, 70.0, 0.0), 667.0);
        assert_eq!(full("QUICK", 100.0, 67.0, 0.0), 670.0);
        assert_eq!(full("BETAFLIGHT", 255.0, 100.0, 0.0), 1998.0, "limited");
        assert_eq!(setpoint("ACTUAL", 7.0, 67.0, 50.0, false, -1.0), Some(-670.0), "odd");
        assert_eq!(setpoint("OTHER", 1.0, 1.0, 1.0, false, 1.0), None);
    }

    #[test]
    #[cfg(unix)]
    fn reads_and_writes_the_settings() {
        with_fake_board(false, |mut port| {
            let (params, docs) = read_settings(&mut port).unwrap();
            // The settings with the four array elements, two ports, four features, two settings of profile 1 and
            // the two profile selections, and the frame.
            assert_eq!(params.len(), 9 + 2 * 5 + 4 + 2 + 2 + 1);
            assert_eq!(params["serial_UART2_functions"].value, 64.0);
            assert_eq!((params["feature_GPS"].value, params["feature_OSD"].value), (0.0, 1.0));
            let changes = [
                ("gyro_lpf1_type", 2.0),
                ("gyro_lpf1_static_hz", 2000.0),
                ("feature_GPS", 1.0),
                ("serial_UART2_functions", 66.0),
            ]
            .map(|(n, v)| (n.to_string(), v));
            let lines = commands(&changes, |n| params.get(n).map(|p| p.value), &docs);
            assert_eq!(
                lines,
                [
                    "set gyro_lpf1_type = PT2",
                    "set gyro_lpf1_static_hz = 2000",
                    "feature GPS",
                    "serial 1 66 115200 57600 0 115200"
                ]
            );
            let (errors, settings) = write_settings(&mut port, &lines).unwrap();
            assert_eq!(errors, ["set gyro_lpf1_static_hz = 2000: ERROR IN set: INVALID VALUE"]);
            assert_eq!(
                settings.unwrap().0["gyro_lpf1_type"].value,
                2.0,
                "read again before the save"
            );
        });
    }

    #[test]
    #[cfg(unix)]
    fn reads_and_writes_the_modes() {
        with_fake_board(false, |mut port| {
            let modes = read_modes(&mut port).unwrap();
            assert_eq!(modes.boxes[1], (1, "ANGLE".to_string()));
            assert_eq!(modes.ranges.iter().filter(|r| r.used()).count(), 2);
            assert_eq!(modes.rx_map, [0, 1, 3, 2, 4, 5, 6, 7]);
            let off = msp::ModeRange::default();
            assert_eq!(write_modes(&mut port, &[(1, off)], &[], Some(&modes.rx_map)), Ok(modes));
        });
    }

    #[test]
    fn saves_the_settings_then_starts_the_bootloader() {
        let diff = with_fake_board(false, |mut port| diff_and_bootloader(&mut port)).unwrap();
        assert!(diff.starts_with("\r\n# version"), "{diff:?}");
        assert!(
            diff.ends_with("set gyro_lpf1_static_hz = 0\r\n\r\n# save configuration\r\nsave\r\n"),
            "{diff:?}"
        );
    }

    /// ArduPilot answers the identification for its BLHeli pass-through. It is not a Betaflight board.
    #[cfg(unix)]
    #[test]
    fn ardupilot_is_not_a_betaflight_board() {
        let board = with_fake_board(true, |mut port| identify(&mut port).unwrap());
        assert!(!board.is_betaflight());
        assert_eq!(board.board, msp::BoardInfo::default());
    }
}

/// Checks on a real Betaflight board. They only read. Refer to testing/README.md.
#[cfg(test)]
#[cfg(unix)]
mod hardware {
    use super::*;
    use crate::comms::{LinkHandle, LinkKind, LinkState};

    fn open_link() -> LinkHandle {
        let kind = LinkKind::Serial {
            port: crate::esc::hardware::port(),
            baud: 115200,
        };
        let mut link = LinkHandle::spawn(1, kind, true, Box::new(|_, _| true));
        link.listen_first = true;
        let until = Instant::now() + Duration::from_secs(10);
        while link.info.lock().unwrap().state != LinkState::Open {
            assert!(Instant::now() < until, "the port does not open; is Oxide running?");
            std::thread::sleep(Duration::from_millis(50));
        }
        link
    }

    /// TODO.md 0: how long MSP needs after an ESC session, with the port kept open and with the port opened again
    /// (as a new process does). Only reads. OXIDE_CYCLES sessions each (default 5).
    #[test]
    #[ignore = "needs a Betaflight board on USB with powered ESCs"]
    fn msp_after_esc_sessions() {
        let cycles = std::env::var("OXIDE_CYCLES")
            .ok()
            .and_then(|c| c.parse().ok())
            .unwrap_or(5);
        for reopen in [false, true] {
            let mut link = open_link();
            for c in 0..cycles {
                if reopen && c > 0 {
                    drop(link);
                    link = open_link();
                }
                let mut port = link.raw().unwrap();
                let t = Instant::now();
                let mut errors: Vec<(String, usize)> = Vec::new();
                while t.elapsed() < Duration::from_secs(30) {
                    match msp::ask(&mut port, msp::API_VERSION, &[], Duration::from_millis(200)) {
                        Ok(_) => break,
                        Err(e) => match errors.iter_mut().find(|(k, _)| *k == e) {
                            Some((_, n)) => *n += 1,
                            None => errors.push((e, 1)),
                        },
                    }
                }
                eprintln!(
                    "reopen {reopen}, session {c}: MSP after {:.2} s {errors:?}",
                    t.elapsed().as_secs_f32()
                );
                let t = Instant::now();
                match crate::esc::Session::open(&mut port, Firmware::Betaflight, &|_| {}) {
                    Ok(mut s) => {
                        let read = s.read_all(|_| {}).iter().filter(|e| e.is_ok()).count();
                        eprintln!(
                            "  pass-through after {:.2} s, {read} ESCs read",
                            t.elapsed().as_secs_f32()
                        );
                    }
                    Err(e) => eprintln!("  pass-through failed after {:.2} s: {e}", t.elapsed().as_secs_f32()),
                }
            }
        }
    }

    /// Reads all settings with the CLI, then measures how soon MSP answers again on the same link. Betaflight before
    /// 4.5.4 restarts after the read.
    #[test]
    #[ignore = "needs a Betaflight board on USB"]
    fn read_all_settings() {
        let link = open_link();
        let mut port = link.raw().unwrap();
        let board = identify(&mut port).unwrap();
        let t = Instant::now();
        let (params, docs) = read_settings(&mut port).unwrap();
        eprintln!(
            "{board:?}\n{} settings in {:.2} s",
            params.len(),
            t.elapsed().as_secs_f32()
        );
        let lists = docs.values().filter(|m| !m.values.is_empty()).count();
        let profile = docs.values().filter(|m| m.group.contains("profile")).count();
        eprintln!("{lists} selection lists, {profile} profile settings");
        assert!(params.len() > 400);
        let t = Instant::now();
        while msp::ask(&mut port, msp::API_VERSION, &[], Duration::from_millis(200)).is_err() {
            assert!(t.elapsed() < Duration::from_secs(15), "no MSP after the read");
        }
        eprintln!("MSP again after {:.2} s", t.elapsed().as_secs_f32());
    }

    /// Waits until the board answers MSP again after a restart.
    fn wait_msp(port: &mut RawPort) {
        let t = Instant::now();
        while msp::ask(port, msp::API_VERSION, &[], Duration::from_millis(200)).is_err() {
            assert!(t.elapsed() < Duration::from_secs(15), "no MSP after the restart");
        }
        eprintln!("  MSP again after {:.2} s", t.elapsed().as_secs_f32());
    }

    /// Changes gyro_calib_duration by 5 and back, and adds a BEEPER range on AUX 4 and removes it. Each step is read
    /// back. Changes the board, then puts it back.
    #[test]
    #[ignore = "writes to a Betaflight board on USB: OXIDE_WRITE=settings"]
    fn write_setting_and_mode_and_back() {
        assert_eq!(
            std::env::var("OXIDE_WRITE").as_deref(),
            Ok("settings"),
            "set OXIDE_WRITE=settings"
        );
        const NAME: &str = "gyro_calib_duration";
        let link = open_link();
        let mut port = link.raw().unwrap();
        identify(&mut port).unwrap();
        let (params, _) = read_settings(&mut port).unwrap();
        wait_msp(&mut port);
        let old = params[NAME].value;
        for value in [old + 5.0, old] {
            let text = format!("{}", value as i64);
            let (errors, settings) = write_settings(&mut port, &[format!("set {NAME} = {text}")]).unwrap();
            eprintln!("set {NAME} = {text}: {errors:?}");
            assert!(errors.is_empty());
            assert_eq!(settings.unwrap().0[NAME].value, value);
            wait_msp(&mut port);
            let (params, _) = read_settings(&mut port).unwrap();
            wait_msp(&mut port);
            assert_eq!(params[NAME].value, value, "read back");
        }

        let modes = read_modes(&mut port).unwrap();
        let beeper = modes.boxes.iter().find(|(_, n)| n == "BEEPER").unwrap().0;
        let slot = modes.ranges.iter().position(|r| !r.used()).unwrap() as u8;
        let range = msp::ModeRange {
            id: beeper,
            aux: 3,
            start: 40,
            end: 48,
            ..Default::default()
        };
        let after = write_modes(&mut port, &[(slot, range)], &[], None).unwrap();
        eprintln!("slot {slot}: {:?}", after.ranges[usize::from(slot)]);
        assert_eq!(after.ranges[usize::from(slot)], range);
        let restored = write_modes(&mut port, &[(slot, modes.ranges[usize::from(slot)])], &[], None).unwrap();
        assert_eq!(restored, modes, "the modes as before");
        // After a restart, from the EEPROM.
        let _ = msp::ask(&mut port, 68, &[], REPLY_TIMEOUT);
        std::thread::sleep(Duration::from_secs(1));
        wait_msp(&mut port);
        assert_eq!(read_modes(&mut port).unwrap(), modes, "the saved modes after a restart");
    }

    /// Identifies the board, polls it for 2 s, and reads the ESCs through the pass-through.
    #[test]
    #[ignore = "needs a Betaflight board on USB"]
    fn betaflight_board() {
        let kind = LinkKind::Serial {
            port: crate::esc::hardware::port(),
            baud: 115200,
        };
        // A link that listens first never sends MAVLink to the board.
        let mut link = LinkHandle::spawn(1, kind, true, Box::new(|_, _| true));
        link.listen_first = true;
        let until = Instant::now() + Duration::from_secs(10);
        while link.info.lock().unwrap().state != LinkState::Open {
            assert!(Instant::now() < until, "the port does not open; is Oxide running?");
            std::thread::sleep(Duration::from_millis(50));
        }
        let mut port = link.raw().unwrap();
        let board = identify(&mut port).unwrap();
        eprintln!("{board:#?}");
        assert!(board.is_betaflight());
        for round in 0..20 {
            let sample = poll(&mut port, round).unwrap();
            if round % SLOW_EVERY == 0 {
                eprintln!("{sample:?}");
            }
            std::thread::sleep(POLL);
        }
        let t = Instant::now();
        let progress = |s: String| eprintln!("[{:5.1}s] {s}", t.elapsed().as_secs_f32());
        let escs = crate::esc::Session::open(&mut port, Firmware::Betaflight, &progress)
            .map(|mut s| s.read_all(progress))
            .unwrap();
        eprintln!("{} ESCs", escs.len());
        for (i, esc) in escs.iter().enumerate() {
            match esc {
                Ok(e) => eprintln!(
                    "ESC {}: {:?} {:04x} {:?} {:?}",
                    e.index + 1,
                    e.file_name,
                    e.signature,
                    crate::esc::family(&e.settings),
                    crate::esc::version_text(&e.settings)
                ),
                Err(e) => eprintln!("ESC {}: {e}", i + 1),
            }
        }
        // MSP answers again after the session.
        let t = Instant::now();
        let mut fails = 0;
        while let Err(e) = poll(&mut port, 0) {
            fails += 1;
            eprintln!("[{:5.2}s] {e}", t.elapsed().as_secs_f32());
            assert!(t.elapsed() < Duration::from_secs(10), "no MSP after the session");
        }
        eprintln!(
            "MSP again after {:.2} s, {fails} failed polls",
            t.elapsed().as_secs_f32()
        );
    }

    /// Saves the settings (CLI diff all), restarts the board into DFU, reads the start of the flash and the settings
    /// sector, then starts the firmware again. Erases and writes nothing. OXIDE_DFU=read cargo test
    /// betaflight::hardware::dfu_read_only -- --ignored --nocapture
    #[test]
    #[ignore]
    fn dfu_read_only() {
        assert_eq!(std::env::var("OXIDE_DFU").as_deref(), Ok("read"), "set OXIDE_DFU=read");
        let link = open_link();
        let mut port = link.raw().unwrap();
        let board = identify(&mut port).unwrap();
        println!(
            "{} {:?}, options {:x?}",
            board.board.board, board.version, board.options
        );
        let diff = diff_and_bootloader(&mut port).unwrap();
        println!(
            "diff all: {} lines, ends {:?}",
            diff.lines().count(),
            &diff[diff.len().saturating_sub(30)..]
        );
        drop(port);
        drop(link);
        let t = Instant::now();
        let mut dev = crate::dfu::Device::wait(t + Duration::from_secs(20))
            .expect("no DFU bootloader")
            .unwrap();
        let transfer = dev.transfer;
        println!(
            "DFU after {:.1} s, transfer {transfer}, pages:",
            t.elapsed().as_secs_f32()
        );
        for p in &dev.pages {
            println!("  {:#010x} {:6} writable {}", p.start, p.size, p.writable);
        }
        let start = crate::dfu::read(&mut dev, transfer, 0x0800_0000, 2048).unwrap();
        let sp = u32::from_le_bytes(start[..4].try_into().unwrap());
        let reset = u32::from_le_bytes(start[4..8].try_into().unwrap());
        println!("stack {sp:#010x}, reset {reset:#010x}");
        // F4 boards put the stack in CCM RAM (0x1000_0000), H7 boards can put it in AXI SRAM (0x2400_0000).
        assert!(matches!(sp >> 24, 0x10 | 0x20 | 0x24), "the stack is in RAM");
        assert_eq!(reset >> 24, 0x08, "the reset vector is in the flash");
        let settings = crate::dfu::read(&mut dev, transfer, 0x0800_4000, 0x4000).unwrap();
        println!(
            "settings sector: {} bytes not 0xff",
            settings.iter().filter(|b| **b != 0xff).count()
        );
        crate::dfu::leave(&mut dev, 0x0800_0000).unwrap();
        drop(dev);
        let t = Instant::now();
        while !crate::comms::scan_ports().iter().any(|p| p.flight_controller) {
            assert!(
                t.elapsed() < Duration::from_secs(20),
                "the board did not come back on USB"
            );
            std::thread::sleep(Duration::from_millis(200));
        }
        let link = open_link();
        let t = Instant::now();
        let board = loop {
            std::thread::sleep(Duration::from_millis(500));
            if let Some(mut port) = link.raw()
                && let Ok(b) = identify(&mut port)
            {
                break b;
            }
            assert!(
                t.elapsed() < Duration::from_secs(20),
                "the firmware did not start again"
            );
        };
        println!(
            "firmware again after {:.1} s: {:?}",
            t.elapsed().as_secs_f32(),
            board.version
        );
    }

    /// Flashes the newest Stable release with the build options of the board, as the Firmware tab does: the build
    /// server, the settings backup, DFU. WRITES THE FIRMWARE. OXIDE_DFU=flash cargo test
    /// betaflight::hardware::flash_stable -- --ignored --nocapture
    #[test]
    #[ignore]
    fn flash_stable() {
        use crate::firmware::{Betaflight, Stage};
        assert_eq!(
            std::env::var("OXIDE_DFU").as_deref(),
            Ok("flash"),
            "set OXIDE_DFU=flash"
        );
        let link = open_link();
        let mut port = link.raw().unwrap();
        let board = identify(&mut port).unwrap();
        println!(
            "before: {} {:?}, options {:x?}",
            board.board.board, board.version, board.options
        );
        let firmware = Betaflight::Build {
            target: board.board.board.clone(),
            channel: crate::releases::Channel::Stable,
            keys: board.options.clone(),
            release: None,
            options: None,
        };
        let reboot: crate::firmware::Reboot = Box::new(move || diff_and_bootloader(&mut port));
        let t = Instant::now();
        let last = std::sync::Mutex::new(String::new());
        let result = crate::firmware::run_betaflight(firmware, Some(reboot), &|stage: Stage| {
            let text = match &stage {
                Stage::Programming(f) => format!("Programming {}%", (f * 10.0) as u32 * 10),
                s => format!("{s:?}"),
            };
            let mut last = last.lock().unwrap();
            if *last != text {
                println!("[{:6.1}s] {text}", t.elapsed().as_secs_f32());
                *last = text;
            }
        });
        println!("result: {result:?}");
        drop(link);
        result.unwrap();
        let t = Instant::now();
        while !crate::comms::scan_ports().iter().any(|p| p.flight_controller) {
            assert!(
                t.elapsed() < Duration::from_secs(30),
                "the board did not come back on USB"
            );
            std::thread::sleep(Duration::from_millis(200));
        }
        let link = open_link();
        let t = Instant::now();
        let board = loop {
            std::thread::sleep(Duration::from_millis(500));
            if let Some(mut port) = link.raw()
                && let Ok(b) = identify(&mut port)
            {
                break b;
            }
            assert!(
                t.elapsed() < Duration::from_secs(30),
                "the new firmware does not answer MSP"
            );
        };
        println!(
            "after: {} {:?}, api {:?}, options {:x?}",
            board.board.board, board.version, board.api, board.options
        );
    }

    /// Calibrates the accelerometer: the board must be level and still. WRITES THE CALIBRATION. OXIDE_CAL=acc cargo
    /// test betaflight::hardware::calibrate_level -- --ignored --nocapture
    #[test]
    #[ignore]
    fn calibrate_level() {
        assert_eq!(std::env::var("OXIDE_CAL").as_deref(), Ok("acc"), "set OXIDE_CAL=acc");
        let link = open_link();
        let mut port = link.raw().unwrap();
        let board = identify(&mut port).unwrap();
        let attitude = |port: &mut RawPort| {
            let samples: Vec<Sample> = (0..5).map(|r| poll(port, r * SLOW_EVERY).unwrap()).collect();
            let s = samples.last().unwrap();
            (s.attitude, s.imu.map(|i| i.acc), s.status.as_ref().map(|s| s.armed))
        };
        println!("{} {:?}", board.board.board, board.version);
        let (before, acc, armed) = attitude(&mut port);
        println!("before: attitude {before:?}, acc {acc:?} g");
        assert_eq!(armed, Some(false), "the board must be disarmed");
        let time = calibrate(&mut port, crate::calibration::Sensor::Level).unwrap();
        std::thread::sleep(time + Duration::from_millis(500));
        let (after, acc, _) = attitude(&mut port);
        println!("after: attitude {after:?}, acc {acc:?} g");
    }
}
