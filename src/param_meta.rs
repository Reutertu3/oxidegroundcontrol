//! Parameter documentation: names, descriptions, units, ranges, value lists and bits.
//!
//! ArduPilot makes it from its source (GPL v3) for each release. The app downloads it, as Mission Planner does, and
//! keeps it in its cache; it is not part of the app. PX4 keeps it on the vehicle (component metadata), and the app
//! reads it with MAVLink FTP, as QGroundControl does.

use std::collections::HashMap;
use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant, SystemTime};

use eframe::egui;
use mavlink::dialects::ardupilotmega::{MavMessage, MavType};
use serde::Deserialize;

use crate::ftp;
use crate::vehicle::Target;
use quick_xml::events::Event;
use quick_xml::{Reader, XmlVersion};

const SERVER: &str = "https://autotest.ardupilot.org/Parameters";
const USER_AGENT: &str = "OxideGroundControl/0.1";
/// The documentation of the development version changes; a released one does not.
const LATEST_MAX_AGE: Duration = Duration::from_secs(7 * 24 * 3600);

#[derive(Debug, Default, Clone, PartialEq)]
pub struct Meta {
    pub display_name: String,
    pub description: String,
    pub units: String,
    pub range: Option<(f64, f64)>,
    pub increment: Option<f64>,
    /// Values with a name, for a selection list.
    pub values: Vec<(f64, String)>,
    /// Bit number and name, for a bitmask.
    pub bits: Vec<(u32, String)>,
    pub reboot_required: bool,
    pub read_only: bool,
    /// The group of the parameter view. Only PX4 gives one.
    pub group: String,
    /// The value of a text setting of Betaflight, which is not a parameter.
    pub text: Option<String>,
}

pub type MetaMap = HashMap<String, Meta>;
pub type Shared = Arc<Mutex<State>>;

pub enum State {
    Loading,
    /// The documentation, and the release it is from (for example "Copter 4.7.1").
    Ready(Arc<MetaMap>, String),
    Failed(String),
}

/// The folder names on the server: of the released versions, and of the development version.
fn folders(mav_type: MavType) -> (&'static str, &'static str) {
    use MavType::*;
    match mav_type {
        MAV_TYPE_FIXED_WING
        | MAV_TYPE_VTOL_TAILSITTER_DUOROTOR
        | MAV_TYPE_VTOL_TAILSITTER_QUADROTOR
        | MAV_TYPE_VTOL_TILTROTOR
        | MAV_TYPE_VTOL_FIXEDROTOR
        | MAV_TYPE_VTOL_TAILSITTER
        | MAV_TYPE_VTOL_TILTWING => ("Plane", "ArduPlane"),
        MAV_TYPE_GROUND_ROVER | MAV_TYPE_SURFACE_BOAT => ("Rover", "Rover"),
        MAV_TYPE_SUBMARINE => ("Sub", "ArduSub"),
        MAV_TYPE_ANTENNA_TRACKER => ("Tracker", "AntennaTracker"),
        MAV_TYPE_AIRSHIP => ("Blimp", "Blimp"),
        _ => ("Copter", "ArduCopter"),
    }
}

/// Starts to get the documentation for an ArduPilot vehicle: from the cache, or else from the server. The
/// released version nearest below `version` is used; without one, the development version.
pub fn load(mav_type: MavType, version: Option<(u8, u8, u8)>, ctx: &egui::Context) -> Shared {
    let state = Arc::new(Mutex::new(State::Loading));
    let (out, ctx) = (state.clone(), ctx.clone());
    std::thread::spawn(move || {
        let result = fetch(folders(mav_type), version);
        *out.lock().unwrap() = match result {
            Ok((xml, release)) => State::Ready(Arc::new(parse(&xml)), release),
            Err(e) => State::Failed(e),
        };
        ctx.request_repaint_after(crate::FRAME);
    });
    state
}

fn fetch((released, latest): (&str, &str), version: Option<(u8, u8, u8)>) -> Result<(String, String), String> {
    let cache = crate::tiles::base_dir().map(|d| d.join("params"));
    let mut candidates: Vec<(String, String, PathBuf, bool)> = Vec::new();
    let file = |name: &str| cache.clone().unwrap_or_default().join(name);
    if let Some((major, minor, patch)) = version {
        for p in (0..=patch).rev() {
            let v = format!("{major}.{minor}.{p}");
            candidates.push((
                format!("{SERVER}/versioned/{released}/stable-{v}/apm.pdef.xml"),
                format!("{released} {v}"),
                file(&format!("{released}-{v}.xml")),
                false,
            ));
        }
    }
    candidates.push((
        format!("{SERVER}/{latest}/apm.pdef.xml"),
        format!("{released} (development version)"),
        file(&format!("{released}-latest.xml")),
        true,
    ));

    for (_, release, path, latest) in &candidates {
        let fresh = std::fs::metadata(path)
            .and_then(|m| m.modified())
            .is_ok_and(|t| !latest || SystemTime::now().duration_since(t).unwrap_or_default() < LATEST_MAX_AGE);
        if cache.is_some()
            && fresh
            && let Ok(xml) = std::fs::read_to_string(path)
        {
            return Ok((xml, release.clone()));
        }
    }
    let client = reqwest::blocking::Client::builder()
        .user_agent(USER_AGENT)
        .timeout(Duration::from_secs(60))
        .build()
        .map_err(|e| e.to_string())?;
    let mut last_error = String::new();
    for (url, release, path, _) in candidates {
        match client.get(&url).send().and_then(|r| r.error_for_status()) {
            Ok(response) => {
                let xml = response.text().map_err(|e| e.to_string())?;
                if cache.is_some() {
                    let _ = path.parent().map(std::fs::create_dir_all);
                    let _ = std::fs::write(&path, &xml);
                }
                return Ok((xml, release));
            }
            Err(e) => last_error = e.to_string(),
        }
    }
    Err(last_error)
}

/// Reads the `apm.pdef.xml` of ArduPilot. The names of the vehicle's own parameters have its name in front
/// ("ArduCopter:RTL_ALT_M"); the library parameters have none.
pub fn parse(xml: &str) -> MetaMap {
    let mut out = MetaMap::new();
    let mut reader = Reader::from_str(xml);
    let mut current: Option<(String, Meta)> = None;
    // The element whose text is read: a field name, or a value or bit code.
    let mut text_for: Option<(String, String)> = None;
    let mut text = String::new();
    loop {
        let event = match reader.read_event() {
            Ok(Event::Eof) | Err(_) => break,
            Ok(e) => e,
        };
        match event {
            Event::Start(e) | Event::Empty(e) => {
                let attr = |key: &str| {
                    e.try_get_attribute(key)
                        .ok()
                        .flatten()
                        .and_then(|a| a.normalized_value(XmlVersion::Implicit1_0).ok().map(|v| v.into_owned()))
                        .unwrap_or_default()
                };
                match e.name().as_ref() {
                    "param" => {
                        let name = attr("name");
                        let name = name.rsplit(':').next().unwrap_or_default().to_string();
                        let meta = Meta {
                            display_name: attr("humanName"),
                            description: attr("documentation"),
                            ..Default::default()
                        };
                        if let Some((done, meta)) = current.replace((name, meta)) {
                            out.insert(done, meta);
                        }
                    }
                    tag @ ("field" | "value" | "bit") => {
                        let key = if tag == "field" { attr("name") } else { attr("code") };
                        text_for = Some((tag.to_string(), key));
                        text.clear();
                    }
                    _ => {}
                }
            }
            Event::Text(t) => {
                if text_for.is_some() {
                    text.push_str(&t.xml10_content());
                }
            }
            Event::GeneralRef(r) => {
                if text_for.is_some() {
                    let c = r.resolve_char_ref().ok().flatten().or(match r.as_ref() {
                        "amp" => Some('&'),
                        "lt" => Some('<'),
                        "gt" => Some('>'),
                        "quot" => Some('"'),
                        "apos" => Some('\''),
                        _ => None,
                    });
                    text.extend(c);
                }
            }
            Event::End(e) => match e.name().as_ref() {
                "param" => {
                    if let Some((name, meta)) = current.take() {
                        out.insert(name, meta);
                    }
                }
                "field" | "value" | "bit" => {
                    if let (Some((tag, key)), Some((_, meta))) = (text_for.take(), current.as_mut()) {
                        apply(meta, &tag, &key, text.trim());
                    }
                }
                _ => {}
            },
            _ => {}
        }
    }
    for meta in out.values_mut() {
        meta.values.sort_by(|a, b| a.0.total_cmp(&b.0));
        meta.bits.sort_by_key(|b| b.0);
    }
    out
}

fn apply(meta: &mut Meta, tag: &str, key: &str, text: &str) {
    match (tag, key) {
        ("value", code) => {
            if let Ok(code) = code.parse() {
                meta.values.push((code, text.to_string()));
            }
        }
        ("bit", code) => {
            if let Ok(code) = code.parse() {
                meta.bits.push((code, text.to_string()));
            }
        }
        ("field", "Units") => meta.units = text.to_string(),
        ("field", "Range") => {
            let mut it = text.split_whitespace().filter_map(|v| v.parse::<f64>().ok());
            meta.range = it.next().zip(it.next());
        }
        ("field", "Increment") => meta.increment = text.parse().ok(),
        ("field", "RebootRequired") => meta.reboot_required = text.eq_ignore_ascii_case("true"),
        ("field", "ReadOnly") => meta.read_only = text.eq_ignore_ascii_case("true"),
        _ => {}
    }
}

/// A download in a thread: `None` while it runs.
type Pending = Arc<Mutex<Option<Result<Vec<u8>, String>>>>;

/// The PX4 parameter documentation, as the vehicle gives it.
#[derive(Default)]
pub enum Px4Docs {
    /// Not requested yet: the parameters load first.
    #[default]
    Idle,
    /// COMPONENT_METADATA is requested.
    Asked(Instant),
    /// The general metadata file, and then the parameter file, are read from the vehicle. The flag: the parameter
    /// file. The list: other addresses of the file, for when this read fails.
    Reading(ftp::Read, bool, Vec<String>),
    /// The same from a web server, in a thread: `None` while it runs.
    Downloading(Pending, bool, Vec<String>),
    Ready(Arc<MetaMap>),
    Failed(String),
}

const ASK_TIMEOUT: Duration = Duration::from_secs(3);
const COMP_METADATA_TYPE_PARAMETER: u64 = 1;

impl Px4Docs {
    /// Asks for the documentation, once.
    pub fn ask(&mut self, target: Target, now: Instant) -> Option<MavMessage> {
        if !matches!(self, Px4Docs::Idle) {
            return None;
        }
        *self = Px4Docs::Asked(now);
        Some(crate::manager::command(
            target,
            mavlink::dialects::ardupilotmega::MavCmd::MAV_CMD_REQUEST_MESSAGE,
            [397.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], // COMPONENT_METADATA
        ))
    }

    pub fn handle(&mut self, msg: &MavMessage, target: Target, now: Instant) -> Vec<MavMessage> {
        match (&mut *self, msg) {
            (Px4Docs::Asked(_), MavMessage::COMPONENT_METADATA(m)) => {
                let uri = String::from_utf8_lossy(m.uri.as_ref())
                    .trim_end_matches('\0')
                    .to_string();
                self.read(vec![uri], false, target, now)
            }
            (Px4Docs::Reading(read, params, rest), MavMessage::FILE_TRANSFER_PROTOCOL(_)) => {
                let (params, rest) = (*params, std::mem::take(rest));
                let (mut out, done) = read.handle(msg, now);
                match done {
                    Some(result) => out.extend(self.file(result, params, rest, target, now)),
                    None => self.keep_rest(rest),
                }
                out
            }
            _ => Vec::new(),
        }
    }

    pub fn tick(&mut self, target: Target, now: Instant) -> Vec<MavMessage> {
        match self {
            Px4Docs::Asked(at) if now - *at > ASK_TIMEOUT => {
                *self = Px4Docs::Failed("the vehicle sends no component metadata".into());
                Vec::new()
            }
            Px4Docs::Reading(read, params, rest) => {
                let (params, rest) = (*params, std::mem::take(rest));
                let (mut out, done) = read.tick(now);
                match done {
                    Some(result) => out.extend(self.file(result, params, rest, target, now)),
                    None => self.keep_rest(rest),
                }
                out
            }
            Px4Docs::Downloading(pending, params, rest) => {
                let Some(result) = pending.lock().ok().and_then(|mut r| r.take()) else {
                    return Vec::new();
                };
                let (params, rest) = (*params, std::mem::take(rest));
                self.file(result, params, rest, target, now)
            }
            _ => Vec::new(),
        }
    }

    /// Puts the other addresses back into the state after a step of the read.
    fn keep_rest(&mut self, rest: Vec<String>) {
        if let Px4Docs::Reading(_, _, r) | Px4Docs::Downloading(_, _, r) = self {
            *r = rest;
        }
    }

    /// Starts to read the first of `uris`: a file of the vehicle ("mftp://[;comp=1]path") or of a web server
    /// ("https://"). The others are for when this read fails.
    fn read(&mut self, mut uris: Vec<String>, params: bool, target: Target, now: Instant) -> Vec<MavMessage> {
        if uris.is_empty() {
            *self = Px4Docs::Failed("the vehicle has no parameter documentation".into());
            return Vec::new();
        }
        let uri = uris.remove(0);
        if let Some(path) = uri.strip_prefix("mftp://") {
            let path = match path.strip_prefix("[;comp=") {
                Some(rest) => rest.split_once(']').map_or(rest, |(_, p)| p),
                None => path,
            };
            let (read, first) = ftp::Read::start(path, target, now);
            *self = Px4Docs::Reading(read, params, uris);
            return vec![first];
        }
        if uri.starts_with("https://") || uri.starts_with("http://") {
            let pending: Pending = Arc::new(Mutex::new(None));
            let out = pending.clone();
            std::thread::spawn(move || {
                let result = download(&uri);
                if let Ok(mut out) = out.lock() {
                    *out = Some(result);
                }
            });
            *self = Px4Docs::Downloading(pending, params, uris);
            return Vec::new();
        }
        if uris.is_empty() {
            *self = Px4Docs::Failed(format!("unknown address: {uri}"));
            return Vec::new();
        }
        self.read(uris, params, target, now)
    }

    /// Handles a file that was read: the general metadata gives the parameter file, which gives the documentation.
    fn file(
        &mut self,
        result: Result<Vec<u8>, String>,
        params: bool,
        rest: Vec<String>,
        target: Target,
        now: Instant,
    ) -> Vec<MavMessage> {
        let json = match result.and_then(|data| unpack(&data)) {
            Ok(json) => json,
            Err(_) if !rest.is_empty() => return self.read(rest, params, target, now),
            Err(e) => {
                *self = Px4Docs::Failed(e);
                return Vec::new();
            }
        };
        if params {
            *self = match parse_px4(&json) {
                Ok(docs) => Px4Docs::Ready(Arc::new(docs)),
                Err(e) => Px4Docs::Failed(e),
            };
            return Vec::new();
        }
        self.read(parameter_uris(&json), true, target, now)
    }
}

/// A file of a web server, at most 16 MB.
fn download(url: &str) -> Result<Vec<u8>, String> {
    let response = reqwest::blocking::Client::builder()
        .user_agent(USER_AGENT)
        .timeout(Duration::from_secs(60))
        .build()
        .and_then(|c| c.get(url).send())
        .and_then(|r| r.error_for_status())
        .map_err(|e| format!("download of {url}: {e}"))?;
    let data = response.bytes().map_err(|e| format!("download of {url}: {e}"))?;
    if data.len() > 16 << 20 {
        return Err(format!("{url} is too large"));
    }
    Ok(data.to_vec())
}

/// The text of a file that can be compressed with xz.
fn unpack(data: &[u8]) -> Result<String, String> {
    if !data.starts_with(b"\xfd7zXZ\0") {
        return String::from_utf8(data.to_vec()).map_err(|e| e.to_string());
    }
    let mut out = Vec::new();
    lzma_rs::xz_decompress(&mut &data[..], &mut out).map_err(|e| format!("xz: {e}"))?;
    String::from_utf8(out).map_err(|e| e.to_string())
}

/// The addresses of the parameter documentation in the general metadata file (`component_general.json`): the files
/// on the vehicle first, then the files on a web server.
fn parameter_uris(json: &str) -> Vec<String> {
    let Ok(general) = serde_json::from_str::<serde_json::Value>(json) else {
        return Vec::new();
    };
    let Some(entry) = general
        .get("metadataTypes")
        .and_then(|t| t.as_array())
        .and_then(|types| {
            types
                .iter()
                .find(|t| t.get("type").and_then(|t| t.as_u64()) == Some(COMP_METADATA_TYPE_PARAMETER))
        })
    else {
        return Vec::new();
    };
    let mut uris: Vec<String> = [entry.get("uri"), entry.get("uriFallback")]
        .into_iter()
        .flatten()
        .filter_map(|u| u.as_str())
        .filter(|u| !u.is_empty())
        .map(str::to_string)
        .collect();
    uris.sort_by_key(|u| !u.starts_with("mftp://"));
    uris
}

/// Reads the parameter documentation of PX4 (`parameters.json`, the format of QGroundControl).
pub fn parse_px4(json: &str) -> Result<MetaMap, String> {
    #[derive(Deserialize)]
    struct File {
        parameters: Vec<Param>,
    }
    #[derive(Deserialize, Default)]
    #[serde(default, rename_all = "camelCase")]
    struct Param {
        name: String,
        short_desc: String,
        long_desc: String,
        units: String,
        min: Option<f64>,
        max: Option<f64>,
        increment: Option<f64>,
        reboot_required: bool,
        group: String,
        values: Vec<Value>,
        bitmask: Vec<Bit>,
    }
    #[derive(Deserialize, Default)]
    #[serde(default)]
    struct Value {
        value: f64,
        description: String,
    }
    #[derive(Deserialize, Default)]
    #[serde(default)]
    struct Bit {
        index: u32,
        description: String,
    }
    let file: File = serde_json::from_str(json).map_err(|e| format!("parameters.json: {e}"))?;
    Ok(file
        .parameters
        .into_iter()
        .map(|p| {
            let range = match (p.min, p.max) {
                (Some(lo), Some(hi)) => Some((lo, hi)),
                _ => None,
            };
            let meta = Meta {
                display_name: p.short_desc,
                description: p.long_desc,
                units: p.units,
                range,
                increment: p.increment,
                values: p.values.into_iter().map(|v| (v.value, v.description)).collect(),
                bits: p.bitmask.into_iter().map(|b| (b.index, b.description)).collect(),
                reboot_required: p.reboot_required,
                read_only: false,
                group: p.group,
                text: None,
            };
            (p.name, meta)
        })
        .collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_the_parameter_documentation() {
        let xml = r#"<?xml version="1.0" encoding="utf-8"?>
<paramfile><vehicles><parameters name="ArduCopter">
  <param humanName="Throttle filter cutoff" name="ArduCopter:PILOT_THR_FILT" documentation="Cutoff &quot;Hz&quot;" user="Advanced">
    <field name="Units">Hz</field>
    <field name="Range">0 10</field>
    <field name="Increment">0.5</field>
  </param>
  <param humanName="Eeprom format" name="ArduCopter:FORMAT_VERSION" documentation="Incremented" user="Advanced">
</param>
</parameters></vehicles><libraries><parameters name="SERIAL">
  <param humanName="Telem1 protocol" name="SERIAL1_PROTOCOL" documentation="Protocol" user="Standard">
    <values>
      <value code="2">MAVLink2</value>
      <value code="-1">None</value>
      <value code="5">GPS &amp; more</value>
    </values>
    <field name="RebootRequired">True</field>
  </param>
  <param humanName="Log bitmask" name="LOG_BITMASK" documentation="Bits" user="Standard">
    <bitmask><bit code="2">GPS</bit><bit code="0">Fast Attitude</bit></bitmask>
    <field name="ReadOnly">True</field>
  </param>
</parameters></libraries></paramfile>"#;
        let m = parse(xml);
        assert_eq!(m.len(), 4);
        let filt = &m["PILOT_THR_FILT"];
        assert_eq!(filt.display_name, "Throttle filter cutoff");
        assert_eq!(filt.description, "Cutoff \"Hz\"");
        assert_eq!(
            (filt.units.as_str(), filt.range, filt.increment),
            ("Hz", Some((0.0, 10.0)), Some(0.5))
        );
        assert_eq!(m["FORMAT_VERSION"].display_name, "Eeprom format");
        let serial = &m["SERIAL1_PROTOCOL"];
        assert!(serial.reboot_required);
        assert_eq!(
            serial.values,
            [
                (-1.0, "None".into()),
                (2.0, "MAVLink2".into()),
                (5.0, "GPS & more".into())
            ]
        );
        let log = &m["LOG_BITMASK"];
        assert_eq!(log.bits, [(0, "Fast Attitude".into()), (2, "GPS".into())]);
        assert!(log.read_only);
    }

    #[test]
    fn reads_the_px4_documentation() {
        let general = r#"{"version":1,"metadataTypes":[
            {"type":0,"uri":"mftp://etc/extras/component_general.json.xz"},
            {"type":1,"uri":"https://example.com/parameters.json.xz","uriFallback":"mftp://[;comp=1]etc/extras/parameters.json.xz"}]}"#;
        assert_eq!(
            parameter_uris(general),
            [
                "mftp://[;comp=1]etc/extras/parameters.json.xz",
                "https://example.com/parameters.json.xz"
            ]
        );
        let web_only = r#"{"metadataTypes":[{"type":1,"uri":"https://example.com/p.json.xz","uriFallback":""}]}"#;
        assert_eq!(parameter_uris(web_only), ["https://example.com/p.json.xz"]);
        assert!(parameter_uris("{").is_empty());
        let json = r#"{"version":1,"parameters":[
            {"name":"COM_RC_LOSS_T","type":"Float","default":0.5,"group":"Commander","shortDesc":"RC loss time",
             "longDesc":"Time after RC loss.","units":"s","min":0,"max":35,"increment":0.1,"decimalPlaces":1},
            {"name":"NAV_RCL_ACT","type":"Int32","group":"Commander","shortDesc":"RC loss action","rebootRequired":true,
             "values":[{"value":2,"description":"Return mode"},{"value":0,"description":"Disabled"}]},
            {"name":"SDLOG_PROFILE","type":"Int32","group":"SD Logging","shortDesc":"Logging topic profile",
             "bitmask":[{"index":0,"description":"Default set"},{"index":3,"description":"System identification"}]}]}"#;
        let m = parse_px4(json).unwrap_or_default();
        let rc = &m["COM_RC_LOSS_T"];
        assert_eq!((rc.display_name.as_str(), rc.units.as_str()), ("RC loss time", "s"));
        assert_eq!(
            (rc.range, rc.increment, rc.group.as_str()),
            (Some((0.0, 35.0)), Some(0.1), "Commander")
        );
        assert!(m["NAV_RCL_ACT"].reboot_required);
        assert_eq!(m["NAV_RCL_ACT"].values[0], (2.0, "Return mode".into()));
        assert_eq!(m["SDLOG_PROFILE"].bits[1], (3, "System identification".into()));
        assert!(parse_px4("{").is_err());

        let mut xz = Vec::new();
        lzma_rs::xz_compress(&mut json.as_bytes(), &mut xz).unwrap();
        assert_eq!(unpack(&xz).as_deref(), Ok(json));
        assert_eq!(unpack(b"{}").as_deref(), Ok("{}"));
    }

    #[test]
    fn px4_documentation_from_the_next_address_when_a_read_fails() {
        let target = Target {
            system: 1,
            component: 1,
        };
        let now = Instant::now();
        let mut docs = Px4Docs::Idle;
        // A failed read of the vehicle file goes on with the web address.
        let out = docs.file(
            Err("no file".into()),
            true,
            vec!["http://127.0.0.1:9/parameters.json".into()],
            target,
            now,
        );
        assert!(out.is_empty());
        assert!(matches!(docs, Px4Docs::Downloading(..)));
        for _ in 0..200 {
            docs.tick(target, now);
            if !matches!(docs, Px4Docs::Downloading(..)) {
                break;
            }
            std::thread::sleep(Duration::from_millis(50));
        }
        assert!(
            matches!(&docs, Px4Docs::Failed(e) if e.contains("127.0.0.1")),
            "the error of the last address"
        );

        let mut docs = Px4Docs::Idle;
        assert_eq!(docs.read(vec!["mftp://etc/p.json".into()], true, target, now).len(), 1);
        assert!(matches!(docs, Px4Docs::Reading(..)));
        docs.read(vec!["ftp://x".into()], true, target, now);
        assert!(matches!(&docs, Px4Docs::Failed(e) if e.contains("unknown address")));
    }
}
