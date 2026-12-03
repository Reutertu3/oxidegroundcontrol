//! ArduPilot parameter documentation: names, descriptions, units, ranges, value lists and bits. ArduPilot makes
//! it from its source (GPL v3) for each release. The app downloads it, as Mission Planner does, and keeps it in its
//! cache; it is not part of the app.

use std::collections::HashMap;
use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use std::time::{Duration, SystemTime};

use eframe::egui;
use mavlink::dialects::ardupilotmega::MavType;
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
}
