//! Mission files: QGroundControl `.plan` (JSON) and `QGC WPL 110` `.waypoints` (Mission Planner).

use std::path::Path;

use mavlink::dialects::ardupilotmega::{MavCmd, MavFrame};
use num_traits::{FromPrimitive, ToPrimitive};
use serde_json::{Value, json};

use crate::mission::PlanItem;

pub struct Loaded {
    pub items: Vec<PlanItem>,
    /// Items this app cannot represent, such as survey patterns.
    pub skipped: usize,
}

fn nan_to_null(v: f32) -> Value {
    if v.is_finite() { json!(v) } else { Value::Null }
}

pub fn to_plan_json(items: &[PlanItem], home: Option<(f64, f64, f32)>, autopilot: u8, vehicle_type: u8) -> Value {
    let json_items: Vec<Value> = items
        .iter()
        .enumerate()
        .map(|(i, it)| {
            json!({
                "type": "SimpleItem",
                "autoContinue": true,
                "command": it.command.to_u32().unwrap_or(0),
                "doJumpId": i + 1,
                "frame": it.frame.to_u32().unwrap_or(3),
                "params": [
                    nan_to_null(it.params[0]), nan_to_null(it.params[1]), nan_to_null(it.params[2]), nan_to_null(it.params[3]),
                    it.lat, it.lon, it.alt,
                ],
                "Altitude": it.alt,
                "AltitudeMode": 1,
                "AMSLAltAboveTerrain": null,
            })
        })
        .collect();
    let (hlat, hlon, halt) = home.unwrap_or((0.0, 0.0, 0.0));
    json!({
        "fileType": "Plan",
        "groundStation": "OxideGroundControl",
        "version": 1,
        "geoFence": { "circles": [], "polygons": [], "version": 2 },
        "rallyPoints": { "points": [], "version": 2 },
        "mission": {
            "version": 2,
            "firmwareType": autopilot,
            "vehicleType": vehicle_type,
            "globalPlanAltitudeMode": 1,
            "cruiseSpeed": 15,
            "hoverSpeed": 5,
            "plannedHomePosition": [hlat, hlon, halt],
            "items": json_items,
        },
    })
}

fn from_plan_json(v: &Value) -> Result<Loaded, String> {
    if v["fileType"] != "Plan" {
        return Err("not a QGroundControl plan file".into());
    }
    let items = v["mission"]["items"].as_array().ok_or("plan has no mission items")?;
    let mut out = Loaded {
        items: Vec::new(),
        skipped: 0,
    };
    for item in items {
        if item["type"] != "SimpleItem" {
            out.skipped += 1;
            continue;
        }
        let params = item["params"].as_array().ok_or("item without params")?;
        let p = |i: usize| params.get(i).and_then(Value::as_f64);
        let command = item["command"].as_u64().and_then(MavCmd::from_u64);
        let frame = item["frame"].as_u64().and_then(MavFrame::from_u64);
        let (Some(command), Some(frame)) = (command, frame) else {
            out.skipped += 1;
            continue;
        };
        out.items.push(PlanItem {
            command,
            frame,
            params: [0, 1, 2, 3].map(|i| p(i).map_or(f32::NAN, |x| x as f32)),
            lat: p(4).unwrap_or(0.0),
            lon: p(5).unwrap_or(0.0),
            alt: p(6).unwrap_or(0.0) as f32,
        });
    }
    Ok(out)
}

pub fn to_waypoints(items: &[PlanItem], home: Option<(f64, f64, f32)>) -> String {
    let (hlat, hlon, halt) = home.unwrap_or((0.0, 0.0, 0.0));
    let mut s = format!("QGC WPL 110\n0\t1\t0\t16\t0\t0\t0\t0\t{hlat:.8}\t{hlon:.8}\t{halt:.2}\t1\n");
    for (i, it) in items.iter().enumerate() {
        let p = it.params.map(|x| if x.is_finite() { x } else { 0.0 });
        s += &format!(
            "{}\t0\t{}\t{}\t{}\t{}\t{}\t{}\t{:.8}\t{:.8}\t{:.2}\t1\n",
            i + 1,
            it.frame.to_u32().unwrap_or(3),
            it.command.to_u32().unwrap_or(16),
            p[0],
            p[1],
            p[2],
            p[3],
            it.lat,
            it.lon,
            it.alt
        );
    }
    s
}

fn from_waypoints(text: &str) -> Result<Loaded, String> {
    let mut lines = text.lines();
    if !lines.next().is_some_and(|h| h.starts_with("QGC WPL")) {
        return Err("not a waypoints file (missing QGC WPL header)".into());
    }
    let mut out = Loaded {
        items: Vec::new(),
        skipped: 0,
    };
    // The first row is the home position.
    for line in lines.skip(1).filter(|l| !l.trim().is_empty()) {
        let f: Vec<f64> = line.split('\t').map(|x| x.trim().parse().unwrap_or(f64::NAN)).collect();
        if f.len() < 12 {
            return Err(format!("malformed line: {line}"));
        }
        let (Some(frame), Some(command)) = (MavFrame::from_f64(f[2]), MavCmd::from_f64(f[3])) else {
            out.skipped += 1;
            continue;
        };
        out.items.push(PlanItem {
            command,
            frame,
            params: [f[4] as f32, f[5] as f32, f[6] as f32, f[7] as f32],
            lat: f[8],
            lon: f[9],
            alt: f[10] as f32,
        });
    }
    Ok(out)
}

pub fn load(path: &Path) -> Result<Loaded, String> {
    let text = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
    if text.trim_start().starts_with('{') {
        let v: Value = serde_json::from_str(&text).map_err(|e| e.to_string())?;
        from_plan_json(&v)
    } else {
        from_waypoints(&text)
    }
}

pub fn save(
    path: &Path,
    items: &[PlanItem],
    home: Option<(f64, f64, f32)>,
    autopilot: u8,
    vehicle_type: u8,
) -> Result<(), String> {
    let waypoints = path.extension().is_some_and(|e| e == "waypoints" || e == "txt");
    let text = if waypoints {
        to_waypoints(items, home)
    } else {
        serde_json::to_string_pretty(&to_plan_json(items, home, autopilot, vehicle_type)).map_err(|e| e.to_string())?
    };
    std::fs::write(path, text).map_err(|e| e.to_string())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample() -> Vec<PlanItem> {
        let mut takeoff = PlanItem::new(MavCmd::MAV_CMD_NAV_TAKEOFF, 47.1, 8.1, 20.0);
        takeoff.params[3] = f32::NAN;
        vec![takeoff, PlanItem::new(MavCmd::MAV_CMD_NAV_WAYPOINT, 47.2, 8.2, 30.0)]
    }

    #[test]
    fn plan_json_round_trips_and_keeps_nan_params() {
        let v = to_plan_json(&sample(), Some((47.0, 8.0, 400.0)), 12, 2);
        let loaded = from_plan_json(&v).unwrap();
        assert_eq!(loaded.items.len(), 2);
        assert!(loaded.items[0].params[3].is_nan());
        assert_eq!(loaded.items[1].command, MavCmd::MAV_CMD_NAV_WAYPOINT);
        assert!((loaded.items[1].lat - 47.2).abs() < 1e-9);
    }

    #[test]
    fn reads_qgc_survey_plans_skipping_complex_items() {
        let v = json!({"fileType": "Plan", "mission": {"items": [
            {"type": "SimpleItem", "command": 22, "frame": 3, "params": [0, 0, 0, null, 47.0, 8.0, 50]},
            {"type": "ComplexItem", "complexItemType": "survey"},
        ]}});
        let loaded = from_plan_json(&v).unwrap();
        assert_eq!((loaded.items.len(), loaded.skipped), (1, 1));
        assert_eq!(loaded.items[0].command, MavCmd::MAV_CMD_NAV_TAKEOFF);
    }

    #[test]
    fn waypoints_round_trip_without_home_row() {
        let text = to_waypoints(&sample(), None);
        let loaded = from_waypoints(&text).unwrap();
        assert_eq!(loaded.items.len(), 2);
        assert_eq!(loaded.items[0].command, MavCmd::MAV_CMD_NAV_TAKEOFF);
        assert!((loaded.items[1].alt - 30.0).abs() < 1e-3);
    }
}
