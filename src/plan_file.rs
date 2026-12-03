//! Mission files: QGroundControl `.plan` (JSON) and `QGC WPL 110` `.waypoints` (Mission Planner).

use std::path::Path;

use mavlink::dialects::ardupilotmega::{MavCmd, MavFrame};
use num_traits::{FromPrimitive, ToPrimitive};
use serde_json::{Value, json};

use crate::mission::{self, FenceShape, PlanItem};

pub struct Loaded {
    pub items: Vec<PlanItem>,
    pub fence: Vec<PlanItem>,
    pub rally: Vec<PlanItem>,
    /// Items this app cannot represent, such as survey patterns.
    pub skipped: usize,
}

fn nan_to_null(v: f32) -> Value {
    if v.is_finite() { json!(v) } else { Value::Null }
}

/// QGroundControl's `geoFence` section, version 2.
fn fence_json(fence: &[PlanItem]) -> Value {
    let (mut polygons, mut circles, mut breach_return) = (Vec::new(), Vec::new(), None);
    for shape in mission::fence_shapes(fence) {
        match shape {
            FenceShape::Polygon { inclusion, items } => polygons.push(json!({
                "inclusion": inclusion,
                "polygon": fence[items].iter().map(|v| json!([v.lat, v.lon])).collect::<Vec<_>>(),
                "version": 1,
            })),
            FenceShape::Circle { inclusion, item } => {
                let c = &fence[item];
                circles.push(json!({
                    "inclusion": inclusion,
                    "circle": { "center": [c.lat, c.lon], "radius": c.params[0] },
                    "version": 1,
                }));
            }
            FenceShape::ReturnPoint(item) => {
                let r = &fence[item];
                breach_return = Some(json!([r.lat, r.lon, r.alt]));
            }
        }
    }
    let mut v = json!({ "circles": circles, "polygons": polygons, "version": 2 });
    if let Some(r) = breach_return {
        v["breachReturn"] = r;
    }
    v
}

fn fence_from_json(v: &Value) -> Vec<PlanItem> {
    let pair = |p: &Value| Some((p.get(0)?.as_f64()?, p.get(1)?.as_f64()?));
    let mut fence = Vec::new();
    for polygon in v["polygons"].as_array().into_iter().flatten() {
        let inclusion = polygon["inclusion"].as_bool().unwrap_or(true);
        let vertices: Vec<(f64, f64)> = polygon["polygon"]
            .as_array()
            .into_iter()
            .flatten()
            .filter_map(pair)
            .collect();
        if vertices.len() >= 3 {
            mission::add_fence_vertices(&mut fence, inclusion, &vertices);
        }
    }
    for circle in v["circles"].as_array().into_iter().flatten() {
        let inclusion = circle["inclusion"].as_bool().unwrap_or(true);
        let (Some(centre), Some(radius)) = (pair(&circle["circle"]["center"]), circle["circle"]["radius"].as_f64())
        else {
            continue;
        };
        mission::add_fence_circle(&mut fence, inclusion, centre, radius as f32);
    }
    if let Some((lat, lon)) = pair(&v["breachReturn"]).filter(|&(lat, lon)| lat != 0.0 || lon != 0.0) {
        let mut r = PlanItem::fence(MavCmd::MAV_CMD_NAV_FENCE_RETURN_POINT, lat, lon, 0.0);
        r.alt = v["breachReturn"][2].as_f64().unwrap_or(0.0) as f32;
        fence.push(r);
    }
    fence
}

/// Version 2 points are [lat, lon, alt] above home. Version 3 points are {coordinate, frame}.
fn rally_from_json(v: &Value) -> Vec<PlanItem> {
    let point = |p: &Value| {
        let c = p.get("coordinate").unwrap_or(p);
        let mut r = mission::rally_point(c.get(0)?.as_f64()?, c.get(1)?.as_f64()?, c.get(2)?.as_f64()? as f32);
        if let Some(frame) = p.get("frame").and_then(Value::as_u64).and_then(MavFrame::from_u64) {
            r.frame = frame;
        }
        Some(r)
    };
    v["points"].as_array().into_iter().flatten().filter_map(point).collect()
}

pub fn to_plan_json(
    items: &[PlanItem],
    fence: &[PlanItem],
    rally: &[PlanItem],
    home: Option<(f64, f64, f32)>,
    autopilot: u8,
    vehicle_type: u8,
) -> Value {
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
        "geoFence": fence_json(fence),
        "rallyPoints": {
            "points": rally.iter().map(|r| json!([r.lat, r.lon, r.alt])).collect::<Vec<_>>(),
            "version": 2,
        },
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
        fence: fence_from_json(&v["geoFence"]),
        rally: rally_from_json(&v["rallyPoints"]),
        skipped: 0,
    };
    // Survey and corridor scans keep their generated waypoints in "Items". They load as these simple items.
    let simple = items
        .iter()
        .flat_map(|item| match item["TransectStyleComplexItem"]["Items"].as_array() {
            Some(generated) if item["type"] == "ComplexItem" => generated.iter().collect(),
            _ => vec![item],
        });
    for item in simple {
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
        fence: Vec::new(),
        rally: Vec::new(),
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

/// A `.waypoints` file holds the mission only.
pub fn save(
    path: &Path,
    items: &[PlanItem],
    fence: &[PlanItem],
    rally: &[PlanItem],
    home: Option<(f64, f64, f32)>,
    autopilot: u8,
    vehicle_type: u8,
) -> Result<(), String> {
    let waypoints = path.extension().is_some_and(|e| e == "waypoints" || e == "txt");
    let text = if waypoints {
        to_waypoints(items, home)
    } else {
        serde_json::to_string_pretty(&to_plan_json(items, fence, rally, home, autopilot, vehicle_type))
            .map_err(|e| e.to_string())?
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
        let v = to_plan_json(&sample(), &[], &[], Some((47.0, 8.0, 400.0)), 12, 2);
        let loaded = from_plan_json(&v).unwrap();
        assert_eq!(loaded.items.len(), 2);
        assert!(loaded.items[0].params[3].is_nan());
        assert_eq!(loaded.items[1].command, MavCmd::MAV_CMD_NAV_WAYPOINT);
        assert!((loaded.items[1].lat - 47.2).abs() < 1e-9);
    }

    #[test]
    fn plan_json_round_trips_fence_and_rally_points() {
        let mut fence = Vec::new();
        mission::add_fence_polygon(&mut fence, true, (47.0, 8.0), 0.001);
        mission::add_fence_circle(&mut fence, false, (47.0, 8.0), 75.0);
        mission::add_fence_vertices(&mut fence, false, &[(47.1, 8.1), (47.1, 8.2), (47.2, 8.2)]);
        let rally = vec![mission::rally_point(47.3, 8.3, 25.0)];
        let v = to_plan_json(&[], &fence, &rally, None, 3, 2);
        let loaded = from_plan_json(&v).unwrap();
        // The file keeps polygons before circles, as QGroundControl does.
        let shapes = mission::fence_shapes(&loaded.fence);
        assert_eq!(shapes.len(), 3);
        assert_eq!(
            shapes[0],
            FenceShape::Polygon {
                inclusion: true,
                items: 0..4
            }
        );
        assert_eq!(
            shapes[1],
            FenceShape::Polygon {
                inclusion: false,
                items: 4..7
            }
        );
        assert_eq!(
            shapes[2],
            FenceShape::Circle {
                inclusion: false,
                item: 7
            }
        );
        assert_eq!(loaded.fence[7].params[0], 75.0);
        assert_eq!(loaded.rally, rally);

        let v3 = json!({ "points": [{ "coordinate": [47.4, 8.4, 40.0], "frame": 0 }], "version": 3 });
        let loaded = rally_from_json(&v3);
        assert_eq!(loaded.len(), 1);
        assert_eq!((loaded[0].lat, loaded[0].alt), (47.4, 40.0));
        assert_eq!(loaded[0].frame, MavFrame::MAV_FRAME_GLOBAL);
    }

    #[test]
    fn reads_the_generated_items_of_a_survey() {
        let json = r#"{"fileType": "Plan", "mission": {"items": [
            {"type": "SimpleItem", "command": 22, "frame": 3, "params": [0, 0, 0, null, 47.0, 8.0, 50]},
            {"type": "ComplexItem", "complexItemType": "survey", "TransectStyleComplexItem": {"Items": [
                {"type": "SimpleItem", "command": 16, "frame": 3, "params": [0, 0, 0, null, 47.1, 8.1, 50]},
                {"type": "SimpleItem", "command": 206, "frame": 2, "params": [25, 0, 1, 0, 0, 0, 0]}
            ]}}
        ]}}"#;
        let loaded = from_plan_json(&serde_json::from_str(json).unwrap()).unwrap();
        assert_eq!((loaded.items.len(), loaded.skipped), (3, 0));
        assert_eq!(loaded.items[2].command, MavCmd::MAV_CMD_DO_SET_CAM_TRIGG_DIST);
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
