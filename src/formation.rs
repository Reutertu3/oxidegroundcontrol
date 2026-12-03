//! Formation flight of three vehicles along one route, after the leader–follower method of Rosewick (2024):
//! all vehicles fly time-synchronised samples of the route. The position of a follower at a sample is the
//! leader position plus its formation vector, turned to the route direction. Equal times per sample make the
//! outer vehicle in a curve faster and the inner vehicle slower. Each vehicle gets a normal mission with
//! DO_CHANGE_SPEED items, so the method works on PX4 and ArduPilot without a companion computer.
//! In flight, [`progress`] and [`sync_speed`] let the ground station correct the follower speeds, so that wind
//! and different accelerations do not pull the formation apart.

use mavlink::dialects::ardupilotmega::MavCmd;

use crate::mission::{self, PlanItem};

const METRES_PER_DEG: f64 = 111_320.0;
/// A follower speed change smaller than this does not get its own DO_CHANGE_SPEED item.
const SPEED_STEP: f32 = 0.2;
/// The hold at the first formation point, so that all vehicles start the route together.
const START_HOLD_S: f32 = 5.0;
/// Limits the miter at a sharp corner. Above it, the inner vehicle would fly backwards.
const MAX_MITER: f64 = 3.0;
/// No vehicle of the formation may fly lower above home.
const MIN_ALT_M: f32 = 2.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Shape {
    /// Side by side: left, leader, right.
    Line,
    /// The followers behind the leader, to the left and to the right.
    Vee,
}

impl Shape {
    pub const ALL: [Shape; 2] = [Shape::Line, Shape::Vee];

    pub fn name(self) -> &'static str {
        match self {
            Shape::Line => "Line abreast",
            Shape::Vee => "V",
        }
    }

    /// Where follower 1 and follower 2 fly.
    pub fn roles(self) -> [&'static str; 2] {
        match self {
            Shape::Line => ["left", "right"],
            Shape::Vee => ["behind left", "behind right"],
        }
    }

    /// (along the route, to the right of the route) in metres for leader, follower 1 and follower 2.
    pub fn vectors(self, d: f64) -> [(f64, f64); 3] {
        match self {
            Shape::Line => [(0.0, 0.0), (0.0, -d), (0.0, d)],
            Shape::Vee => [(0.0, 0.0), (-d, -d), (-d, d)],
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Settings {
    pub shape: Shape,
    pub spacing_m: f32,
    /// Speed of the leader on straight legs.
    pub speed: f32,
    /// No vehicle flies faster. In a curve, the formation slows down so that the outer vehicle keeps this limit.
    pub max_speed: f32,
    /// The formation flies a smooth curve through the waypoints, not straight legs.
    pub smooth: bool,
    /// Roundness of the curve: 0 gives sharp corners, 1 a curve through the waypoints like Catmull-Rom.
    pub curve: f32,
    /// Height of follower 1 and follower 2 above (+) or below (−) the leader.
    pub heights: [f32; 2],
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            shape: Shape::Line,
            spacing_m: 10.0,
            speed: 5.0,
            max_speed: 8.0,
            smooth: true,
            curve: 1.0,
            heights: [0.0; 2],
        }
    }
}

/// The result for leader, follower 1 and follower 2.
#[derive(Clone, Debug)]
pub struct Formation {
    pub missions: [Vec<PlanItem>; 3],
    /// (lat, lon) of each route sample, for the map.
    pub paths: [Vec<(f64, f64)>; 3],
    /// Lowest and highest speed on the route.
    pub speeds: [(f32, f32); 3],
    /// Duration of the route in seconds, without the takeoff and the start hold.
    pub duration_s: f32,
    /// The timetable: planned time of each route sample after the route start, in seconds.
    pub times: Vec<f32>,
    /// Index in the mission of each route sample, for each vehicle.
    pub items: [Vec<usize>; 3],
    /// Planned speed on the leg that ends at each route sample, for each vehicle.
    pub leg_speeds: [Vec<f32>; 3],
}

/// 1 s behind the leader asks a follower for this much more speed.
const SYNC_GAIN: f32 = 0.25;
/// The correction changes the planned speed by this fraction at most.
const MAX_CORRECTION: f32 = 0.5;
/// No correction makes a vehicle slower than this.
const MIN_SPEED: f32 = 0.3;

/// Where vehicle `k` is on the timetable, in seconds after the route start. `current` is the index of the mission
/// item it flies to. `None` before the route and after its end.
pub fn progress(f: &Formation, k: usize, current: usize, (lat, lon): (f64, f64)) -> Option<f32> {
    let i = f.items[k].iter().position(|&it| it >= current)?;
    if i == 0 {
        return None;
    }
    let (a, b) = (f.paths[k][i - 1], f.paths[k][i]);
    let east = a.0.to_radians().cos();
    let leg = ((b.1 - a.1) * east, b.0 - a.0);
    let done = ((lon - a.1) * east, lat - a.0);
    let length2 = leg.0 * leg.0 + leg.1 * leg.1;
    let fraction = if length2 > 0.0 {
        ((done.0 * leg.0 + done.1 * leg.1) / length2).clamp(0.0, 1.0)
    } else {
        1.0
    };
    Some(f.times[i - 1] + fraction as f32 * (f.times[i] - f.times[i - 1]))
}

/// The speed for vehicle `k` on the leg to mission item `current`: its planned speed, raised when it is
/// `behind_s` seconds behind the leader and lowered when it is ahead.
/// ponytail: the leader is the reference and is never corrected. A follower at `max_speed` that still falls
/// behind stretches the formation; slow the leader as well if that shows up in SITL.
pub fn sync_speed(f: &Formation, k: usize, current: usize, behind_s: f32, max_speed: f32) -> Option<f32> {
    let i = f.items[k].iter().position(|&it| it >= current)?;
    let factor = (1.0 + SYNC_GAIN * behind_s).clamp(1.0 - MAX_CORRECTION, 1.0 + MAX_CORRECTION);
    let planned = *f.leg_speeds[k].get(i).filter(|v| **v > 0.0)?;
    Some((planned * factor).clamp(MIN_SPEED, max_speed.max(MIN_SPEED)))
}

/// Vehicle `k` at `pos` still stands where the formation was planned for it, so that its uploaded mission (takeoff
/// point, start hold) still fits. GNSS noise is smaller than the tolerance.
pub fn at_start(f: &Formation, k: usize, (lat, lon): (f64, f64)) -> bool {
    const TOLERANCE_M: f64 = 10.0;
    f.missions[k].first().is_none_or(|t| {
        let east = (lon - t.lon) * METRES_PER_DEG * lat.to_radians().cos();
        east.hypot((lat - t.lat) * METRES_PER_DEG) < TOLERANCE_M
    })
}

/// The route samples of the leader (lat, lon, alt, index of the route point they end on), and the index in
/// `items` of each route point.
pub fn leader_path(items: &[PlanItem], s: Settings) -> (Vec<usize>, Vec<mission::PathPoint>) {
    // Index in `items` of each route point, for the messages.
    let index: Vec<usize> = (0..items.len())
        .filter(|&i| {
            matches!(
                items[i].command,
                MavCmd::MAV_CMD_NAV_TAKEOFF | MavCmd::MAV_CMD_NAV_WAYPOINT | MavCmd::MAV_CMD_NAV_SPLINE_WAYPOINT
            ) && items[i].has_position()
        })
        .collect();
    // The formation has its own curve settings; the commands of the mission items do not matter.
    // Factor 0 is straight legs; sampling them densely only crowds the samples at the corners.
    let command = if s.smooth && s.curve > 0.0 {
        MavCmd::MAV_CMD_NAV_SPLINE_WAYPOINT
    } else {
        MavCmd::MAV_CMD_NAV_WAYPOINT
    };
    let route: Vec<PlanItem> = index
        .iter()
        .map(|&i| PlanItem {
            command,
            ..items[i].clone()
        })
        .collect();
    let samples = mission::smooth_path(&route, mission::SPLINE_STEP_M, s.curve as f64);
    (index, samples)
}

/// `starts` are the present positions of the vehicles, if known. They make the start holds equal the transit times.
pub fn plan(items: &[PlanItem], s: Settings, starts: [Option<(f64, f64)>; 3]) -> Result<Formation, String> {
    let (index, samples) = leader_path(items, s);
    if samples.is_empty() {
        return Err("Click the map to put down the waypoints of the formation route.".into());
    }
    let (lat0, lon0) = (samples[0].0, samples[0].1);
    let east_per_deg = METRES_PER_DEG * lat0.to_radians().cos().max(0.01);
    let to_local = |lat: f64, lon: f64| ((lon - lon0) * east_per_deg, (lat - lat0) * METRES_PER_DEG);
    let to_global = |(e, n): (f64, f64)| (lat0 + n / METRES_PER_DEG, lon0 + e / east_per_deg);
    let p: Vec<(f64, f64)> = samples.iter().map(|s| to_local(s.0, s.1)).collect();
    let unit = |(e, n): (f64, f64)| {
        let l = e.hypot(n);
        if l < 1e-9 { None } else { Some((e / l, n / l)) }
    };

    // The route direction at each sample: the bisector of the legs in and out. The miter keeps a follower on a
    // line parallel to the leg at a corner.
    let vectors = s.shape.vectors(s.spacing_m as f64);
    let n = p.len();
    let mut pos = [vec![(0.0, 0.0); n], vec![(0.0, 0.0); n], vec![(0.0, 0.0); n]];
    for i in 0..n {
        let d_in = if i > 0 {
            unit((p[i].0 - p[i - 1].0, p[i].1 - p[i - 1].1))
        } else {
            None
        };
        let d_out = if i + 1 < n {
            unit((p[i + 1].0 - p[i].0, p[i + 1].1 - p[i].1))
        } else {
            None
        };
        let (h, miter) = match (d_in, d_out) {
            (Some(a), Some(b)) => {
                let h = unit((a.0 + b.0, a.1 + b.1)).unwrap_or(b);
                (h, (1.0 / (h.0 * b.0 + h.1 * b.1)).min(MAX_MITER))
            }
            (Some(a), None) | (None, Some(a)) => (a, 1.0),
            (None, None) => ((0.0, 1.0), 1.0),
        };
        let right = (h.1, -h.0);
        for (k, &(along, across)) in vectors.iter().enumerate() {
            let across = across * miter;
            pos[k][i] = (
                p[i].0 + h.0 * along + right.0 * across,
                p[i].1 + h.1 * along + right.1 * across,
            );
        }
    }

    if n == 1 {
        // One waypoint: the formation layout only, so that it shows from the first click.
        return Ok(Formation {
            missions: Default::default(),
            paths: pos.map(|p| p.into_iter().map(to_global).collect()),
            speeds: [(0.0, 0.0); 3],
            duration_s: 0.0,
            times: vec![0.0],
            items: Default::default(),
            leg_speeds: Default::default(),
        });
    }

    // Equal time per leg for all vehicles; the slowest leg time of the leader and of the speed limit wins.
    let length = |a: (f64, f64), b: (f64, f64)| (b.0 - a.0).hypot(b.1 - a.1);
    let mut speed = [vec![0.0f32; n], vec![0.0f32; n], vec![0.0f32; n]];
    let mut duration = 0.0;
    let mut times = vec![0.0f32; n];
    for i in 1..n {
        times[i] = duration as f32;
        let leader = length(p[i - 1], p[i]);
        if leader < 1e-6 {
            continue;
        }
        let legs: Vec<f64> = (0..3).map(|k| length(pos[k][i - 1], pos[k][i])).collect();
        for follower in &pos[1..] {
            let leg = (follower[i].0 - follower[i - 1].0, follower[i].1 - follower[i - 1].1);
            let forward = leg.0 * (p[i].0 - p[i - 1].0) + leg.1 * (p[i].1 - p[i - 1].1);
            if forward <= 0.0 {
                return Err(format!(
                    "The turn at waypoint {} is too tight for this formation: a follower would fly backwards. \
                     Make the turn wider, the spacing smaller or the curve factor larger.",
                    index[samples[i].3] + 1
                ));
            }
        }
        let longest = legs.iter().cloned().fold(0.0, f64::max);
        let dt = (leader / s.speed as f64).max(longest / s.max_speed as f64);
        duration += dt;
        times[i] = duration as f32;
        for k in 0..3 {
            speed[k][i] = (legs[k] / dt) as f32;
        }
    }

    let offset = [0.0, s.heights[0], s.heights[1]];
    let lowest = samples.iter().map(|p| p.2).fold(f32::MAX, f32::min);
    for (k, h) in s.heights.iter().enumerate() {
        if lowest + h < MIN_ALT_M {
            return Err(format!(
                "Follower {} would fly lower than {MIN_ALT_M} m above home. Make its height offset larger.",
                k + 1
            ));
        }
    }
    let transit: Vec<f32> = (0..3)
        .map(|k| {
            starts[k].map_or(0.0, |(lat, lon)| {
                (length(to_local(lat, lon), pos[k][0]) / s.speed as f64) as f32
            })
        })
        .collect();
    let latest = transit.iter().cloned().fold(0.0, f32::max);

    let mut missions: [Vec<PlanItem>; 3] = Default::default();
    let mut paths: [Vec<(f64, f64)>; 3] = Default::default();
    let mut speeds = [(0.0f32, 0.0f32); 3];
    let mut route_items: [Vec<usize>; 3] = Default::default();
    for k in 0..3 {
        let at = |i: usize| to_global(pos[k][i]);
        let alt0 = samples[0].2 + offset[k];
        let (lat, lon) = starts[k].unwrap_or_else(|| at(0));
        let m = &mut missions[k];
        m.push(PlanItem::new(MavCmd::MAV_CMD_NAV_TAKEOFF, lat, lon, alt0));
        let mut current = s.speed;
        m.push(change_speed(current));
        let (lat, lon) = at(0);
        let mut first = PlanItem::new(MavCmd::MAV_CMD_NAV_WAYPOINT, lat, lon, alt0);
        first.params[0] = START_HOLD_S + latest - transit[k];
        route_items[k].push(m.len());
        m.push(first);
        let moving: Vec<f32> = speed[k][1..].iter().cloned().filter(|v| *v > 0.0).collect();
        speeds[k] = (
            moving.iter().cloned().fold(f32::MAX, f32::min),
            moving.iter().cloned().fold(0.0, f32::max),
        );
        for i in 1..n {
            let v = speed[k][i];
            if v > 0.0 && (v - current).abs() >= SPEED_STEP {
                current = v;
                m.push(change_speed(v));
            }
            let (lat, lon) = at(i);
            route_items[k].push(m.len());
            m.push(PlanItem::new(
                MavCmd::MAV_CMD_NAV_WAYPOINT,
                lat,
                lon,
                samples[i].2 + offset[k],
            ));
        }
        let (lat, lon) = at(n - 1);
        m.push(PlanItem::new(MavCmd::MAV_CMD_NAV_LAND, lat, lon, 0.0));
        paths[k] = (0..n).map(at).collect();
    }
    // The wire carries 1e-7 degrees: round so that the missions compare equal to the vehicles' copies.
    for it in missions.iter_mut().flatten() {
        (it.lat, it.lon) = ((it.lat * 1e7).round() / 1e7, (it.lon * 1e7).round() / 1e7);
    }
    Ok(Formation {
        missions,
        paths,
        speeds,
        duration_s: duration as f32,
        times,
        items: route_items,
        leg_speeds: speed,
    })
}

fn change_speed(v: f32) -> PlanItem {
    let mut it = PlanItem::new(MavCmd::MAV_CMD_DO_CHANGE_SPEED, 0.0, 0.0, 0.0);
    // Ground speed, no throttle change.
    it.params = [1.0, v, -1.0, 0.0];
    it
}

#[cfg(test)]
mod tests {
    use super::*;

    fn route(points: &[(f64, f64)]) -> Vec<PlanItem> {
        let (lat, lon) = (51.0f64, 7.0f64);
        let east = METRES_PER_DEG * lat.to_radians().cos();
        points
            .iter()
            .map(|&(e, n)| {
                PlanItem::new(
                    MavCmd::MAV_CMD_NAV_WAYPOINT,
                    lat + n / METRES_PER_DEG,
                    lon + e / east,
                    20.0,
                )
            })
            .collect()
    }

    const STRAIGHT: Settings = Settings {
        shape: Shape::Line,
        spacing_m: 10.0,
        speed: 5.0,
        max_speed: 8.0,
        smooth: false,
        curve: 1.0,
        heights: [0.0; 2],
    };

    fn speeds_of(m: &[PlanItem]) -> Vec<f32> {
        m.iter()
            .filter(|it| it.command == MavCmd::MAV_CMD_DO_CHANGE_SPEED)
            .map(|it| it.params[1])
            .collect()
    }

    #[test]
    fn straight_line_abreast_keeps_one_speed() {
        let items = route(&[(0.0, 0.0), (0.0, 200.0)]);
        let s = STRAIGHT;
        let f = plan(&items, s, [None; 3]).unwrap();
        for (k, m) in f.missions.iter().enumerate() {
            assert_eq!(speeds_of(m), vec![5.0], "vehicle {k}");
            assert_eq!(m.last().unwrap().command, MavCmd::MAV_CMD_NAV_LAND);
        }
        // Heading north: follower 1 is 10 m west (left), follower 2 is 10 m east.
        let east = |k: usize| (f.paths[k][0].1 - f.paths[0][0].1) * METRES_PER_DEG * 51f64.to_radians().cos();
        assert!((east(1) + 10.0).abs() < 0.01 && (east(2) - 10.0).abs() < 0.01);
        assert!((f.duration_s - 40.0).abs() < 0.01);
    }

    /// A right turn on a curve: the left (outer) follower is faster than the leader, the right one slower.
    #[test]
    fn outer_vehicle_speeds_up_and_inner_slows_down() {
        let items = route(&[(0.0, 0.0), (0.0, 100.0), (100.0, 200.0), (200.0, 200.0)]);
        let s = Settings {
            max_speed: 20.0,
            ..Settings::default()
        };
        let f = plan(&items, s, [None; 3]).unwrap();
        let [leader, outer, inner] = f.speeds;
        assert!((leader.1 - 5.0).abs() < 0.01);
        assert!(outer.1 > 5.5, "outer {outer:?}");
        assert!(inner.0 < 4.5, "inner {inner:?}");

        // With a low limit the whole formation slows down in the curve, and no vehicle exceeds it.
        let slow = plan(&items, Settings { max_speed: 5.5, ..s }, [None; 3]).unwrap();
        assert!(slow.speeds.iter().all(|&(_, max)| max <= 5.5 + 1e-3));
        assert!(slow.speeds[0].0 < 5.0 && slow.duration_s > f.duration_s);
    }

    #[test]
    fn a_too_tight_corner_is_refused() {
        // A 170° turn with 10 m legs and 20 m spacing.
        let items = route(&[(0.0, 0.0), (0.0, 10.0), (2.0, 0.0)]);
        let s = Settings {
            spacing_m: 20.0,
            ..STRAIGHT
        };
        assert!(plan(&items, s, [None; 3]).unwrap_err().contains("waypoint 2"));
        assert!(plan(&[], s, [None; 3]).is_err());
    }

    #[test]
    fn followers_keep_their_height_offset() {
        let items = route(&[(0.0, 0.0), (0.0, 100.0)]);
        let s = Settings {
            heights: [5.0, -3.0],
            ..STRAIGHT
        };
        let f = plan(&items, s, [None; 3]).unwrap();
        let alts = |k: usize| -> Vec<f32> {
            f.missions[k]
                .iter()
                .filter(|it| it.command != MavCmd::MAV_CMD_DO_CHANGE_SPEED && it.command != MavCmd::MAV_CMD_NAV_LAND)
                .map(|it| it.alt)
                .collect()
        };
        assert!(alts(0).iter().all(|&a| a == 20.0));
        assert!(alts(1).iter().all(|&a| a == 25.0));
        assert!(alts(2).iter().all(|&a| a == 17.0));
        let low = Settings {
            heights: [0.0, -19.0],
            ..STRAIGHT
        };
        assert!(plan(&items, low, [None; 3]).unwrap_err().starts_with("Follower 2"));
    }

    #[test]
    fn start_holds_make_up_for_the_transit() {
        let items = route(&[(0.0, 0.0), (0.0, 100.0)]);
        let s = STRAIGHT;
        let leader_start = (items[0].lat, items[0].lon);
        let far = (items[0].lat - 50.0 / METRES_PER_DEG, items[0].lon);
        let f = plan(&items, s, [Some(leader_start), Some(far), None]).unwrap();
        let hold = |k: usize| f.missions[k][2].params[0];
        // Follower 1 needs about 10 s more to its start point, so the others wait about 10 s longer.
        assert!(hold(0) > hold(1) + 9.0 && hold(1) >= START_HOLD_S - 0.01);
    }

    /// One waypoint shows the formation layout; a takeoff item is a route point too.
    #[test]
    fn one_point_gives_the_layout_and_takeoff_counts() {
        let mut items = route(&[(0.0, 0.0)]);
        let f = plan(&items, STRAIGHT, [None; 3]).unwrap();
        assert!(f.missions.iter().all(|m| m.is_empty()));
        assert!(f.paths.iter().all(|p| p.len() == 1));
        items[0].command = MavCmd::MAV_CMD_NAV_TAKEOFF;
        items.extend(route(&[(0.0, 100.0)]));
        assert_eq!(plan(&items, STRAIGHT, [None; 3]).unwrap().paths[0].len(), 2);
    }

    /// Curve factor 0 keeps the corner; 1 cuts it.
    #[test]
    fn curve_factor_sets_the_roundness() {
        let items = route(&[(0.0, 0.0), (0.0, 100.0), (100.0, 100.0)]);
        let corner = |curve: f32| {
            let f = plan(
                &items,
                Settings {
                    smooth: true,
                    curve,
                    spacing_m: 2.0,
                    ..STRAIGHT
                },
                [None; 3],
            )
            .unwrap();
            // The closest point of the leader route to the corner, in metres.
            f.paths[0]
                .iter()
                .map(|&(lat, lon)| {
                    let n = (lat - items[1].lat) * METRES_PER_DEG;
                    let e = (lon - items[1].lon) * METRES_PER_DEG * 51f64.to_radians().cos();
                    e.hypot(n)
                })
                .fold(f64::MAX, f64::min)
        };
        assert!(
            corner(0.0) < 0.01 && corner(1.0) < 0.01,
            "both pass through the waypoint"
        );
        let bulge = |curve: f32| {
            let f = plan(
                &items,
                Settings {
                    smooth: true,
                    curve,
                    spacing_m: 2.0,
                    ..STRAIGHT
                },
                [None; 3],
            )
            .unwrap();
            // Largest distance east of the first leg (x = 0), up to 10 m before the corner.
            f.paths[0]
                .iter()
                .filter(|&&(lat, _)| lat < items[1].lat - 10.0 / METRES_PER_DEG)
                .map(|&(_, lon)| ((lon - items[0].lon) * METRES_PER_DEG * 51f64.to_radians().cos()).abs())
                .fold(0.0, f64::max)
        };
        assert!(bulge(0.0) < 0.01, "straight legs with factor 0");
        assert!(bulge(1.0) > bulge(0.5) && bulge(0.5) > 0.1);
    }

    /// A follower behind the leader on the timetable gets more speed, one ahead gets less.
    #[test]
    fn progress_and_speed_correction() {
        let items = route(&[(0.0, 0.0), (0.0, 100.0), (0.0, 200.0)]);
        let f = plan(&items, STRAIGHT, [None; 3]).unwrap();
        assert_eq!(f.times, vec![0.0, 20.0, 40.0]);
        // Leader half-way on the first leg: 10 s.
        let mid = |k: usize, i: usize| {
            let (a, b) = (f.paths[k][i - 1], f.paths[k][i]);
            ((a.0 + b.0) / 2.0, (a.1 + b.1) / 2.0)
        };
        let leg1 = f.items[0][1];
        assert!((progress(&f, 0, leg1, mid(0, 1)).unwrap() - 10.0).abs() < 0.01);
        assert_eq!(
            progress(&f, 0, f.items[0][0], mid(0, 1)),
            None,
            "still on the way to the start"
        );
        assert_eq!(progress(&f, 0, f.missions[0].len() - 1, mid(0, 2)), None, "landing");
        // Follower 1 at its start point while the leader is at 10 s: 10 s behind, so the most speed.
        let f1 = progress(&f, 1, f.items[1][1], f.paths[1][0]).unwrap();
        assert_eq!(f1, 0.0);
        let fast = sync_speed(&f, 1, f.items[1][1], 10.0, 8.0).unwrap();
        assert!((fast - 7.5).abs() < 1e-3, "5 m/s × 1.5 = {fast}");
        let slow = sync_speed(&f, 1, f.items[1][1], -1.0, 8.0).unwrap();
        assert!((slow - 3.75).abs() < 1e-3, "5 m/s × 0.75 = {slow}");
        assert_eq!(sync_speed(&f, 1, f.items[1][1], 0.0, 8.0), Some(5.0));
        assert!(sync_speed(&f, 1, f.items[1][1], 10.0, 6.0).unwrap() <= 6.0);
        // Without known starts, each vehicle takes off at its first formation point.
        let (lat, lon) = f.paths[1][0];
        assert!(at_start(&f, 1, (lat + 3.0 / METRES_PER_DEG, lon)), "GNSS noise");
        assert!(!at_start(&f, 1, (lat + 50.0 / METRES_PER_DEG, lon)), "moved away");
    }
}
