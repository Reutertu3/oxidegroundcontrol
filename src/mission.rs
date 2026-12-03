use std::time::{Duration, Instant};

use mavlink::dialects::ardupilotmega::{self as apm, MavCmd, MavFrame, MavMessage, MavMissionResult};

pub use apm::MavMissionType as Kind;

use crate::vehicle::Target;

const RETRY_AFTER: Duration = Duration::from_millis(1500);
const MAX_RETRIES: u8 = 5;

/// One mission item. Keeps every wire field so items of unknown kinds survive a download/upload round trip.
#[derive(Clone, Debug, PartialEq)]
pub struct PlanItem {
    pub command: MavCmd,
    pub frame: MavFrame,
    pub params: [f32; 4],
    pub lat: f64,
    pub lon: f64,
    pub alt: f32,
}

impl PlanItem {
    pub fn new(command: MavCmd, lat: f64, lon: f64, alt: f32) -> Self {
        Self {
            command,
            frame: MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT,
            params: [0.0; 4],
            lat,
            lon,
            alt,
        }
    }

    pub fn has_position(&self) -> bool {
        self.command != MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH && (self.lat != 0.0 || self.lon != 0.0)
    }

    fn to_wire(&self, seq: u16, target: Target, kind: Kind) -> MavMessage {
        MavMessage::MISSION_ITEM_INT(apm::MISSION_ITEM_INT_DATA {
            param1: self.params[0],
            param2: self.params[1],
            param3: self.params[2],
            param4: self.params[3],
            x: (self.lat * 1e7).round() as i32,
            y: (self.lon * 1e7).round() as i32,
            z: self.alt,
            seq,
            command: self.command,
            target_system: target.system,
            target_component: target.component,
            frame: self.frame,
            current: 0,
            autocontinue: 1,
            mission_type: kind,
        })
    }

    fn from_wire(d: &apm::MISSION_ITEM_INT_DATA) -> Self {
        Self {
            command: d.command,
            frame: d.frame,
            params: [d.param1, d.param2, d.param3, d.param4],
            lat: d.x as f64 / 1e7,
            lon: d.y as f64 / 1e7,
            alt: d.z,
        }
    }
}

pub enum Outcome {
    Uploaded(Vec<PlanItem>),
    Downloaded(Vec<PlanItem>),
    Cleared,
    Failed(String),
}

enum State {
    Upload(Vec<PlanItem>),
    Download { expected: u16, items: Vec<PlanItem> },
    Clear,
}

/// One run of the MAVLink mission protocol for one list: mission, fence or rally points.
pub struct Transfer {
    state: State,
    kind: Kind,
    target: Target,
    /// ArduPilot stores the home position as item 0.
    home_slot: bool,
    last_sent: MavMessage,
    last_activity: Instant,
    retries: u8,
}

impl Transfer {
    fn begin(
        state: State,
        kind: Kind,
        target: Target,
        home_slot: bool,
        first: MavMessage,
        now: Instant,
    ) -> (Self, MavMessage) {
        let t = Self {
            state,
            kind,
            target,
            home_slot,
            last_sent: first.clone(),
            last_activity: now,
            retries: 0,
        };
        (t, first)
    }

    /// `home_slot`: ArduPilot keeps the home position as item 0 of the mission (not of the fence or rally list).
    pub fn upload(
        items: Vec<PlanItem>,
        kind: Kind,
        target: Target,
        home_slot: bool,
        now: Instant,
    ) -> (Self, MavMessage) {
        let home_slot = home_slot && kind == Kind::MAV_MISSION_TYPE_MISSION;
        let mut wire = items;
        if home_slot {
            wire.insert(0, PlanItem::new(MavCmd::MAV_CMD_NAV_WAYPOINT, 0.0, 0.0, 0.0));
        }
        let count = MavMessage::MISSION_COUNT(apm::MISSION_COUNT_DATA {
            count: wire.len() as u16,
            target_system: target.system,
            target_component: target.component,
            mission_type: kind,
            ..Default::default()
        });
        Self::begin(State::Upload(wire), kind, target, home_slot, count, now)
    }

    pub fn download(kind: Kind, target: Target, home_slot: bool, now: Instant) -> (Self, MavMessage) {
        let home_slot = home_slot && kind == Kind::MAV_MISSION_TYPE_MISSION;
        let req = MavMessage::MISSION_REQUEST_LIST(apm::MISSION_REQUEST_LIST_DATA {
            target_system: target.system,
            target_component: target.component,
            mission_type: kind,
        });
        Self::begin(
            State::Download {
                expected: 0,
                items: Vec::new(),
            },
            kind,
            target,
            home_slot,
            req,
            now,
        )
    }

    pub fn clear(kind: Kind, target: Target, now: Instant) -> (Self, MavMessage) {
        let req = MavMessage::MISSION_CLEAR_ALL(apm::MISSION_CLEAR_ALL_DATA {
            target_system: target.system,
            target_component: target.component,
            mission_type: kind,
        });
        Self::begin(State::Clear, kind, target, false, req, now)
    }

    pub fn kind(&self) -> Kind {
        self.kind
    }

    pub fn label(&self) -> &'static str {
        use Kind::*;
        match (&self.state, self.kind) {
            (State::Upload(_), MAV_MISSION_TYPE_FENCE) => "Uploading fence",
            (State::Upload(_), MAV_MISSION_TYPE_RALLY) => "Uploading rally points",
            (State::Upload(_), _) => "Uploading mission",
            (State::Download { .. }, MAV_MISSION_TYPE_FENCE) => "Downloading fence",
            (State::Download { .. }, MAV_MISSION_TYPE_RALLY) => "Downloading rally points",
            (State::Download { .. }, _) => "Downloading mission",
            (State::Clear, MAV_MISSION_TYPE_FENCE) => "Clearing fence",
            (State::Clear, MAV_MISSION_TYPE_RALLY) => "Clearing rally points",
            (State::Clear, _) => "Clearing mission",
        }
    }

    /// Feeds a message from the vehicle. Returns what to send back and, when finished, the outcome.
    // Older firmware still sends the float MISSION_REQUEST; answering with MISSION_ITEM_INT is what the spec asks.
    #[allow(deprecated)]
    pub fn handle(&mut self, msg: &MavMessage, now: Instant) -> (Option<MavMessage>, Option<Outcome>) {
        let (target, home_slot, kind, label) = (self.target, self.home_slot, self.kind, self.label());
        let for_us = match msg {
            MavMessage::MISSION_REQUEST_INT(m) => m.mission_type == kind,
            MavMessage::MISSION_REQUEST(m) => m.mission_type == kind,
            MavMessage::MISSION_ACK(m) => m.mission_type == kind,
            MavMessage::MISSION_COUNT(m) => m.mission_type == kind,
            MavMessage::MISSION_ITEM_INT(m) => m.mission_type == kind,
            _ => false,
        };
        if !for_us {
            return (None, None);
        }
        let mut reply = None;
        let mut outcome = None;
        match (&mut self.state, msg) {
            (State::Upload(wire), MavMessage::MISSION_REQUEST_INT(apm::MISSION_REQUEST_INT_DATA { seq, .. }))
            | (State::Upload(wire), MavMessage::MISSION_REQUEST(apm::MISSION_REQUEST_DATA { seq, .. })) => {
                if let Some(item) = wire.get(*seq as usize) {
                    reply = Some(item.to_wire(*seq, target, kind));
                }
            }
            (State::Upload(wire), MavMessage::MISSION_ACK(a)) => {
                outcome = Some(if a.mavtype == MavMissionResult::MAV_MISSION_ACCEPTED {
                    let wire = std::mem::take(wire);
                    Outcome::Uploaded(user_items(home_slot, wire))
                } else {
                    Outcome::Failed(format!("Upload rejected: {:?}", a.mavtype))
                });
            }
            (State::Download { expected, items }, MavMessage::MISSION_COUNT(c)) if items.is_empty() => {
                *expected = c.count;
                if c.count == 0 {
                    reply = Some(ack(target, kind));
                    outcome = Some(Outcome::Downloaded(Vec::new()));
                } else {
                    reply = Some(request(target, 0, kind));
                }
            }
            (State::Download { expected, items }, MavMessage::MISSION_ITEM_INT(d)) if d.seq as usize == items.len() => {
                items.push(PlanItem::from_wire(d));
                if items.len() == *expected as usize {
                    let items = std::mem::take(items);
                    reply = Some(ack(target, kind));
                    outcome = Some(Outcome::Downloaded(user_items(home_slot, items)));
                } else {
                    reply = Some(request(target, items.len() as u16, kind));
                }
            }
            // A vehicle without fence or rally support refuses the list.
            (State::Download { .. }, MavMessage::MISSION_ACK(a)) => {
                outcome = Some(Outcome::Failed(format!("{label}: {:?}", a.mavtype)));
            }
            (State::Clear, MavMessage::MISSION_ACK(a)) => {
                outcome = Some(if a.mavtype == MavMissionResult::MAV_MISSION_ACCEPTED {
                    Outcome::Cleared
                } else {
                    Outcome::Failed(format!("Clear rejected: {:?}", a.mavtype))
                });
            }
            _ => return (None, None),
        }
        if let Some(r) = &reply {
            self.last_sent = r.clone();
        }
        self.last_activity = now;
        self.retries = 0;
        (reply, outcome)
    }

    pub fn tick(&mut self, now: Instant) -> (Option<MavMessage>, Option<Outcome>) {
        if now - self.last_activity < RETRY_AFTER {
            return (None, None);
        }
        if self.retries >= MAX_RETRIES {
            return (
                None,
                Some(Outcome::Failed(format!("{}: vehicle stopped responding", self.label()))),
            );
        }
        self.retries += 1;
        self.last_activity = now;
        (Some(self.last_sent.clone()), None)
    }
}

fn request(target: Target, seq: u16, kind: Kind) -> MavMessage {
    MavMessage::MISSION_REQUEST_INT(apm::MISSION_REQUEST_INT_DATA {
        seq,
        target_system: target.system,
        target_component: target.component,
        mission_type: kind,
    })
}

fn ack(target: Target, kind: Kind) -> MavMessage {
    MavMessage::MISSION_ACK(apm::MISSION_ACK_DATA {
        target_system: target.system,
        target_component: target.component,
        mavtype: MavMissionResult::MAV_MISSION_ACCEPTED,
        mission_type: kind,
        ..Default::default()
    })
}

fn user_items(home_slot: bool, mut items: Vec<PlanItem>) -> Vec<PlanItem> {
    if home_slot && !items.is_empty() {
        items.remove(0);
    }
    items
}

/// A geofence shape, as a range of the fence items.
#[derive(Clone, Debug, PartialEq)]
pub enum FenceShape {
    Polygon {
        inclusion: bool,
        items: std::ops::Range<usize>,
    },
    Circle {
        inclusion: bool,
        item: usize,
    },
    /// ArduPilot only: where the vehicle goes when it breaches the fence.
    ReturnPoint(usize),
}

impl PlanItem {
    pub fn fence(command: MavCmd, lat: f64, lon: f64, param1: f32) -> Self {
        Self {
            frame: MavFrame::MAV_FRAME_GLOBAL,
            params: [param1, 0.0, 0.0, 0.0],
            ..Self::new(command, lat, lon, 0.0)
        }
    }
}

fn polygon_command(inclusion: bool) -> MavCmd {
    if inclusion {
        MavCmd::MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION
    } else {
        MavCmd::MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION
    }
}

/// Groups fence items into shapes. A polygon is a run of vertices of one kind; param1 of each vertex is the
/// vertex count, which separates two polygons of the same kind. Items of other kinds are not in a shape.
pub fn fence_shapes(items: &[PlanItem]) -> Vec<FenceShape> {
    let mut shapes = Vec::new();
    let mut i = 0;
    while i < items.len() {
        let cmd = items[i].command;
        match cmd {
            MavCmd::MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION | MavCmd::MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION => {
                let run = items[i..].iter().take_while(|it| it.command == cmd).count();
                let n = (items[i].params[0] as usize).clamp(1, run);
                shapes.push(FenceShape::Polygon {
                    inclusion: cmd == MavCmd::MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION,
                    items: i..i + n,
                });
                i += n;
                continue;
            }
            MavCmd::MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION | MavCmd::MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION => {
                shapes.push(FenceShape::Circle {
                    inclusion: cmd == MavCmd::MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION,
                    item: i,
                })
            }
            MavCmd::MAV_CMD_NAV_FENCE_RETURN_POINT => shapes.push(FenceShape::ReturnPoint(i)),
            _ => {}
        }
        i += 1;
    }
    shapes
}

/// Adds a square polygon around `centre`, `half` degrees of latitude from it to each side.
pub fn add_fence_polygon(items: &mut Vec<PlanItem>, inclusion: bool, (lat, lon): (f64, f64), half: f64) {
    let dlon = half / lat.to_radians().cos().max(0.01);
    let square = [(1.0, -1.0), (1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0)].map(|(y, x)| (lat + y * half, lon + x * dlon));
    add_fence_vertices(items, inclusion, &square);
}

pub fn add_fence_vertices(items: &mut Vec<PlanItem>, inclusion: bool, vertices: &[(f64, f64)]) {
    let n = vertices.len() as f32;
    items.extend(
        vertices
            .iter()
            .map(|&(lat, lon)| PlanItem::fence(polygon_command(inclusion), lat, lon, n)),
    );
}

pub fn add_fence_circle(items: &mut Vec<PlanItem>, inclusion: bool, (lat, lon): (f64, f64), radius: f32) {
    let cmd = if inclusion {
        MavCmd::MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION
    } else {
        MavCmd::MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION
    };
    items.push(PlanItem::fence(cmd, lat, lon, radius));
}

/// Adds a vertex halfway along the closing edge of the polygon.
pub fn add_fence_vertex(items: &mut Vec<PlanItem>, polygon: std::ops::Range<usize>) {
    let (first, last) = (&items[polygon.start], &items[polygon.end - 1]);
    let mut vertex = last.clone();
    vertex.lat = (first.lat + last.lat) / 2.0;
    vertex.lon = (first.lon + last.lon) / 2.0;
    items.insert(polygon.end, vertex);
    set_vertex_count(items, polygon.start..polygon.end + 1);
}

/// Removes one vertex. A polygon needs three, so the last three go together.
pub fn remove_fence_vertex(items: &mut Vec<PlanItem>, polygon: std::ops::Range<usize>, vertex: usize) {
    if polygon.len() <= 3 {
        items.drain(polygon);
    } else {
        items.remove(vertex);
        set_vertex_count(items, polygon.start..polygon.end - 1);
    }
}

fn set_vertex_count(items: &mut [PlanItem], polygon: std::ops::Range<usize>) {
    let n = polygon.len() as f32;
    for it in &mut items[polygon] {
        it.params[0] = n;
    }
}

pub fn rally_point(lat: f64, lon: f64, alt: f32) -> PlanItem {
    PlanItem::new(MavCmd::MAV_CMD_NAV_RALLY_POINT, lat, lon, alt)
}

#[cfg(test)]
mod tests {
    use super::*;

    const T: Target = Target {
        system: 1,
        component: 1,
    };

    fn req(seq: u16) -> MavMessage {
        MavMessage::MISSION_REQUEST_INT(apm::MISSION_REQUEST_INT_DATA {
            seq,
            target_system: 255,
            target_component: 0,
            ..Default::default()
        })
    }

    fn accepted() -> MavMessage {
        MavMessage::MISSION_ACK(apm::MISSION_ACK_DATA {
            target_system: 255,
            target_component: 0,
            mavtype: MavMissionResult::MAV_MISSION_ACCEPTED,
            ..Default::default()
        })
    }

    #[test]
    fn upload_with_home_slot_sends_dummy_home_first() {
        let now = Instant::now();
        let items = vec![PlanItem::new(MavCmd::MAV_CMD_NAV_WAYPOINT, 47.5, 8.5, 30.0)];
        let (mut t, first) = Transfer::upload(items.clone(), Kind::MAV_MISSION_TYPE_MISSION, T, true, now);
        assert!(matches!(first, MavMessage::MISSION_COUNT(c) if c.count == 2));

        let (r0, _) = t.handle(&req(0), now);
        assert!(matches!(r0, Some(MavMessage::MISSION_ITEM_INT(d)) if d.seq == 0 && d.x == 0));
        let (r1, _) = t.handle(&req(1), now);
        assert!(matches!(r1, Some(MavMessage::MISSION_ITEM_INT(d)) if d.seq == 1 && d.x == 475_000_000));

        let (_, outcome) = t.handle(&accepted(), now);
        assert!(matches!(outcome, Some(Outcome::Uploaded(i)) if i == items));
    }

    #[test]
    fn download_requests_each_item_and_drops_home() {
        let now = Instant::now();
        let (mut t, first) = Transfer::download(Kind::MAV_MISSION_TYPE_MISSION, T, true, now);
        assert!(matches!(first, MavMessage::MISSION_REQUEST_LIST(_)));

        let count = MavMessage::MISSION_COUNT(apm::MISSION_COUNT_DATA {
            count: 2,
            target_system: 255,
            target_component: 0,
            ..Default::default()
        });
        assert!(matches!(t.handle(&count, now).0, Some(MavMessage::MISSION_REQUEST_INT(r)) if r.seq == 0));

        let item = |seq| {
            let wp = PlanItem::new(MavCmd::MAV_CMD_NAV_WAYPOINT, 1.0 + seq as f64, 2.0, 10.0);
            let MavMessage::MISSION_ITEM_INT(d) = wp.to_wire(seq, T, Kind::MAV_MISSION_TYPE_MISSION) else {
                unreachable!()
            };
            MavMessage::MISSION_ITEM_INT(d)
        };
        assert!(matches!(t.handle(&item(0), now).0, Some(MavMessage::MISSION_REQUEST_INT(r)) if r.seq == 1));
        let (reply, outcome) = t.handle(&item(1), now);
        assert!(matches!(reply, Some(MavMessage::MISSION_ACK(_))));
        assert!(matches!(outcome, Some(Outcome::Downloaded(i)) if i.len() == 1 && i[0].lat == 2.0));
    }

    #[test]
    fn resends_then_gives_up_when_vehicle_is_silent() {
        let now = Instant::now();
        let (mut t, _) = Transfer::download(Kind::MAV_MISSION_TYPE_MISSION, T, false, now);
        for n in 1..=MAX_RETRIES as u32 {
            let (resend, outcome) = t.tick(now + RETRY_AFTER * n);
            assert!(matches!(resend, Some(MavMessage::MISSION_REQUEST_LIST(_))));
            assert!(outcome.is_none());
        }
        let (_, outcome) = t.tick(now + RETRY_AFTER * (MAX_RETRIES as u32 + 1));
        assert!(matches!(outcome, Some(Outcome::Failed(_))));
    }

    #[test]
    fn fence_upload_keeps_its_type_and_has_no_home_slot() {
        let now = Instant::now();
        let fence = Kind::MAV_MISSION_TYPE_FENCE;
        let mut items = Vec::new();
        add_fence_circle(&mut items, true, (47.0, 8.0), 100.0);
        let (mut t, first) = Transfer::upload(items, fence, T, true, now);
        assert!(matches!(first, MavMessage::MISSION_COUNT(c) if c.count == 1 && c.mission_type == fence));

        // A request for the mission list is not for this transfer.
        assert!(t.handle(&req(0), now).0.is_none());
        let fence_req = MavMessage::MISSION_REQUEST_INT(apm::MISSION_REQUEST_INT_DATA {
            seq: 0,
            mission_type: fence,
            ..Default::default()
        });
        let reply = t.handle(&fence_req, now).0;
        assert!(matches!(reply, Some(MavMessage::MISSION_ITEM_INT(d)) if d.mission_type == fence && d.param1 == 100.0));
    }

    #[test]
    fn download_fails_when_the_vehicle_refuses_the_list() {
        let now = Instant::now();
        let rally = Kind::MAV_MISSION_TYPE_RALLY;
        let (mut t, _) = Transfer::download(rally, T, false, now);
        let refused = MavMessage::MISSION_ACK(apm::MISSION_ACK_DATA {
            mavtype: MavMissionResult::MAV_MISSION_UNSUPPORTED,
            mission_type: rally,
            ..Default::default()
        });
        assert!(matches!(t.handle(&refused, now).1, Some(Outcome::Failed(_))));
    }

    #[test]
    fn fence_shapes_split_polygons_by_vertex_count() {
        let mut items = Vec::new();
        add_fence_polygon(&mut items, true, (47.0, 8.0), 0.001);
        add_fence_polygon(&mut items, true, (47.1, 8.0), 0.001);
        add_fence_circle(&mut items, false, (47.0, 8.0), 50.0);
        add_fence_polygon(&mut items, false, (47.0, 8.1), 0.001);
        assert_eq!(
            fence_shapes(&items),
            vec![
                FenceShape::Polygon {
                    inclusion: true,
                    items: 0..4
                },
                FenceShape::Polygon {
                    inclusion: true,
                    items: 4..8
                },
                FenceShape::Circle {
                    inclusion: false,
                    item: 8
                },
                FenceShape::Polygon {
                    inclusion: false,
                    items: 9..13
                },
            ]
        );

        add_fence_vertex(&mut items, 4..8);
        assert!(items[4..9].iter().all(|v| v.params[0] == 5.0));
        assert_eq!(
            fence_shapes(&items)[1],
            FenceShape::Polygon {
                inclusion: true,
                items: 4..9
            }
        );
        assert_eq!(
            fence_shapes(&items)[3],
            FenceShape::Polygon {
                inclusion: false,
                items: 10..14
            }
        );

        remove_fence_vertex(&mut items, 0..4, 1);
        assert_eq!(
            fence_shapes(&items)[0],
            FenceShape::Polygon {
                inclusion: true,
                items: 0..3
            }
        );
        remove_fence_vertex(&mut items, 0..3, 0);
        assert_eq!(
            fence_shapes(&items)[0],
            FenceShape::Polygon {
                inclusion: true,
                items: 0..5
            }
        );
    }
}
