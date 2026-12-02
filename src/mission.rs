use std::time::{Duration, Instant};

use mavlink::dialects::ardupilotmega::{self as apm, MavCmd, MavFrame, MavMessage, MavMissionResult};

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

    fn to_wire(&self, seq: u16, target: Target) -> MavMessage {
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

/// One run of the MAVLink mission protocol.
pub struct Transfer {
    state: State,
    target: Target,
    /// ArduPilot stores the home position as item 0.
    home_slot: bool,
    last_sent: MavMessage,
    last_activity: Instant,
    retries: u8,
}

impl Transfer {
    fn begin(state: State, target: Target, home_slot: bool, first: MavMessage, now: Instant) -> (Self, MavMessage) {
        let t = Self {
            state,
            target,
            home_slot,
            last_sent: first.clone(),
            last_activity: now,
            retries: 0,
        };
        (t, first)
    }

    pub fn upload(items: Vec<PlanItem>, target: Target, home_slot: bool, now: Instant) -> (Self, MavMessage) {
        let mut wire = items;
        if home_slot {
            wire.insert(0, PlanItem::new(MavCmd::MAV_CMD_NAV_WAYPOINT, 0.0, 0.0, 0.0));
        }
        let count = MavMessage::MISSION_COUNT(apm::MISSION_COUNT_DATA {
            count: wire.len() as u16,
            target_system: target.system,
            target_component: target.component,
        });
        Self::begin(State::Upload(wire), target, home_slot, count, now)
    }

    pub fn download(target: Target, home_slot: bool, now: Instant) -> (Self, MavMessage) {
        let req = MavMessage::MISSION_REQUEST_LIST(apm::MISSION_REQUEST_LIST_DATA {
            target_system: target.system,
            target_component: target.component,
        });
        Self::begin(
            State::Download {
                expected: 0,
                items: Vec::new(),
            },
            target,
            home_slot,
            req,
            now,
        )
    }

    pub fn clear(target: Target, now: Instant) -> (Self, MavMessage) {
        let req = MavMessage::MISSION_CLEAR_ALL(apm::MISSION_CLEAR_ALL_DATA {
            target_system: target.system,
            target_component: target.component,
        });
        Self::begin(State::Clear, target, false, req, now)
    }

    pub fn label(&self) -> &'static str {
        match self.state {
            State::Upload(_) => "Uploading mission",
            State::Download { .. } => "Downloading mission",
            State::Clear => "Clearing mission",
        }
    }

    /// Feeds a message from the vehicle. Returns what to send back and, when finished, the outcome.
    // Older firmware still sends the float MISSION_REQUEST; answering with MISSION_ITEM_INT is what the spec asks.
    #[allow(deprecated)]
    pub fn handle(&mut self, msg: &MavMessage, now: Instant) -> (Option<MavMessage>, Option<Outcome>) {
        let (target, home_slot) = (self.target, self.home_slot);
        let mut reply = None;
        let mut outcome = None;
        match (&mut self.state, msg) {
            (State::Upload(wire), MavMessage::MISSION_REQUEST_INT(apm::MISSION_REQUEST_INT_DATA { seq, .. }))
            | (State::Upload(wire), MavMessage::MISSION_REQUEST(apm::MISSION_REQUEST_DATA { seq, .. })) => {
                if let Some(item) = wire.get(*seq as usize) {
                    reply = Some(item.to_wire(*seq, target));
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
                    reply = Some(ack(target));
                    outcome = Some(Outcome::Downloaded(Vec::new()));
                } else {
                    reply = Some(request(target, 0));
                }
            }
            (State::Download { expected, items }, MavMessage::MISSION_ITEM_INT(d)) if d.seq as usize == items.len() => {
                items.push(PlanItem::from_wire(d));
                if items.len() == *expected as usize {
                    let items = std::mem::take(items);
                    reply = Some(ack(target));
                    outcome = Some(Outcome::Downloaded(user_items(home_slot, items)));
                } else {
                    reply = Some(request(target, items.len() as u16));
                }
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

fn request(target: Target, seq: u16) -> MavMessage {
    MavMessage::MISSION_REQUEST_INT(apm::MISSION_REQUEST_INT_DATA {
        seq,
        target_system: target.system,
        target_component: target.component,
    })
}

fn ack(target: Target) -> MavMessage {
    MavMessage::MISSION_ACK(apm::MISSION_ACK_DATA {
        target_system: target.system,
        target_component: target.component,
        mavtype: MavMissionResult::MAV_MISSION_ACCEPTED,
    })
}

fn user_items(home_slot: bool, mut items: Vec<PlanItem>) -> Vec<PlanItem> {
    if home_slot && !items.is_empty() {
        items.remove(0);
    }
    items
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
        })
    }

    fn accepted() -> MavMessage {
        MavMessage::MISSION_ACK(apm::MISSION_ACK_DATA {
            target_system: 255,
            target_component: 0,
            mavtype: MavMissionResult::MAV_MISSION_ACCEPTED,
        })
    }

    #[test]
    fn upload_with_home_slot_sends_dummy_home_first() {
        let now = Instant::now();
        let items = vec![PlanItem::new(MavCmd::MAV_CMD_NAV_WAYPOINT, 47.5, 8.5, 30.0)];
        let (mut t, first) = Transfer::upload(items.clone(), T, true, now);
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
        let (mut t, first) = Transfer::download(T, true, now);
        assert!(matches!(first, MavMessage::MISSION_REQUEST_LIST(_)));

        let count = MavMessage::MISSION_COUNT(apm::MISSION_COUNT_DATA {
            count: 2,
            target_system: 255,
            target_component: 0,
        });
        assert!(matches!(t.handle(&count, now).0, Some(MavMessage::MISSION_REQUEST_INT(r)) if r.seq == 0));

        let item = |seq| {
            let wp = PlanItem::new(MavCmd::MAV_CMD_NAV_WAYPOINT, 1.0 + seq as f64, 2.0, 10.0);
            let MavMessage::MISSION_ITEM_INT(d) = wp.to_wire(seq, T) else {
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
        let (mut t, _) = Transfer::download(T, false, now);
        for n in 1..=MAX_RETRIES as u32 {
            let (resend, outcome) = t.tick(now + RETRY_AFTER * n);
            assert!(matches!(resend, Some(MavMessage::MISSION_REQUEST_LIST(_))));
            assert!(outcome.is_none());
        }
        let (_, outcome) = t.tick(now + RETRY_AFTER * (MAX_RETRIES as u32 + 1));
        assert!(matches!(outcome, Some(Outcome::Failed(_))));
    }
}
