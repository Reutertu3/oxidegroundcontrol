use std::collections::{BTreeMap, HashMap};
use std::time::{Duration, Instant};

use mavlink::dialects::ardupilotmega::{self as apm, MavMessage, MavParamType};

use crate::vehicle::Target;

const RETRY_AFTER: Duration = Duration::from_millis(1000);
const MISSING_BATCH: usize = 10;
const MAX_LIST_RETRIES: u8 = 10;
const MAX_SET_TRIES: u8 = 3;

pub struct Param {
    pub value: f64,
    pub ptype: MavParamType,
}

struct PendingSet {
    value: f64,
    sent: Instant,
    tries: u8,
}

/// Vehicle parameters and the MAVLink parameter protocol.
#[derive(Default)]
pub struct ParamStore {
    pub params: BTreeMap<String, Param>,
    total: u16,
    received: Vec<bool>,
    loading: bool,
    last_rx: Option<Instant>,
    list_retries: u8,
    pending: HashMap<String, PendingSet>,
    /// PX4 packs integer parameters bit-for-bit into the float field; ArduPilot casts them.
    pub bytewise: bool,
}

pub fn decode(raw: f32, ptype: MavParamType, bytewise: bool) -> f64 {
    if !bytewise {
        return raw as f64;
    }
    let bits = raw.to_bits();
    match ptype {
        MavParamType::MAV_PARAM_TYPE_UINT8 => (bits as u8) as f64,
        MavParamType::MAV_PARAM_TYPE_INT8 => (bits as u8 as i8) as f64,
        MavParamType::MAV_PARAM_TYPE_UINT16 => (bits as u16) as f64,
        MavParamType::MAV_PARAM_TYPE_INT16 => (bits as u16 as i16) as f64,
        MavParamType::MAV_PARAM_TYPE_UINT32 => bits as f64,
        MavParamType::MAV_PARAM_TYPE_INT32 => (bits as i32) as f64,
        _ => raw as f64,
    }
}

pub fn encode(value: f64, ptype: MavParamType, bytewise: bool) -> f32 {
    if !bytewise {
        return value as f32;
    }
    let bits = match ptype {
        MavParamType::MAV_PARAM_TYPE_UINT8 => value as u8 as u32,
        MavParamType::MAV_PARAM_TYPE_INT8 => value as i8 as u8 as u32,
        MavParamType::MAV_PARAM_TYPE_UINT16 => value as u16 as u32,
        MavParamType::MAV_PARAM_TYPE_INT16 => value as i16 as u16 as u32,
        MavParamType::MAV_PARAM_TYPE_UINT32 => value as u32,
        MavParamType::MAV_PARAM_TYPE_INT32 => value as i32 as u32,
        _ => return value as f32,
    };
    f32::from_bits(bits)
}

pub fn is_integer(ptype: MavParamType) -> bool {
    !matches!(
        ptype,
        MavParamType::MAV_PARAM_TYPE_REAL32 | MavParamType::MAV_PARAM_TYPE_REAL64
    )
}

impl ParamStore {
    pub fn loading(&self) -> bool {
        self.loading
    }

    /// (received, total)
    pub fn progress(&self) -> (usize, usize) {
        (self.received.iter().filter(|r| **r).count(), self.total as usize)
    }

    pub fn is_pending(&self, name: &str) -> bool {
        self.pending.contains_key(name)
    }

    pub fn request_all(&mut self, target: Target, now: Instant) -> MavMessage {
        self.params.clear();
        self.total = 0;
        self.received.clear();
        self.loading = true;
        self.last_rx = Some(now);
        self.list_retries = 0;
        MavMessage::PARAM_REQUEST_LIST(apm::PARAM_REQUEST_LIST_DATA {
            target_system: target.system,
            target_component: target.component,
        })
    }

    pub fn set(&mut self, target: Target, name: &str, value: f64, now: Instant) -> Option<MavMessage> {
        let ptype = self.params.get(name)?.ptype;
        self.pending.insert(
            name.to_string(),
            PendingSet {
                value,
                sent: now,
                tries: 1,
            },
        );
        Some(param_set(target, name, value, ptype, self.bytewise))
    }

    /// Returns a user-facing note when a pending write was rejected.
    pub fn handle(&mut self, v: &apm::PARAM_VALUE_DATA, now: Instant) -> Option<String> {
        let name = v.param_id.to_str().unwrap_or_default().to_string();
        let value = decode(v.param_value, v.param_type, self.bytewise);
        self.params.insert(
            name.clone(),
            Param {
                value,
                ptype: v.param_type,
            },
        );

        if v.param_count != self.total {
            self.total = v.param_count;
            self.received = vec![false; v.param_count as usize];
        }
        if let Some(slot) = self.received.get_mut(v.param_index as usize) {
            *slot = true;
            self.last_rx = Some(now);
        }
        if self.loading && self.received.iter().all(|r| *r) {
            self.loading = false;
        }

        let pending = self.pending.remove(&name)?;
        let tolerance = if is_integer(v.param_type) {
            0.5
        } else {
            1e-4 * pending.value.abs().max(1.0)
        };
        ((value - pending.value).abs() > tolerance).then(|| format!("{name} rejected by vehicle, value is {value}"))
    }

    /// Re-requests missing parameters and unacknowledged writes. Returns messages to send and notes for the user.
    pub fn tick(&mut self, target: Target, now: Instant) -> (Vec<MavMessage>, Vec<String>) {
        let mut out = Vec::new();
        let mut notes = Vec::new();

        if self.loading && self.last_rx.is_some_and(|t| now - t > RETRY_AFTER) {
            self.list_retries += 1;
            self.last_rx = Some(now);
            if self.list_retries > MAX_LIST_RETRIES {
                self.loading = false;
                let (got, total) = self.progress();
                notes.push(format!("Parameter download incomplete: {got} of {total}"));
            } else if self.total == 0 {
                out.push(MavMessage::PARAM_REQUEST_LIST(apm::PARAM_REQUEST_LIST_DATA {
                    target_system: target.system,
                    target_component: target.component,
                }));
            } else {
                let missing = self
                    .received
                    .iter()
                    .enumerate()
                    .filter(|(_, r)| !**r)
                    .take(MISSING_BATCH);
                out.extend(missing.map(|(index, _)| {
                    MavMessage::PARAM_REQUEST_READ(apm::PARAM_REQUEST_READ_DATA {
                        param_index: index as i16,
                        target_system: target.system,
                        target_component: target.component,
                        param_id: "".into(),
                    })
                }));
            }
        }

        let mut expired = Vec::new();
        for (name, p) in &mut self.pending {
            if now - p.sent <= RETRY_AFTER {
                continue;
            }
            if p.tries >= MAX_SET_TRIES {
                expired.push(name.clone());
                continue;
            }
            p.tries += 1;
            p.sent = now;
            if let Some(param) = self.params.get(name) {
                out.push(param_set(target, name, p.value, param.ptype, self.bytewise));
            }
        }
        for name in expired {
            self.pending.remove(&name);
            notes.push(format!("No response setting {name}"));
        }
        (out, notes)
    }
}

fn param_set(target: Target, name: &str, value: f64, ptype: MavParamType, bytewise: bool) -> MavMessage {
    MavMessage::PARAM_SET(apm::PARAM_SET_DATA {
        param_value: encode(value, ptype, bytewise),
        target_system: target.system,
        target_component: target.component,
        param_id: name.into(),
        param_type: ptype,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    const T: Target = Target {
        system: 1,
        component: 1,
    };

    fn value(name: &str, raw: f32, ptype: MavParamType, index: u16, count: u16) -> apm::PARAM_VALUE_DATA {
        apm::PARAM_VALUE_DATA {
            param_value: raw,
            param_count: count,
            param_index: index,
            param_id: name.into(),
            param_type: ptype,
        }
    }

    #[test]
    fn bytewise_encoding_round_trips_integers() {
        for (v, t) in [
            (-5.0, MavParamType::MAV_PARAM_TYPE_INT8),
            (40000.0, MavParamType::MAV_PARAM_TYPE_UINT16),
            (-123456.0, MavParamType::MAV_PARAM_TYPE_INT32),
        ] {
            assert_eq!(decode(encode(v, t, true), t, true), v);
            assert_eq!(decode(encode(v, t, false), t, false), v);
        }
        // PX4 sends 1 as INT32 bit pattern, which is a tiny denormal as float.
        assert_eq!(decode(f32::from_bits(1), MavParamType::MAV_PARAM_TYPE_INT32, true), 1.0);
    }

    #[test]
    fn requests_only_missing_indices_after_a_gap() {
        let mut s = ParamStore::default();
        let t0 = Instant::now();
        s.request_all(T, t0);
        s.handle(&value("A", 1.0, MavParamType::MAV_PARAM_TYPE_REAL32, 0, 3), t0);
        s.handle(&value("C", 3.0, MavParamType::MAV_PARAM_TYPE_REAL32, 2, 3), t0);
        assert!(s.loading());

        let (out, _) = s.tick(T, t0 + Duration::from_secs(2));
        assert_eq!(out.len(), 1);
        assert!(matches!(&out[0], MavMessage::PARAM_REQUEST_READ(r) if r.param_index == 1));

        s.handle(&value("B", 2.0, MavParamType::MAV_PARAM_TYPE_REAL32, 1, 3), t0);
        assert!(!s.loading());
        assert_eq!(s.progress(), (3, 3));
    }

    #[test]
    fn rejected_write_is_reported() {
        let mut s = ParamStore::default();
        let now = Instant::now();
        s.handle(&value("RATE", 10.0, MavParamType::MAV_PARAM_TYPE_INT32, 0, 1), now);
        assert!(s.set(T, "RATE", 20.0, now).is_some());
        assert!(s.is_pending("RATE"));
        let note = s.handle(&value("RATE", 10.0, MavParamType::MAV_PARAM_TYPE_INT32, 0, 1), now);
        assert!(note.unwrap().contains("rejected"));
        assert!(!s.is_pending("RATE"));
    }
}
