//! MAVLink FTP (FILE_TRANSFER_PROTOCOL): reads one file from the vehicle.

use std::time::{Duration, Instant};

use mavlink::dialects::ardupilotmega::{FILE_TRANSFER_PROTOCOL_DATA, MavMessage};

use crate::vehicle::Target;

const TIMEOUT: Duration = Duration::from_secs(1);
const TRIES: u8 = 5;
const DATA: usize = 239;
/// Files larger than this are refused: the documentation files are much smaller.
const MAX_SIZE: u32 = 4 << 20;

const TERMINATE: u8 = 1;
const OPEN_READ: u8 = 4;
const READ: u8 = 5;
const ACK: u8 = 128;
const NAK: u8 = 129;
const ERROR_EOF: u8 = 6;

/// One file transfer, from open to the last byte.
pub struct Read {
    path: String,
    target: Target,
    seq: u16,
    session: u8,
    opcode: u8,
    size: u32,
    data: Vec<u8>,
    sent: Instant,
    tries: u8,
}

/// What the transfer does next: messages to send, and the file or an error when it ends.
pub type Step = (Vec<MavMessage>, Option<Result<Vec<u8>, String>>);

impl Read {
    /// Starts to read `path` (for example "etc/extras/component_general.json.xz").
    pub fn start(path: &str, target: Target, now: Instant) -> (Self, MavMessage) {
        let read = Self {
            path: path.to_string(),
            target,
            seq: 0,
            session: 0,
            opcode: OPEN_READ,
            size: 0,
            data: Vec::new(),
            sent: now,
            tries: 0,
        };
        let first = read.request();
        (read, first)
    }

    fn request(&self) -> MavMessage {
        let mut payload = [0u8; 251];
        payload[..2].copy_from_slice(&self.seq.to_le_bytes());
        payload[2] = self.session;
        payload[3] = self.opcode;
        let data: &[u8] = match self.opcode {
            OPEN_READ => self.path.as_bytes(),
            _ => &[],
        };
        let n = data.len().min(DATA);
        payload[4] = if self.opcode == READ { DATA as u8 } else { n as u8 };
        payload[8..12].copy_from_slice(&(self.data.len() as u32).to_le_bytes());
        payload[12..12 + n].copy_from_slice(&data[..n]);
        MavMessage::FILE_TRANSFER_PROTOCOL(FILE_TRANSFER_PROTOCOL_DATA {
            target_network: 0,
            target_system: self.target.system,
            target_component: self.target.component,
            payload,
        })
    }

    fn next(&mut self, opcode: u8, now: Instant) -> MavMessage {
        self.seq = self.seq.wrapping_add(1);
        self.opcode = opcode;
        self.sent = now;
        self.tries = 0;
        self.request()
    }

    /// Closes the session and returns the end of the transfer.
    fn finish(&mut self, result: Result<Vec<u8>, String>, now: Instant) -> Step {
        let close = (self.opcode != OPEN_READ).then(|| self.next(TERMINATE, now));
        (close.into_iter().collect(), Some(result))
    }

    pub fn handle(&mut self, msg: &MavMessage, now: Instant) -> Step {
        let MavMessage::FILE_TRANSFER_PROTOCOL(m) = msg else {
            return (Vec::new(), None);
        };
        let p = &m.payload;
        let seq = u16::from_le_bytes([p[0], p[1]]);
        let (opcode, size, req_opcode) = (p[3], (p[4] as usize).min(DATA), p[5]);
        if seq != self.seq.wrapping_add(1) || req_opcode != self.opcode || self.opcode == TERMINATE {
            return (Vec::new(), None);
        }
        let data = &p[12..12 + size];
        match (opcode, self.opcode) {
            (NAK, READ) if data.first() == Some(&ERROR_EOF) => {
                let file = std::mem::take(&mut self.data);
                self.finish(Ok(file), now)
            }
            (NAK, _) => {
                let why = format!(
                    "The vehicle could not read {} (FTP error {:?})",
                    self.path,
                    data.first()
                );
                self.finish(Err(why), now)
            }
            (ACK, OPEN_READ) => {
                self.session = p[2];
                self.size = data
                    .get(..4)
                    .map_or(0, |b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]));
                if self.size > MAX_SIZE {
                    self.opcode = READ;
                    return self.finish(Err(format!("{} is too large", self.path)), now);
                }
                (vec![self.next(READ, now)], None)
            }
            (ACK, READ) => {
                if size == 0 {
                    let file = std::mem::take(&mut self.data);
                    return self.finish(Ok(file), now);
                }
                self.data.extend_from_slice(data);
                if self.size > 0 && self.data.len() >= self.size as usize {
                    let file = std::mem::take(&mut self.data);
                    return self.finish(Ok(file), now);
                }
                (vec![self.next(READ, now)], None)
            }
            _ => (Vec::new(), None),
        }
    }

    /// Sends the request again when no reply came, and fails after some tries.
    pub fn tick(&mut self, now: Instant) -> Step {
        if now - self.sent < TIMEOUT {
            return (Vec::new(), None);
        }
        self.tries += 1;
        if self.tries >= TRIES {
            let why = format!("The vehicle did not answer the file transfer of {}", self.path);
            return self.finish(Err(why), now);
        }
        self.sent = now;
        (vec![self.request()], None)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const T: Target = Target {
        system: 1,
        component: 1,
    };

    /// A vehicle that serves one file, as PX4 does.
    fn reply(request: &MavMessage, file: &[u8]) -> MavMessage {
        let MavMessage::FILE_TRANSFER_PROTOCOL(r) = request else {
            panic!("not FTP")
        };
        let p = &r.payload;
        let mut out = [0u8; 251];
        let seq = u16::from_le_bytes([p[0], p[1]]).wrapping_add(1);
        out[..2].copy_from_slice(&seq.to_le_bytes());
        out[2] = 3;
        out[5] = p[3];
        let offset = u32::from_le_bytes([p[8], p[9], p[10], p[11]]) as usize;
        let data: Vec<u8> = match p[3] {
            OPEN_READ => {
                assert_eq!(&p[12..12 + p[4] as usize], b"etc/x.json");
                (file.len() as u32).to_le_bytes().to_vec()
            }
            READ if offset >= file.len() => {
                out[3] = NAK;
                vec![ERROR_EOF]
            }
            READ => {
                assert_eq!(p[2], 3, "the session of the open");
                file[offset..(offset + DATA).min(file.len())].to_vec()
            }
            _ => Vec::new(),
        };
        if out[3] == 0 {
            out[3] = ACK;
        }
        out[4] = data.len() as u8;
        out[12..12 + data.len()].copy_from_slice(&data);
        MavMessage::FILE_TRANSFER_PROTOCOL(FILE_TRANSFER_PROTOCOL_DATA {
            target_network: 0,
            target_system: 255,
            target_component: 190,
            payload: out,
        })
    }

    #[test]
    fn reads_a_file_and_recovers_a_lost_reply() {
        let file: Vec<u8> = (0..1000u32).map(|i| (i * 7) as u8).collect();
        let now = Instant::now();
        let (mut read, mut request) = Read::start("etc/x.json", T, now);
        let mut lost = false;
        for _ in 0..20 {
            let mut answer = reply(&request, &file);
            if !lost && read.data.len() > 400 {
                // The reply is lost: the same request goes again after the timeout.
                lost = true;
                let (again, done) = read.tick(now + TIMEOUT);
                assert!(done.is_none());
                assert_eq!(format!("{:?}", again[0]), format!("{request:?}"));
                answer = reply(&again[0], &file);
            }
            let (msgs, done) = read.handle(&answer, now);
            if let Some(result) = done {
                assert_eq!(result, Ok(file));
                assert!(matches!(&msgs[..], [MavMessage::FILE_TRANSFER_PROTOCOL(m)] if m.payload[3] == TERMINATE));
                return;
            }
            request = msgs.into_iter().next().expect("next request");
        }
        panic!("the transfer did not end");
    }

    #[test]
    fn a_silent_vehicle_fails_the_transfer() {
        let now = Instant::now();
        let (mut read, _) = Read::start("etc/x.json", T, now);
        let mut t = now;
        for _ in 1..TRIES {
            t += TIMEOUT;
            assert!(read.tick(t).1.is_none());
        }
        assert!(matches!(read.tick(t + TIMEOUT).1, Some(Err(_))));
    }
}
