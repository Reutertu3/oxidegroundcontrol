//! Onboard log listing and download (LOG_REQUEST_LIST / LOG_REQUEST_DATA), with gap recovery.

use std::collections::{BTreeMap, VecDeque};
use std::path::PathBuf;
use std::time::{Duration, Instant};

use mavlink::dialects::ardupilotmega::{self as apm, MavMessage};

use crate::vehicle::Target;

const CHUNK: usize = 90;
const LIST_TIMEOUT: Duration = Duration::from_secs(3);
const GAP_TIMEOUT: Duration = Duration::from_millis(500);
/// Re-requests without any new data before the download fails.
const MAX_STALLS: u8 = 20;

pub struct LogEntry {
    pub id: u16,
    pub size: u32,
    /// Seconds since 1970, or 0 when the vehicle has no clock.
    pub time_utc: u32,
}

pub struct Download {
    pub id: u16,
    pub path: PathBuf,
    data: Vec<u8>,
    have: Vec<bool>,
    received: usize,
    last_rx: Instant,
    stalls: u8,
}

impl Download {
    pub fn progress(&self) -> f32 {
        self.received as f32 / self.have.len().max(1) as f32
    }
}

#[derive(Default)]
pub struct Logs {
    pub entries: BTreeMap<u16, LogEntry>,
    pub listing: Option<Instant>,
    pub download: Option<Download>,
    /// Logs to download after `download`.
    pub queue: VecDeque<(u16, PathBuf)>,
    saved: Vec<PathBuf>,
    /// Outcome of the last download, for the UI.
    pub result: Option<Result<String, String>>,
}

fn request_data(t: Target, id: u16, ofs: u32, count: u32) -> MavMessage {
    MavMessage::LOG_REQUEST_DATA(apm::LOG_REQUEST_DATA_DATA {
        ofs,
        count,
        id,
        target_system: t.system,
        target_component: t.component,
    })
}

fn request_end(t: Target) -> MavMessage {
    MavMessage::LOG_REQUEST_END(apm::LOG_REQUEST_END_DATA {
        target_system: t.system,
        target_component: t.component,
    })
}

impl Logs {
    pub fn request_list(&mut self, t: Target, now: Instant) -> MavMessage {
        self.entries.clear();
        self.listing = Some(now);
        MavMessage::LOG_REQUEST_LIST(apm::LOG_REQUEST_LIST_DATA {
            start: 0,
            end: u16::MAX,
            target_system: t.system,
            target_component: t.component,
        })
    }

    /// Downloads the logs one after the other.
    pub fn start(&mut self, t: Target, jobs: Vec<(u16, PathBuf)>, now: Instant) -> Option<MavMessage> {
        self.result = None;
        self.saved.clear();
        self.queue = jobs.into();
        self.next(t, now)
    }

    fn next(&mut self, t: Target, now: Instant) -> Option<MavMessage> {
        while let Some((id, path)) = self.queue.pop_front() {
            let Some(size) = self.entries.get(&id).map(|e| e.size as usize) else {
                continue;
            };
            self.download = Some(Download {
                id,
                path,
                data: vec![0; size],
                have: vec![false; size.div_ceil(CHUNK)],
                received: 0,
                last_rx: now,
                stalls: 0,
            });
            if size > 0 {
                return Some(request_data(t, id, 0, u32::MAX));
            }
            self.save()?;
        }
        None
    }

    /// Erases all logs on the vehicle. The log protocol cannot erase one log.
    pub fn erase(&mut self, t: Target) -> MavMessage {
        self.entries.clear();
        self.result = Some(Ok(
            "The vehicle erases the logs in the background. This can take a minute or more. \
             Keep it powered, then press Refresh list."
                .into(),
        ));
        MavMessage::LOG_ERASE(apm::LOG_ERASE_DATA {
            target_system: t.system,
            target_component: t.component,
        })
    }

    pub fn cancel(&mut self, t: Target) -> MavMessage {
        self.download = None;
        self.queue.clear();
        self.result = Some(Err("Download cancelled".into()));
        request_end(t)
    }

    /// Writes the finished download to its file. `None` when the write fails: the queue then stops.
    fn save(&mut self) -> Option<()> {
        let d = self.download.take()?;
        if let Err(e) = std::fs::write(&d.path, &d.data) {
            self.queue.clear();
            self.result = Some(Err(format!("Could not save the log: {e}")));
            return None;
        }
        self.saved.push(d.path);
        self.result = Some(Ok(match self.saved.as_slice() {
            [one] => format!("Log saved to {}", one.display()),
            [.., last] => format!(
                "{} logs saved to {}",
                self.saved.len(),
                last.parent().unwrap_or(last).display()
            ),
            [] => unreachable!(),
        }));
        Some(())
    }

    fn finish(&mut self, t: Target, now: Instant) -> MavMessage {
        self.save()
            .and_then(|()| self.next(t, now))
            .unwrap_or_else(|| request_end(t))
    }

    pub fn handle(&mut self, msg: &MavMessage, t: Target, now: Instant) -> Option<MavMessage> {
        match msg {
            MavMessage::LOG_ENTRY(e) => {
                if e.num_logs > 0 {
                    self.entries.insert(
                        e.id,
                        LogEntry {
                            id: e.id,
                            size: e.size,
                            time_utc: e.time_utc,
                        },
                    );
                }
                if e.num_logs == 0 || self.entries.len() >= e.num_logs as usize {
                    self.listing = None;
                }
                None
            }
            MavMessage::LOG_DATA(d) => {
                let dl = self.download.as_mut().filter(|dl| dl.id == d.id)?;
                let ofs = d.ofs as usize;
                let count = (d.count as usize).min(CHUNK);
                if !ofs.is_multiple_of(CHUNK) || ofs + count > dl.data.len() {
                    return None;
                }
                let i = ofs / CHUNK;
                if !dl.have[i] {
                    dl.data[ofs..ofs + count].copy_from_slice(&d.data[..count]);
                    dl.have[i] = true;
                    dl.received += 1;
                    dl.stalls = 0;
                }
                dl.last_rx = now;
                (dl.received == dl.have.len()).then(|| self.finish(t, now))
            }
            _ => None,
        }
    }

    pub fn tick(&mut self, t: Target, now: Instant) -> Option<MavMessage> {
        if self.listing.is_some_and(|at| now - at > LIST_TIMEOUT) {
            self.listing = None;
        }
        let dl = self.download.as_mut()?;
        if now - dl.last_rx < GAP_TIMEOUT {
            return None;
        }
        dl.stalls += 1;
        if dl.stalls > MAX_STALLS {
            self.download = None;
            self.queue.clear();
            self.result = Some(Err("The vehicle stopped sending the log".into()));
            return Some(request_end(t));
        }
        dl.last_rx = now;
        let first = dl.have.iter().position(|h| !h)?;
        let run = dl.have[first..].iter().take_while(|h| !**h).count();
        let ofs = first * CHUNK;
        let count = (run * CHUNK).min(dl.data.len() - ofs);
        Some(request_data(t, dl.id, ofs as u32, count as u32))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const T: Target = Target {
        system: 1,
        component: 1,
    };

    fn entry(id: u16, size: u32, num_logs: u16) -> MavMessage {
        MavMessage::LOG_ENTRY(apm::LOG_ENTRY_DATA {
            id,
            size,
            num_logs,
            last_log_num: num_logs,
            time_utc: 0,
        })
    }

    fn chunk(log: &[u8], i: usize) -> MavMessage {
        let ofs = i * CHUNK;
        let part = &log[ofs..(ofs + CHUNK).min(log.len())];
        let mut data = [0u8; 90];
        data[..part.len()].copy_from_slice(part);
        MavMessage::LOG_DATA(apm::LOG_DATA_DATA {
            ofs: ofs as u32,
            id: 7,
            count: part.len() as u8,
            data,
        })
    }

    #[test]
    fn download_recovers_a_lost_chunk_and_saves_the_file() {
        let log: Vec<u8> = (0..1000u32).map(|i| (i * 13) as u8).collect();
        let path = std::env::temp_dir().join(format!("oxide-log-test-{}.bin", std::process::id()));
        let now = Instant::now();
        let mut logs = Logs::default();
        logs.request_list(T, now);
        logs.handle(&entry(7, log.len() as u32, 1), T, now);
        assert!(logs.listing.is_none());
        assert!(logs.start(T, vec![(7, path.clone())], now).is_some());

        let chunks = log.len().div_ceil(CHUNK);
        for i in (0..chunks).filter(|&i| i != 4) {
            assert!(logs.handle(&chunk(&log, i), T, now).is_none());
        }
        let retry = logs.tick(T, now + GAP_TIMEOUT).expect("gap is requested again");
        assert!(matches!(retry, MavMessage::LOG_REQUEST_DATA(r) if r.ofs == 360 && r.count == 90));
        let end = logs.handle(&chunk(&log, 4), T, now + GAP_TIMEOUT);
        assert!(matches!(end, Some(MavMessage::LOG_REQUEST_END(_))));
        assert!(matches!(logs.result, Some(Ok(_))));
        assert_eq!(std::fs::read(&path).unwrap(), log);
        std::fs::remove_file(path).unwrap();
    }

    #[test]
    fn silent_vehicle_fails_the_download() {
        let now = Instant::now();
        let mut logs = Logs::default();
        logs.handle(&entry(1, 500, 1), T, now);
        logs.start(T, vec![(1, std::env::temp_dir().join("unused.bin"))], now);
        let mut t = now;
        for _ in 0..=MAX_STALLS {
            t += GAP_TIMEOUT;
            logs.tick(T, t);
        }
        assert!(logs.download.is_none());
        assert!(matches!(logs.result, Some(Err(_))));
    }

    #[test]
    fn queued_logs_download_one_after_the_other() {
        let dir = std::env::temp_dir().join(format!("oxide-logs-test-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let a: Vec<u8> = (0..150u32).map(|i| i as u8).collect();
        let now = Instant::now();
        let mut logs = Logs::default();
        logs.handle(&entry(7, a.len() as u32, 3), T, now);
        logs.handle(&entry(8, 0, 3), T, now);
        logs.handle(&entry(9, 10, 3), T, now);
        let jobs = [7, 8, 9].map(|id| (id, dir.join(format!("{id}.bin")))).to_vec();
        assert!(matches!(logs.start(T, jobs, now), Some(MavMessage::LOG_REQUEST_DATA(r)) if r.id == 7));
        logs.handle(&chunk(&a, 0), T, now);
        // Log 8 is empty: it is saved at once and log 9 is requested next.
        let next = logs.handle(&chunk(&a, 1), T, now);
        assert!(matches!(next, Some(MavMessage::LOG_REQUEST_DATA(r)) if r.id == 9));
        assert_eq!(std::fs::read(dir.join("7.bin")).unwrap(), a);
        assert!(std::fs::read(dir.join("8.bin")).unwrap().is_empty());
        assert!(matches!(logs.cancel(T), MavMessage::LOG_REQUEST_END(_)));
        assert!(logs.queue.is_empty() && logs.download.is_none());
        std::fs::remove_dir_all(dir).unwrap();
    }
}
