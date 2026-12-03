//! Spoken announcements with the speech tool of the operating system: speech-dispatcher or eSpeak NG on Linux,
//! `say` on macOS, System.Speech on Windows. Without a tool, the announcements are silent.

use std::collections::BTreeMap;
use std::io::Write;
use std::process::{Command, Stdio};
use std::sync::mpsc;
use std::time::{Duration, Instant};

use mavlink::dialects::ardupilotmega::MavSeverity;

use crate::vehicle::Vehicle;

/// Phrases that wait while one is spoken. More are dropped, so that the speech does not fall behind.
const QUEUE: usize = 4;
/// The same phrase is not spoken again within this time.
const REPEAT: Duration = Duration::from_secs(10);
/// Longer vehicle messages are cut, so that one message does not block the others.
const MAX_CHARS: usize = 100;
const BATTERY_LOW: u8 = 20;
const BATTERY_CRITICAL: u8 = 10;

pub struct Speech {
    /// The tool that speaks, `None` when the system has none.
    pub tool: Option<&'static str>,
    tx: Option<mpsc::SyncSender<String>>,
    said: BTreeMap<String, Instant>,
}

impl Speech {
    pub fn start() -> Self {
        let tool = find_tool();
        let tx = tool.map(|tool| {
            let (tx, rx) = mpsc::sync_channel::<String>(QUEUE);
            std::thread::spawn(move || speak_loop(tool, rx));
            tx
        });
        Self {
            tool,
            tx,
            said: BTreeMap::new(),
        }
    }

    pub fn say(&mut self, text: &str) {
        let Some(tx) = &self.tx else { return };
        let now = Instant::now();
        self.said.retain(|_, at| now - *at < REPEAT);
        if self.said.contains_key(text) {
            return;
        }
        self.said.insert(text.to_string(), now);
        let _ = tx.try_send(text.to_string());
    }
}

fn find_tool() -> Option<&'static str> {
    let candidates: &[&'static str] = if cfg!(windows) {
        &["powershell"]
    } else if cfg!(target_os = "macos") {
        &["say"]
    } else {
        &["spd-say", "espeak-ng", "espeak"]
    };
    candidates.iter().copied().find(|tool| on_path(tool))
}

fn on_path(tool: &str) -> bool {
    let exe = if cfg!(windows) {
        format!("{tool}.exe")
    } else {
        tool.to_string()
    };
    std::env::var_os("PATH").is_some_and(|path| std::env::split_paths(&path).any(|dir| dir.join(&exe).is_file()))
}

/// Speaks one phrase after the other.
fn speak_loop(tool: &'static str, rx: mpsc::Receiver<String>) {
    if tool == "powershell" {
        return speak_windows(rx);
    }
    for text in rx {
        let mut cmd = Command::new(tool);
        // spd-say returns at once unless it waits for the end of the phrase.
        if tool == "spd-say" {
            cmd.arg("--wait");
        }
        let _ = cmd
            .arg("--")
            .arg(&text)
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .status();
    }
}

/// One PowerShell process for all phrases: a new process for each phrase takes about one second to start.
fn speak_windows(rx: mpsc::Receiver<String>) {
    let mut cmd = Command::new("powershell");
    cmd.args(["-NoProfile", "-NonInteractive", "-Command", "-"])
        .stdin(Stdio::piped())
        .stdout(Stdio::null())
        .stderr(Stdio::null());
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        const CREATE_NO_WINDOW: u32 = 0x0800_0000;
        cmd.creation_flags(CREATE_NO_WINDOW);
    }
    let Ok(mut child) = cmd.spawn() else { return };
    let Some(mut stdin) = child.stdin.take() else { return };
    let setup = "Add-Type -AssemblyName System.Speech; \
                 $s = New-Object System.Speech.Synthesis.SpeechSynthesizer\n";
    if stdin.write_all(setup.as_bytes()).is_err() {
        return;
    }
    for text in rx {
        let line = format!("$s.Speak('{}')\n", text.replace('\'', "''").replace(['\r', '\n'], " "));
        if stdin.write_all(line.as_bytes()).and_then(|_| stdin.flush()).is_err() {
            return;
        }
    }
}

/// What is announced of a vehicle, as last seen.
#[derive(Clone, PartialEq)]
pub struct Seen {
    armed: bool,
    mode: String,
    connected: bool,
    battery: Option<u8>,
    /// Time of the newest message that was looked at.
    message: Option<Instant>,
}

impl Seen {
    pub fn of(v: &Vehicle) -> Self {
        Self {
            armed: v.armed,
            mode: v.mode_name(),
            connected: v.connected(),
            battery: v.battery_pct,
            message: v.messages.back().map(|m| m.at),
        }
    }
}

/// The phrases for the changes of a vehicle from `before` to now. `name` goes in front when there are more
/// vehicles, for example "Vehicle 2".
pub fn changes(before: &Seen, v: &Vehicle, name: Option<&str>) -> Vec<String> {
    let now = Seen::of(v);
    let mut out = Vec::new();
    if now.connected != before.connected {
        out.push(if now.connected { "Link regained" } else { "Link lost" }.to_string());
    }
    if now.connected {
        if now.armed != before.armed {
            out.push(if now.armed { "Armed" } else { "Disarmed" }.to_string());
        }
        if now.mode != before.mode {
            out.push(format!("{} mode", now.mode));
        }
        if let (Some(b), Some(prev)) = (now.battery, before.battery) {
            if b < BATTERY_CRITICAL && prev >= BATTERY_CRITICAL {
                out.push(format!("Battery critical, {b} percent"));
            } else if b < BATTERY_LOW && prev >= BATTERY_LOW {
                out.push(format!("Battery low, {b} percent"));
            }
        }
    }
    let new = v.messages.iter().filter(|m| before.message.is_none_or(|t| m.at > t));
    for m in new.filter(|m| m.severity as u8 <= MavSeverity::MAV_SEVERITY_WARNING as u8) {
        out.push(m.text.chars().take(MAX_CHARS).collect());
    }
    match name {
        Some(name) => out.into_iter().map(|p| format!("{name}, {p}")).collect(),
        None => out,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn announces_changes_once() {
        let mut v = Vehicle {
            battery_pct: Some(25),
            ..Default::default()
        };
        let before = Seen::of(&v);
        assert!(changes(&before, &v, None).is_empty());

        v.armed = true;
        v.battery_pct = Some(18);
        v.log(MavSeverity::MAV_SEVERITY_INFO, "Mission started");
        v.log(MavSeverity::MAV_SEVERITY_ERROR, "PreArm: Compass not calibrated");
        let said = changes(&before, &v, Some("Vehicle 2"));
        // A vehicle without heartbeat is not connected: only the error is spoken, not arming or battery.
        assert_eq!(said, ["Vehicle 2, PreArm: Compass not calibrated"]);

        let seen = Seen::of(&v);
        assert!(changes(&seen, &v, None).is_empty(), "nothing new");
        v.log(MavSeverity::MAV_SEVERITY_WARNING, "x".repeat(300));
        assert_eq!(changes(&seen, &v, None), ["x".repeat(MAX_CHARS)]);

        // With a heartbeat: the link comes back, and arming and the battery threshold are spoken.
        let seen = Seen::of(&v);
        v.last_heartbeat = Some(Instant::now());
        v.armed = false;
        let said = changes(&seen, &v, None);
        assert_eq!(said, ["Link regained", "Disarmed"]);
        let seen = Seen::of(&v);
        v.battery_pct = Some(9);
        assert_eq!(changes(&seen, &v, None), ["Battery critical, 9 percent"]);
    }

    #[test]
    fn no_tool_means_silence() {
        let mut s = Speech {
            tool: None,
            tx: None,
            said: BTreeMap::new(),
        };
        s.say("Armed");
        assert!(s.said.is_empty());
    }
}
