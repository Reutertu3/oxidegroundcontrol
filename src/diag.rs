//! Diagnostic log: the messages of Oxide and the warnings of its libraries, for bug reports.
//!
//! A `log` backend keeps the last [`CAPACITY`] entries in memory. Oxide logs from level Info, the libraries
//! (egui, wgpu, winit, GStreamer bindings) from Warn. A recording writes each entry also to a file. A bug report is
//! one text file: the system, the settings without passwords, then all entries in memory.

use std::collections::VecDeque;
use std::fs::File;
use std::io::{BufWriter, Write};
use std::path::PathBuf;
use std::sync::{Mutex, MutexGuard};

use log::{Level, LevelFilter, Log, Metadata, Record};

/// Entries in memory. At about 100 bytes each, 1 MB.
pub const CAPACITY: usize = 10_000;

#[derive(Clone)]
pub struct Entry {
    pub at: chrono::DateTime<chrono::Local>,
    pub level: Level,
    /// The module, for example `oxide_gcs::comms` or `wgpu_core::device`.
    pub target: String,
    pub text: String,
}

impl Entry {
    pub fn line(&self) -> String {
        format!(
            "{} {:5} {}: {}",
            self.at.format("%Y-%m-%d %H:%M:%S%.3f"),
            self.level,
            self.target,
            self.text
        )
    }
}

#[derive(Default)]
struct State {
    entries: VecDeque<Entry>,
    /// Entries since the start, also those no longer in memory: a viewer uses it to see that new ones came.
    total: u64,
    recording: Option<(PathBuf, BufWriter<File>)>,
}

static STATE: Mutex<State> = Mutex::new(State {
    entries: VecDeque::new(),
    total: 0,
    recording: None,
});

fn state() -> MutexGuard<'static, State> {
    STATE.lock().unwrap_or_else(std::sync::PoisonError::into_inner)
}

struct Logger;

static LOGGER: Logger = Logger;

impl Log for Logger {
    fn enabled(&self, m: &Metadata) -> bool {
        m.level() <= max_level(m.target())
    }

    fn log(&self, r: &Record) {
        if !self.enabled(r.metadata()) {
            return;
        }
        let entry = Entry {
            at: chrono::Local::now(),
            level: r.level(),
            target: r.target().to_owned(),
            // One line for each entry: the viewer and the files have one entry in each line.
            text: r.args().to_string().replace(['\n', '\t'], " "),
        };
        // A debug build shows all on the terminal, as logcat does.
        if entry.level <= Level::Warn || cfg!(debug_assertions) {
            eprintln!("{}", entry.line());
        }
        push(entry);
    }

    fn flush(&self) {
        if let Some((_, file)) = &mut state().recording {
            let _ = file.flush();
        }
    }
}

fn max_level(target: &str) -> Level {
    if target.starts_with("oxide_gcs") {
        Level::Info
    } else {
        Level::Warn
    }
}

fn push(entry: Entry) {
    let mut s = state();
    if let Some((_, file)) = &mut s.recording {
        let _ = writeln!(file, "{}", entry.line());
        // A crash must not lose the last lines; warnings are rare.
        if entry.level <= Level::Warn {
            let _ = file.flush();
        }
    }
    s.entries.push_back(entry);
    s.total += 1;
    if s.entries.len() > CAPACITY {
        s.entries.pop_front();
    }
}

/// Installs the logger and a panic hook that logs the panic before the default output.
pub fn init() {
    if log::set_logger(&LOGGER).is_ok() {
        log::set_max_level(LevelFilter::Info);
    }
    let default = std::panic::take_hook();
    std::panic::set_hook(Box::new(move |info| {
        let at = info
            .location()
            .map(|l| format!(" at {}:{}", l.file(), l.line()))
            .unwrap_or_default();
        log::error!(target: "oxide_gcs::panic", "{}{at}", panic_text(info));
        LOGGER.flush();
        default(info);
    }));
}

fn panic_text(info: &std::panic::PanicHookInfo) -> String {
    let payload = info.payload();
    payload
        .downcast_ref::<&str>()
        .map(|s| s.to_string())
        .or_else(|| payload.downcast_ref::<String>().cloned())
        .unwrap_or_else(|| "panic".into())
}

/// The entries in memory, oldest first, and the count since the start.
pub fn entries() -> (Vec<Entry>, u64) {
    let s = state();
    (s.entries.iter().cloned().collect(), s.total)
}

/// The count of entries since the start.
pub fn total() -> u64 {
    state().total
}

/// Removes the entries in memory. A recording continues.
pub fn clear() {
    state().entries.clear();
}

/// `XDG_DATA_HOME/oxide-gcs` (Linux), `%APPDATA%\oxide-gcs` (Windows).
pub fn data_dir() -> Option<PathBuf> {
    let base = std::env::var_os("XDG_DATA_HOME")
        .map(PathBuf::from)
        .or_else(|| std::env::var_os("APPDATA").map(PathBuf::from))
        .or_else(|| std::env::var_os("HOME").map(|h| PathBuf::from(h).join(".local/share")))?;
    Some(base.join("oxide-gcs"))
}

/// The file of the running recording.
pub fn recording() -> Option<PathBuf> {
    state().recording.as_ref().map(|(p, _)| p.clone())
}

/// Starts a recording in `data_dir()/logs` with the entries in memory, or stops it.
pub fn set_recording(on: bool) -> Result<Option<PathBuf>, String> {
    let mut s = state();
    if !on {
        if let Some((path, mut file)) = s.recording.take() {
            let _ = file.flush();
            drop(s);
            log::info!("Recording stopped: {}", path.display());
        }
        return Ok(None);
    }
    if let Some((path, _)) = &s.recording {
        return Ok(Some(path.clone()));
    }
    let dir = data_dir()
        .ok_or("No data folder (HOME or APPDATA is not set).")?
        .join("logs");
    std::fs::create_dir_all(&dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    let path = dir.join(format!(
        "oxide-gcs-{}.log",
        chrono::Local::now().format("%Y%m%d-%H%M%S")
    ));
    let file = File::create(&path).map_err(|e| format!("{}: {e}", path.display()))?;
    let mut file = BufWriter::new(file);
    let _ = writeln!(file, "{}", system_text());
    for e in &s.entries {
        let _ = writeln!(file, "{}", e.line());
    }
    s.recording = Some((path.clone(), file));
    drop(s);
    log::info!("Recording started: {}", path.display());
    Ok(Some(path))
}

/// Version, system and environment, for the top of a log file or a bug report.
pub fn system_text() -> String {
    let mut t = format!(
        "OxideGroundControl {} ({}{})\nSystem: {} {}\n",
        env!("CARGO_PKG_VERSION"),
        if cfg!(debug_assertions) { "debug" } else { "release" },
        if cfg!(feature = "video") {
            ", GStreamer"
        } else {
            ", openh264"
        },
        std::env::consts::OS,
        std::env::consts::ARCH,
    );
    if let Ok(release) = std::fs::read_to_string("/etc/os-release")
        && let Some(name) = release.lines().find_map(|l| l.strip_prefix("PRETTY_NAME="))
    {
        t += &format!("Distribution: {}\n", name.trim_matches('"'));
    }
    if let Ok(kernel) = std::fs::read_to_string("/proc/sys/kernel/osrelease") {
        t += &format!("Kernel: {}", kernel);
    }
    for var in ["XDG_SESSION_TYPE", "XDG_CURRENT_DESKTOP", "APPIMAGE"] {
        if let Some(v) = std::env::var_os(var) {
            // The AppImage path can hold the user name: only tell that it is an AppImage.
            let v = if var == "APPIMAGE" {
                "yes".into()
            } else {
                v.to_string_lossy().into_owned()
            };
            t += &format!("{var}: {v}\n");
        }
    }
    t
}

/// Writes a bug report: the system, `extra` (settings, video state), then all entries in memory.
pub fn write_report(path: &std::path::Path, extra: &str) -> Result<(), String> {
    let (entries, total) = entries();
    let mut text = format!(
        "Oxide bug report, {}\n\n{}\n{extra}\nLog: {} entries in memory, {total} since the start\n\n",
        chrono::Local::now().format("%Y-%m-%d %H:%M:%S %z"),
        system_text(),
        entries.len()
    );
    for e in &entries {
        text += &e.line();
        text.push('\n');
    }
    std::fs::write(path, redact(&text)).map_err(|e| format!("{}: {e}", path.display()))
}

/// Takes the user name out of paths (`/home/NAME/`, `C:\Users\NAME\`), so that a report can go to a public issue.
pub fn redact(text: &str) -> String {
    let mut out = text.to_owned();
    for var in ["USER", "USERNAME", "LOGNAME"] {
        if let Ok(name) = std::env::var(var)
            && name.len() >= 2
        {
            out = out.replace(&format!("/home/{name}"), "/home/USER");
            out = out.replace(&format!("\\Users\\{name}"), "\\Users\\USER");
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn libraries_log_only_warnings() {
        assert_eq!(max_level("oxide_gcs::comms"), Level::Info);
        assert_eq!(max_level("wgpu_core::device"), Level::Warn);
    }

    #[test]
    fn memory_keeps_the_newest_entries() {
        for i in 0..CAPACITY + 5 {
            push(Entry {
                at: chrono::Local::now(),
                level: Level::Info,
                target: "oxide_gcs::test".into(),
                text: format!("entry {i}"),
            });
        }
        let (entries, total) = entries();
        assert_eq!(entries.len(), CAPACITY);
        assert!(total >= (CAPACITY + 5) as u64);
        // Other tests can add entries at the same time: look for the entries of this one only.
        assert!(entries.iter().any(|e| e.text == format!("entry {}", CAPACITY + 4)));
        assert!(!entries.iter().any(|e| e.text == "entry 0"));
    }

    #[test]
    fn report_has_the_system_the_extra_text_and_the_log() {
        push(Entry {
            at: chrono::Local::now(),
            level: Level::Warn,
            target: "oxide_gcs::test".into(),
            text: "report entry".into(),
        });
        let path = std::env::temp_dir().join(format!("oxide-report-test-{}.txt", std::process::id()));
        write_report(&path, "Video: test\n").unwrap();
        let text = std::fs::read_to_string(&path).unwrap();
        let _ = std::fs::remove_file(&path);
        assert!(text.contains(env!("CARGO_PKG_VERSION")));
        assert!(text.contains("Video: test"));
        assert!(text.contains("WARN  oxide_gcs::test: report entry"));
    }

    #[test]
    fn user_name_is_taken_out_of_paths() {
        let name = std::env::var("USER").unwrap_or_default();
        if name.len() >= 2 {
            assert_eq!(redact(&format!("/home/{name}/x.log")), "/home/USER/x.log");
        }
    }
}
