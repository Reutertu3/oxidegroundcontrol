//! Debug builds only: a Unix socket to examine and drive a running instance.
//!
//! `testing/debug.sh COMMAND` sends one command line and prints the answer. The UI thread does each command in its
//! next frame, so a command sees and changes the same state as the user.

use std::io::{BufRead, BufReader, Write};
use std::os::unix::fs::PermissionsExt;
use std::os::unix::net::UnixListener;
use std::path::PathBuf;
use std::sync::mpsc;
use std::time::Duration;

use eframe::egui;

pub type Request = (String, mpsc::Sender<String>);

/// `$XDG_RUNTIME_DIR/oxide-gcs-debug.sock`; the directory is private to the user.
pub fn path() -> PathBuf {
    std::env::var_os("XDG_RUNTIME_DIR")
        .map_or_else(std::env::temp_dir, PathBuf::from)
        .join("oxide-gcs-debug.sock")
}

/// Starts the listener. A second instance takes the socket from the first.
pub fn start(ctx: egui::Context) -> Option<mpsc::Receiver<Request>> {
    let path = path();
    let _ = std::fs::remove_file(&path);
    let listener = UnixListener::bind(&path)
        .map_err(|e| log::warn!("Debug socket {}: {e}", path.display()))
        .ok()?;
    let _ = std::fs::set_permissions(&path, std::fs::Permissions::from_mode(0o600));
    log::info!("Debug socket: {}", path.display());
    let (tx, rx) = mpsc::channel();
    std::thread::spawn(move || {
        for mut stream in listener.incoming().flatten() {
            let mut line = String::new();
            if BufReader::new(&stream).read_line(&mut line).is_err() {
                continue;
            }
            let (reply_tx, reply_rx) = mpsc::channel();
            if tx.send((line.trim().to_owned(), reply_tx)).is_err() {
                return;
            }
            ctx.request_repaint();
            let reply = reply_rx
                .recv_timeout(Duration::from_secs(5))
                .unwrap_or_else(|_| "no answer from the UI thread in 5 s".into());
            let _ = writeln!(stream, "{reply}");
        }
    });
    Some(rx)
}
