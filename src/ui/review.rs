//! Flight review: a log file goes to `crate::flightlog` on a thread; the report opens in the web browser.

use std::path::{Path, PathBuf};
use std::sync::mpsc;

use eframe::egui;

use super::App;

pub type Pending = Option<mpsc::Receiver<Result<PathBuf, String>>>;

const EXTENSIONS: [&str; 7] = ["bin", "ulg", "BIN", "bbl", "BBL", "bfl", "BFL"];

fn is_log(path: &Path) -> bool {
    path.extension()
        .is_some_and(|e| EXTENSIONS.iter().any(|x| e.eq_ignore_ascii_case(x)))
}

/// A `file://` URL; bytes other than letters, digits and `/-._~:` are percent-encoded.
fn file_url(path: &Path) -> String {
    let p = path.to_string_lossy().replace('\\', "/");
    let p = if p.starts_with('/') { p } else { format!("/{p}") };
    let mut url = String::from("file://");
    for b in p.bytes() {
        if b.is_ascii_alphanumeric() || b"/-._~:".contains(&b) {
            url.push(b as char);
        } else {
            url += &format!("%{b:02X}");
        }
    }
    url
}

impl App {
    pub(super) fn review_dialog(&mut self, ctx: &egui::Context) {
        if let Some(path) = rfd::FileDialog::new()
            .set_title("Flight review: open a log")
            .add_filter("Flight log (.bin, .ulg, .bbl)", &EXTENSIONS)
            .pick_file()
        {
            self.review(ctx, path);
        }
    }

    pub(super) fn review(&mut self, ctx: &egui::Context, path: PathBuf) {
        if self.review.is_some() {
            self.notify("A flight review is in progress. Wait until it opens.");
            return;
        }
        let (tx, rx) = mpsc::channel();
        let ctx = ctx.clone();
        let name = path
            .file_name()
            .map(|n| n.to_string_lossy().into_owned())
            .unwrap_or_default();
        let spawned = std::thread::Builder::new().name("flight-review".into()).spawn(move || {
            let _ = tx.send(crate::flightlog::write_review(&path));
            ctx.request_repaint();
        });
        match spawned {
            Ok(_) => {
                self.review = Some(rx);
                self.notify(format!("Making the flight review of {name}…"));
            }
            Err(e) => self.notify(format!("No flight review: {e}")),
        }
    }

    /// Opens a finished review, and starts one for a log file dropped on the window.
    pub(super) fn poll_review(&mut self, ctx: &egui::Context) {
        let dropped: Vec<PathBuf> = ctx.input(|i| i.raw.dropped_files.iter().map(|f| f.path().to_path_buf()).collect());
        if let Some(path) = dropped.into_iter().find(|p| is_log(p)) {
            self.review(ctx, path);
        }
        let Some(rx) = &self.review else { return };
        let outcome = match rx.try_recv() {
            Ok(r) => r,
            Err(mpsc::TryRecvError::Empty) => return,
            Err(mpsc::TryRecvError::Disconnected) => {
                Err("The review stopped with an error. See the diagnostic log.".into())
            }
        };
        self.review = None;
        match outcome {
            Ok(path) => {
                ctx.open_url(egui::OpenUrl::new_tab(file_url(&path)));
                let name = path
                    .file_stem()
                    .map(|n| n.to_string_lossy().into_owned())
                    .unwrap_or_default();
                self.notify(format!("The flight review of {name} is open in the web browser."));
            }
            Err(e) => {
                log::warn!("Flight review: {e}");
                self.notify(format!("No flight review: {e}"));
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn file_urls_and_log_names() {
        assert_eq!(file_url(Path::new("/a b/ß.html")), "file:///a%20b/%C3%9F.html");
        assert_eq!(file_url(Path::new("C:\\x\\r.html")), "file:///C:/x/r.html");
        assert!(is_log(Path::new("00000001.BIN")) && is_log(Path::new("a.ulg")));
        assert!(!is_log(Path::new("a.txt")));
    }
}
