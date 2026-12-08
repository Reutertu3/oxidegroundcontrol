//! Linux: a desktop entry and an icon for the app ID. A Wayland compositor takes the window icon from the desktop
//! entry with the name of the app ID; it ignores the icon of the window.

use std::path::{Path, PathBuf};

const APP_ID: &str = "oxide-gcs";
const ICON: &[u8] = include_bytes!("../assets/icon.png");

/// Writes the entry and the icon when they are missing or out of date. A failure only costs the icon.
pub fn install() {
    let Some(data) = std::env::var_os("XDG_DATA_HOME")
        .map(PathBuf::from)
        .or_else(|| std::env::var_os("HOME").map(|h| Path::new(&h).join(".local/share")))
    else {
        return;
    };
    // An AppImage runs from a temporary mount; $APPIMAGE is the file that stays.
    let Some(exe) = std::env::var_os("APPIMAGE")
        .map(PathBuf::from)
        .or_else(|| std::env::current_exe().ok())
    else {
        return;
    };
    let Some(entry) = entry(&exe) else {
        return;
    };
    let icon = data.join("icons/hicolor/256x256/apps").join(format!("{APP_ID}.png"));
    let desktop = data.join("applications").join(format!("{APP_ID}.desktop"));
    for (path, bytes) in [(icon, ICON), (desktop, entry.as_bytes())] {
        if std::fs::read(&path).is_ok_and(|old| old == bytes) {
            continue;
        }
        if let Some(dir) = path.parent()
            && let Err(e) = std::fs::create_dir_all(dir).and_then(|_| std::fs::write(&path, bytes))
        {
            log::warn!("Cannot write {}: {e}", path.display());
        }
    }
}

/// The desktop entry for `exe`, or None for a path that the Exec key cannot hold without escapes.
fn entry(exe: &Path) -> Option<String> {
    let exe = exe.to_str().filter(|e| !e.contains(['"', '`', '$', '\\', '\n']))?;
    Some(format!(
        "[Desktop Entry]\nType=Application\nName=OxideGroundControl\n\
         Comment=Ground control station for PX4 and ArduPilot vehicles\nExec=\"{exe}\"\nIcon={APP_ID}\n\
         Categories=Science;Engineering;\nTerminal=false\nStartupWMClass={APP_ID}\n"
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_entry_starts_the_app_with_its_icon() {
        let e = entry(Path::new("/home/u/Apps/Oxide GCS.AppImage")).unwrap_or_default();
        assert!(e.contains("Exec=\"/home/u/Apps/Oxide GCS.AppImage\"\n"));
        assert!(e.contains("Icon=oxide-gcs\n"));
        assert_eq!(entry(Path::new("/tmp/$x/oxide-gcs")), None);
    }
}
