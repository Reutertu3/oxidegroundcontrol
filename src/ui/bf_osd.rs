//! Setup, OSD and VTX of a Betaflight board: the element positions (CLI settings `osd_*_pos`) on a preview of the
//! screen, and the band, channel and power of the video transmitter with the labels of the VTX table.

use eframe::egui::{self, Align2, RichText, Stroke};

use super::{App, theme};
use crate::manager::VehicleCtx;

/// The position bits of a `osd_*_pos` value (osd/osd.h): X in bits 0 to 4 and bit 10 (for HD), Y in bits 5 to 9.
/// The other bits (the OSD profiles from bit 11, the element variant) stay.
const POSITION_MASK: u16 = 0x7FF;
const PROFILE_BIT: u16 = 11;

pub(super) fn position(value: u16) -> (u16, u16) {
    let x = (value & 0x1F) | ((value & 0x400) >> 5);
    (x, (value >> 5) & 0x1F)
}

pub(super) fn with_position(value: u16, x: u16, y: u16) -> u16 {
    (value & !POSITION_MASK) | (x & 0x1F) | ((x << 5) & 0x400) | ((y & 0x1F) << 5)
}

/// Shown in OSD profile `profile` (1 to 3).
pub(super) fn visible(value: u16, profile: u16) -> bool {
    value & (1 << (PROFILE_BIT + profile - 1)) != 0
}

pub(super) fn with_visible(value: u16, profile: u16, on: bool) -> u16 {
    let bit = 1 << (PROFILE_BIT + profile - 1);
    if on { value | bit } else { value & !bit }
}

/// The bits of the CLI setting `osd_warn_bitmask` (`osdWarningsFlags_e` in osd/osd.h) before Betaflight 2025.12.
const WARNINGS_4: &[&str] = &[
    "Arming disabled",
    "Battery not full",
    "Battery low",
    "Battery critical",
    "Visual beeper",
    "Crash flip",
    "ESC failure",
    "Core temperature",
    "RC smoothing",
    "Failsafe",
    "Launch control",
    "GPS Rescue unavailable",
    "GPS Rescue disabled",
    "RSSI",
    "Link quality",
    "RSSI dBm",
    "Over capacity",
    "RSNR",
    "CPU load",
];

/// From Betaflight 2025.12: no RC smoothing bit, and a bit for a failed position hold.
const WARNINGS: &[&str] = &[
    "Arming disabled",
    "Battery not full",
    "Battery low",
    "Battery critical",
    "Visual beeper",
    "Crash flip",
    "ESC failure",
    "Core temperature",
    "Failsafe",
    "Launch control",
    "GPS Rescue unavailable",
    "GPS Rescue disabled",
    "RSSI",
    "Link quality",
    "RSSI dBm",
    "Over capacity",
    "RSNR",
    "CPU load",
    "Position hold failed",
];

/// Columns and rows of the screen for the CLI setting `vcd_video_system`.
pub(super) fn screen(video: &str) -> (u16, u16) {
    match video {
        "HD" => (53, 20),
        "NTSC" => (30, 13),
        _ => (30, 16),
    }
}

/// The element name of a setting: `osd_vbat_pos` is `VBAT`.
fn element(name: &str) -> String {
    name.trim_start_matches("osd_").trim_end_matches("_pos").to_uppercase()
}

impl App {
    pub(super) fn betaflight_osd(&mut self, ui: &mut egui::Ui, s: &VehicleCtx) {
        if !self.betaflight_settings_read(ui, s) {
            return;
        }
        let names: Vec<String> = s
            .params
            .params
            .keys()
            .filter(|n| n.starts_with("osd_") && n.ends_with("_pos"))
            .cloned()
            .collect();
        if names.is_empty() {
            ui.label(theme::caption("The firmware of this board has no OSD."));
            return;
        }
        let profile = self.shown_value(s, "osd_profile").map_or(1, |p| (p as u16).clamp(1, 3));
        let video = self.shown_name(s, "vcd_video_system").unwrap_or_default();
        let (cols, rows) = screen(&video);
        ui.label(theme::caption(format!(
            "OSD profile {profile}, video system {video}: {cols} × {rows} cells. Drag an element to move it. \
             A save restarts the board."
        )));
        let value = |app: &App, name: &str| app.shown_value(s, name).unwrap_or(0.0) as u16;
        let current = |name: &str| s.params.params.get(name).map_or(0.0, |p| p.value);

        ui.horizontal_top(|ui| {
            // The elements, with the check box of the active OSD profile.
            ui.vertical(|ui| {
                ui.set_width(220.0);
                egui::ScrollArea::vertical()
                    .id_salt("bf_osd_list")
                    .max_height(theme::OSD_PREVIEW * 9.0 / 16.0)
                    .show(ui, |ui| {
                        for name in &names {
                            let v = value(self, name);
                            let mut on = visible(v, profile);
                            ui.horizontal(|ui| {
                                if ui.checkbox(&mut on, "").changed() {
                                    self.stage(name, f64::from(with_visible(v, profile, on)), current(name));
                                }
                                let selected = self.osd_selected.as_deref() == Some(name.as_str());
                                let mut text = RichText::new(element(name));
                                if self.param_changes.contains_key(name) {
                                    text = text.color(theme::caution());
                                }
                                if ui.selectable_label(selected, text).on_hover_text(name).clicked() {
                                    self.osd_selected = Some(name.clone());
                                }
                            });
                        }
                    });
            });

            // The preview: one cell for each character of the screen.
            let width = ui.available_width().min(theme::OSD_PREVIEW);
            let height = if video == "HD" {
                width * 9.0 / 16.0
            } else {
                width * 3.0 / 4.0
            };
            let (rect, response) = ui.allocate_exact_size(egui::vec2(width, height), egui::Sense::click_and_drag());
            let cell = egui::vec2(width / f32::from(cols), height / f32::from(rows));
            let painter = ui.painter_at(rect);
            painter.rect_filled(rect, theme::RADIUS_CONTROL, theme::OSD_VIDEO);
            for c in 1..cols {
                let x = rect.left() + f32::from(c) * cell.x;
                painter.vline(x, rect.y_range(), Stroke::new(1.0, theme::OSD_GRID));
            }
            for r in 1..rows {
                let y = rect.top() + f32::from(r) * cell.y;
                painter.hline(rect.x_range(), y, Stroke::new(1.0, theme::OSD_GRID));
            }
            let font = egui::FontId::monospace(cell.y.min(theme::TYPE_CAPTION));
            let mut boxes = Vec::new();
            for name in &names {
                let v = value(self, name);
                if !visible(v, profile) {
                    continue;
                }
                let (x, y) = position(v);
                let at = rect.min + egui::vec2(f32::from(x) * cell.x, f32::from(y) * cell.y);
                let text = painter.text(at, Align2::LEFT_TOP, element(name), font.clone(), egui::Color32::WHITE);
                if self.osd_selected.as_deref() == Some(name.as_str()) {
                    painter.rect_stroke(
                        text.expand(1.0),
                        0.0,
                        Stroke::new(1.0, theme::command()),
                        egui::StrokeKind::Outside,
                    );
                }
                boxes.push((name.clone(), text));
            }
            // A press on an element selects it; a drag moves the selected element to the cell under the pointer.
            if let Some(p) = response.interact_pointer_pos() {
                if (response.drag_started() || response.clicked())
                    && let Some((name, _)) = boxes.iter().rev().find(|(_, b)| b.contains(p))
                {
                    self.osd_selected = Some(name.clone());
                }
                if response.dragged()
                    && let Some(name) = self.osd_selected.clone()
                {
                    let x = ((p.x - rect.left()) / cell.x).clamp(0.0, f32::from(cols - 1)) as u16;
                    let y = ((p.y - rect.top()) / cell.y).clamp(0.0, f32::from(rows - 1)) as u16;
                    let v = value(self, &name);
                    if position(v) != (x, y) {
                        self.stage(&name, f64::from(with_position(v, x, y)), current(&name));
                    }
                }
            }
        });

        ui.add_space(theme::SPACE_3);
        ui.horizontal_top(|ui| {
            egui::Grid::new("bf_osd_screen")
                .num_columns(2)
                .spacing(super::setup::GRID)
                .show(ui, |ui| {
                    for (name, label) in [
                        ("osd_profile", "OSD profile"),
                        ("vcd_video_system", "Video system"),
                        ("osd_displayport_device", "DisplayPort device"),
                        ("osd_units", "Units"),
                    ] {
                        self.param_row(ui, s, name, label, "", None);
                    }
                });
            ui.add_space(theme::SPACE_4);
            let name = "osd_warn_bitmask";
            if !s.params.params.contains_key(name) {
                return;
            }
            let mask = self.shown_value(s, name).unwrap_or(0.0) as u32;
            let names = if s.vehicle.version.is_some_and(|(major, ..)| major >= 25) {
                WARNINGS
            } else {
                WARNINGS_4
            };
            ui.vertical(|ui| {
                ui.label(RichText::new("Warnings").strong());
                egui::Grid::new("bf_osd_warnings")
                    .num_columns(2)
                    .spacing(super::setup::GRID)
                    .show(ui, |ui| {
                        for (bit, label) in names.iter().enumerate() {
                            let mut on = mask & (1 << bit) != 0;
                            if ui.checkbox(&mut on, *label).changed() {
                                self.stage(name, f64::from(mask ^ (1 << bit)), current(name));
                            }
                            if bit % 2 == 1 {
                                ui.end_row();
                            }
                        }
                    });
            });
        });
    }

    pub(super) fn betaflight_vtx(&mut self, ui: &mut egui::Ui, s: &VehicleCtx) {
        if !self.betaflight_settings_read(ui, s) {
            return;
        }
        if !s.params.params.contains_key("vtx_band") {
            ui.label(theme::caption("The firmware of this board has no VTX control."));
            return;
        }
        let table = self
            .setup_docs
            .as_ref()
            .and_then(|d| d.get("vtx_band"))
            .map(|m| crate::betaflight::parse_vtxtable(&m.description))
            .unwrap_or_default();
        let current = |name: &str| s.params.params.get(name).map_or(0.0, |p| p.value);
        if table.bands.is_empty() || table.powers.is_empty() {
            ui.label(theme::caption(
                "The VTX table of the board is empty: band, channel and power show as numbers. Set the VTX table \
                 for your VTX (CLI `vtxtable`) with the configurator of the VTX manufacturer or the CLI.",
            ));
        }
        egui::Grid::new("bf_vtx")
            .num_columns(2)
            .spacing(super::setup::GRID)
            .show(ui, |ui| {
                let band = self.shown_value(s, "vtx_band").unwrap_or(0.0) as usize;
                if table.bands.is_empty() {
                    self.param_row(ui, s, "vtx_band", "Band (0 = frequency)", "", None);
                    self.param_row(ui, s, "vtx_channel", "Channel", "", None);
                } else {
                    let name = |i: usize| match i {
                        0 => "Frequency (no band)".to_string(),
                        i => table
                            .bands
                            .get(i - 1)
                            .map_or(format!("{i}"), |(n, l, _)| format!("{l}: {n}")),
                    };
                    ui.label("Band").on_hover_text("vtx_band");
                    egui::ComboBox::from_id_salt("bf_vtx_band")
                        .selected_text(name(band))
                        .show_ui(ui, |ui| {
                            for i in 0..=table.bands.len() {
                                if ui.selectable_label(i == band, name(i)).clicked() {
                                    self.stage("vtx_band", i as f64, current("vtx_band"));
                                }
                            }
                        });
                    ui.end_row();
                    if let Some((_, letter, freqs)) = table.bands.get(band.wrapping_sub(1)) {
                        let channel = self.shown_value(s, "vtx_channel").unwrap_or(0.0) as usize;
                        let name = |i: usize| match freqs.get(i.wrapping_sub(1)) {
                            Some(f) => format!("{letter}{i}: {f} MHz"),
                            None => format!("{i}"),
                        };
                        ui.label("Channel").on_hover_text("vtx_channel");
                        egui::ComboBox::from_id_salt("bf_vtx_channel")
                            .selected_text(name(channel))
                            .show_ui(ui, |ui| {
                                for (i, f) in freqs.iter().enumerate().map(|(i, f)| (i + 1, f)) {
                                    if *f != 0 && ui.selectable_label(i == channel, name(i)).clicked() {
                                        self.stage("vtx_channel", i as f64, current("vtx_channel"));
                                    }
                                }
                            });
                        ui.end_row();
                    }
                }
                if table.powers.is_empty() {
                    self.param_row(ui, s, "vtx_power", "Power level", "", None);
                } else {
                    let power = self.shown_value(s, "vtx_power").unwrap_or(0.0) as usize;
                    let name = |i: usize| {
                        table
                            .powers
                            .get(i.wrapping_sub(1))
                            .cloned()
                            .unwrap_or_else(|| format!("{i}"))
                    };
                    ui.label("Power").on_hover_text("vtx_power");
                    egui::ComboBox::from_id_salt("bf_vtx_power")
                        .selected_text(name(power))
                        .show_ui(ui, |ui| {
                            for i in 1..=table.powers.len() {
                                if ui.selectable_label(i == power, name(i)).clicked() {
                                    self.stage("vtx_power", i as f64, current("vtx_power"));
                                }
                            }
                        });
                    ui.end_row();
                }
                if band == 0 {
                    self.param_row(ui, s, "vtx_freq", "Frequency", "MHz", None);
                }
                self.param_row(ui, s, "vtx_pit_mode_freq", "Pit mode frequency", "MHz", None);
                self.param_row(ui, s, "vtx_low_power_disarm", "Low power while disarmed", "", None);
            });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn positions_and_profiles() {
        // 341 is the default of Betaflight: X 21, Y 10, in no profile.
        assert_eq!(position(341), (21, 10));
        assert!(!visible(341, 1));
        let shown = with_visible(341, 1, true);
        assert_eq!(shown, 341 | 0x800);
        assert!(visible(shown, 1) && !visible(shown, 2));
        // An HD position past column 31 uses bit 10; the profile and variant bits stay.
        let moved = with_position(0xC800 | 341, 50, 19);
        assert_eq!(position(moved), (50, 19));
        assert_eq!(moved & !0x7FF, 0xC800);
        assert_eq!(screen("HD"), (53, 20));
        assert_eq!(element("osd_vbat_pos"), "VBAT");
    }
}
