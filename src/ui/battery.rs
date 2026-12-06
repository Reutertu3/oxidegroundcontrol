//! The battery: the voltage readout of the top bar and the Battery window with the discharge graph.

use std::time::{Duration, Instant};

use eframe::egui::{self, Align2};

use super::{App, theme};
use crate::vehicle::{BatterySample, Vehicle};

/// The highest voltage of a charged LiPo or LiHV cell. A pack voltage over n times this has more than n cells.
const CELL_MAX: f32 = 4.35;
const MAX_CELLS: u8 = 14;

/// How Oxide knows the cell count.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Cells {
    Autopilot(u8),
    Set(u8),
    /// From the highest pack voltage of the session.
    Estimated(u8),
}

impl Cells {
    pub fn count(self) -> u8 {
        match self {
            Cells::Autopilot(n) | Cells::Set(n) | Cells::Estimated(n) => n,
        }
    }

    fn source(self) -> &'static str {
        match self {
            Cells::Autopilot(_) => "from the autopilot",
            Cells::Set(_) => "set",
            Cells::Estimated(_) => "estimated from the highest voltage",
        }
    }
}

/// The cell count: from the autopilot, else the setting (not 0), else estimated. None without a voltage.
pub fn cells(v: &Vehicle, setting: u8) -> Option<Cells> {
    if let Some(n) = v.battery_cells {
        return Some(Cells::Autopilot(n));
    }
    if setting > 0 {
        return Some(Cells::Set(setting));
    }
    let highest = v
        .battery_log
        .iter()
        .map(|s| s.volts)
        .chain(v.battery_v)
        .fold(0.0, f32::max);
    (highest > crate::vehicle::NO_BATTERY_V)
        .then(|| Cells::Estimated(((highest / CELL_MAX).ceil() as u8).clamp(1, MAX_CELLS)))
}

/// The caption and the value of the voltage readout in the top bar.
pub fn voltage_readout(v: &Vehicle, cell_voltage: bool, setting: u8) -> (&'static str, String) {
    let Some(volts) = v.battery_v else {
        return (if cell_voltage { "Cell" } else { "Voltage" }, "—".into());
    };
    match cells(v, setting).filter(|_| cell_voltage) {
        Some(c) => ("Cell", format!("{:.2} V", volts / f32::from(c.count()))),
        None => ("Voltage", format!("{volts:.1} V")),
    }
}

impl App {
    pub(super) fn battery_window(&mut self, ctx: &egui::Context, v: &Vehicle) {
        let mut open = self.show_battery;
        egui::Window::new("Battery")
            .open(&mut open)
            // Above the Messages and Video panels of the Fly view.
            .order(egui::Order::Foreground)
            .anchor(Align2::CENTER_TOP, [0.0, theme::content_top(ctx) + theme::SPACE_6])
            .resizable(false)
            .collapsible(false)
            .frame(theme::panel().fill(theme::surface().to_opaque()))
            .show(ctx, |ui| {
                ui.set_width(theme::BATTERY_WIDTH);
                self.battery_content(ui, v);
            });
        self.show_battery = open;
        ctx.request_repaint_after(Duration::from_secs(1));
    }

    fn battery_content(&mut self, ui: &mut egui::Ui, v: &Vehicle) {
        if !v.connected() {
            ui.label(theme::caption("Connect a vehicle to see its battery."));
            return;
        }
        let cells = cells(v, self.battery_cells);
        let mut facts = Vec::new();
        if let Some(volts) = v.battery_v {
            facts.push(format!("{volts:.2} V"));
            if let Some(c) = cells {
                facts.push(format!("{:.2} V per cell", volts / f32::from(c.count())));
            }
        }
        if let Some(a) = v.battery_a {
            facts.push(format!("{a:.1} A"));
        }
        if let Some(p) = v.battery_pct {
            facts.push(format!("{p} % left"));
        }
        if let Some(mah) = v.battery_used_mah {
            facts.push(format!("{mah:.0} mAh used"));
        }
        ui.label(theme::data(if facts.is_empty() {
            "The autopilot sends no battery data.".into()
        } else {
            facts.join("    ")
        }));

        ui.add_space(theme::SPACE_2);
        ui.horizontal(|ui| {
            ui.label("Top bar and graph");
            ui.selectable_value(&mut self.cell_voltage, false, "Pack voltage");
            ui.selectable_value(&mut self.cell_voltage, true, "Cell voltage");
            ui.add_space(theme::SPACE_4);
            ui.label("Cells");
            let shown = match self.battery_cells {
                0 => "Auto".to_string(),
                n => n.to_string(),
            };
            egui::ComboBox::from_id_salt("battery_cells")
                .selected_text(shown)
                .show_ui(ui, |ui| {
                    ui.selectable_value(&mut self.battery_cells, 0, "Auto");
                    for n in 1..=MAX_CELLS {
                        ui.selectable_value(&mut self.battery_cells, n, n.to_string());
                    }
                });
            if let Some(c) = cells {
                ui.label(theme::caption(format!("{} cells, {}", c.count(), c.source())));
            }
        });

        ui.add_space(theme::SPACE_2);
        let divisor = match (self.cell_voltage, cells) {
            (true, Some(c)) => f32::from(c.count()),
            _ => 1.0,
        };
        discharge_graph(ui, &v.battery_log, divisor);
    }
}

/// Voltage (pack or cell) and current since the first sample, up to 2 h.
fn discharge_graph(ui: &mut egui::Ui, log: &std::collections::VecDeque<BatterySample>, divisor: f32) {
    let size = egui::vec2(ui.available_width(), theme::BATTERY_GRAPH_HEIGHT);
    let (rect, _) = ui.allocate_exact_size(size, egui::Sense::hover());
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, theme::RADIUS_CONTROL, ui.visuals().extreme_bg_color);
    let font = egui::FontId::monospace(theme::TYPE_CAPTION);
    let (Some(first), Some(last)) = (log.front(), log.back()) else {
        painter.text(
            rect.center(),
            Align2::CENTER_CENTER,
            "No battery data yet.",
            egui::FontId::proportional(theme::TYPE_CAPTION),
            theme::muted(),
        );
        return;
    };
    let plot = rect.shrink2(egui::vec2(theme::SPACE_2, theme::SPACE_4));
    let span = last.at.duration_since(first.at).as_secs_f32().max(60.0);
    let x = |at: Instant| plot.right() - last.at.duration_since(at).as_secs_f32() / span * plot.width();

    let volts = |s: &BatterySample| s.volts / divisor;
    let (low, high) = log
        .iter()
        .map(volts)
        .fold((f32::MAX, f32::MIN), |(l, h), v| (l.min(v), h.max(v)));
    // A minimum span, so that noise does not look like a fall.
    let span_v = if divisor > 1.0 { 0.2 } else { 1.0 };
    let pad = (span_v - (high - low)).max(0.0) / 2.0;
    let (low, high) = ((low - pad).max(0.0), high + pad);
    let y_volts = |value: f32| plot.bottom() - (value - low) / (high - low).max(1e-3) * plot.height();
    let line: Vec<egui::Pos2> = log.iter().map(|s| egui::pos2(x(s.at), y_volts(volts(s)))).collect();

    let amps: Vec<(Instant, f32)> = log.iter().filter_map(|s| s.amps.map(|a| (s.at, a))).collect();
    let peak = amps.iter().map(|(_, a)| *a).fold(1.0, f32::max);
    let y_amps = |a: f32| plot.bottom() - a / peak * plot.height();
    let current: Vec<egui::Pos2> = amps.iter().map(|(at, a)| egui::pos2(x(*at), y_amps(*a))).collect();
    painter.add(egui::Shape::line(current, egui::Stroke::new(1.5, theme::command())));
    painter.add(egui::Shape::line(line, egui::Stroke::new(2.0, theme::text())));

    let unit = if divisor > 1.0 { "V/cell" } else { "V" };
    let label = |at: egui::Pos2, align: Align2, text: String, color| {
        painter.text(at, align, text, font.clone(), color);
    };
    label(
        rect.left_top() + egui::vec2(theme::SPACE_1, theme::SPACE_1),
        Align2::LEFT_TOP,
        format!("{high:.2} {unit}"),
        theme::text(),
    );
    label(
        rect.left_bottom() + egui::vec2(theme::SPACE_1, -theme::SPACE_1),
        Align2::LEFT_BOTTOM,
        format!("{low:.2} {unit}"),
        theme::text(),
    );
    if !amps.is_empty() {
        label(
            rect.right_top() + egui::vec2(-theme::SPACE_1, theme::SPACE_1),
            Align2::RIGHT_TOP,
            format!("{peak:.0} A"),
            theme::command(),
        );
    }
    let minutes = span / 60.0;
    label(
        rect.center_bottom() - egui::vec2(0.0, theme::SPACE_1),
        Align2::CENTER_BOTTOM,
        format!("last {minutes:.0} min"),
        theme::muted(),
    );
    ui.horizontal(|ui| {
        ui.label(egui::RichText::new("━ Voltage").color(theme::text()));
        ui.label(egui::RichText::new("━ Current").color(theme::command()));
        ui.label(theme::caption(
            "A fast fall of the voltage under load shows a weak or cold battery.",
        ));
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_cell_count_comes_from_the_autopilot_the_setting_or_the_voltage() {
        let mut v = Vehicle::default();
        assert_eq!(cells(&v, 0), None);
        for (volts, n) in [(16.8, 4), (14.0, 4), (12.6, 3), (25.2, 6), (4.2, 1)] {
            v.battery_v = Some(volts);
            assert_eq!(cells(&v, 0), Some(Cells::Estimated(n)), "{volts} V");
        }
        assert_eq!(cells(&v, 6), Some(Cells::Set(6)));
        v.battery_cells = Some(4);
        assert_eq!(cells(&v, 6), Some(Cells::Autopilot(4)));

        v.battery_v = Some(16.0);
        assert_eq!(voltage_readout(&v, false, 0), ("Voltage", "16.0 V".into()));
        assert_eq!(voltage_readout(&v, true, 0), ("Cell", "4.00 V".into()));
        v.battery_v = None;
        assert_eq!(voltage_readout(&v, true, 0).1, "—");
    }
}
