use std::time::Duration;

use eframe::egui::{self, Align2, Color32, Pos2, RichText, Sense, Shape, Stroke, Vec2};

use super::theme;
use super::{Action, App};
use crate::manager::VehicleCtx;

const MESSAGE_TTL: Duration = Duration::from_secs(20);
const MESSAGES_SHOWN: usize = 6;
const INSTRUMENT_WIDTH: f32 = 232.0;
const COMMAND_WIDTH: f32 = 200.0;
const SKY: Color32 = Color32::from_rgb(40, 110, 190);
const GROUND: Color32 = Color32::from_rgb(120, 85, 50);

impl App {
    pub(super) fn fly(&mut self, ctx: &egui::Context, s: &VehicleCtx) {
        let v = &s.vehicle;
        let top = theme::CONTENT_TOP;

        theme::card(ctx, "instruments", Align2::LEFT_TOP, [theme::EDGE, top], |ui| {
            ui.set_width(INSTRUMENT_WIDTH);
            attitude_indicator(ui, v.roll_deg, v.pitch_deg, Vec2::new(INSTRUMENT_WIDTH, 150.0));
            ui.add_space(theme::SPACE_2);
            egui::Grid::new("readouts")
                .num_columns(2)
                .min_col_width((INSTRUMENT_WIDTH - theme::SPACE_4) / 2.0)
                .spacing([theme::SPACE_4, theme::SPACE_3])
                .show(ui, |ui| {
                    theme::readout(ui, "Altitude", theme::big(format!("{:.1} m", v.alt_rel_m)));
                    theme::readout(ui, "Ground speed", theme::big(format!("{:.1} m/s", v.ground_speed)));
                    ui.end_row();
                    theme::readout(ui, "Climb", theme::big(format!("{:+.1} m/s", v.climb_rate)));
                    theme::readout(ui, "Heading", theme::big(format!("{:03.0}°", v.heading_deg)));
                    ui.end_row();
                });
        });

        theme::card(ctx, "actions", Align2::RIGHT_TOP, [-theme::EDGE, top], |ui| {
            ui.set_width(COMMAND_WIDTH);
            let connected = v.connected();
            if v.armed {
                self.action_button(ui, Action::Disarm, connected);
            } else {
                self.action_button(ui, Action::Arm, connected);
            }
            ui.add_space(theme::SPACE_2);
            ui.horizontal(|ui| {
                ui.label("Takeoff altitude");
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.add(
                        egui::DragValue::new(&mut self.takeoff_alt)
                            .range(1.0..=500.0)
                            .speed(0.5)
                            .suffix(" m"),
                    );
                });
            });
            self.action_button(ui, Action::Takeoff, connected && v.armed);
            ui.add_space(theme::SPACE_2);
            self.action_button(ui, Action::Land, connected);
            self.action_button(ui, Action::ReturnHome, connected);
            ui.add_space(theme::SPACE_2);
            self.action_button(ui, Action::StartMission, connected && !s.vehicle_mission.is_empty());
        });

        let recent: Vec<_> = v
            .messages
            .iter()
            .rev()
            .filter(|m| m.at.elapsed() < MESSAGE_TTL)
            .take(MESSAGES_SHOWN)
            .collect();
        if !recent.is_empty() {
            theme::card(
                ctx,
                "messages",
                Align2::LEFT_BOTTOM,
                [theme::EDGE, -theme::EDGE],
                |ui| {
                    ui.set_max_width(460.0);
                    ui.spacing_mut().item_spacing.y = theme::SPACE_1;
                    for m in recent.into_iter().rev() {
                        let fade = 1.0 - (m.at.elapsed().as_secs_f32() / MESSAGE_TTL.as_secs_f32()).powi(3);
                        let color = theme::severity_color(m.severity).gamma_multiply(fade.max(0.2));
                        let text = format!("{}{}", theme::severity_prefix(m.severity), m.text);
                        ui.label(RichText::new(text).color(color));
                    }
                },
            );
            ctx.request_repaint_after(Duration::from_millis(500));
        }

        self.video_card(ctx);
    }

    fn video_card(&mut self, ctx: &egui::Context) {
        let screen = ctx.content_rect();
        let width = if self.video_expanded {
            screen.width() * 0.6
        } else {
            320.0
        };
        let video = &mut self.video;
        let expanded = &mut self.video_expanded;
        theme::card(ctx, "video", Align2::RIGHT_BOTTOM, [-theme::EDGE, -theme::EDGE], |ui| {
            ui.set_width(width);
            ui.horizontal(|ui| {
                ui.label("Video");
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let label = if *expanded { "Shrink" } else { "Expand" };
                    if ui.button(label).clicked() {
                        *expanded = !*expanded;
                    }
                });
            });
            if let Some(texture) = video.texture(ui.ctx()) {
                let size = texture.size_vec2();
                let height = width * size.y / size.x.max(1.0);
                ui.add(
                    egui::Image::new(texture)
                        .fit_to_exact_size(Vec2::new(width, height))
                        .corner_radius(theme::RADIUS_CONTROL),
                );
            } else {
                let (rect, _) = ui.allocate_exact_size(Vec2::new(width, width * 9.0 / 16.0), Sense::hover());
                ui.painter()
                    .rect_filled(rect, theme::RADIUS_CONTROL, egui::Color32::from_black_alpha(120));
                let text = video.error.as_deref().unwrap_or("No video on UDP 5600");
                ui.painter().text(
                    rect.center(),
                    Align2::CENTER_CENTER,
                    text,
                    egui::FontId::proportional(theme::TYPE_CAPTION),
                    theme::MUTED,
                );
            }
        });
    }
}

/// Keeps the part of `poly` on the side of the line through `point` that `normal` points to.
fn clip_half_plane(poly: &[Pos2], point: Pos2, normal: Vec2) -> Vec<Pos2> {
    let side = |p: Pos2| (p - point).dot(normal);
    let mut out = Vec::new();
    for (i, &a) in poly.iter().enumerate() {
        let b = poly[(i + 1) % poly.len()];
        let (da, db) = (side(a), side(b));
        if da >= 0.0 {
            out.push(a);
        }
        if (da >= 0.0) != (db >= 0.0) {
            out.push(a + (b - a) * (da / (da - db)));
        }
    }
    out
}

fn attitude_indicator(ui: &mut egui::Ui, roll_deg: f32, pitch_deg: f32, size: Vec2) {
    let (rect, _) = ui.allocate_exact_size(size, Sense::hover());
    let painter = ui.painter_at(rect);
    let center = rect.center();
    let px_per_deg = rect.height() / 60.0;
    // Rolling right tilts the horizon counter-clockwise on screen.
    let along = Vec2::angled(-roll_deg.to_radians());
    let up = Vec2::new(along.y, -along.x);
    let horizon = center - up * (pitch_deg * px_per_deg);

    painter.rect_filled(rect, theme::RADIUS_CONTROL, SKY);
    let corners = [
        rect.left_top(),
        rect.right_top(),
        rect.right_bottom(),
        rect.left_bottom(),
    ];
    let ground = clip_half_plane(&corners, horizon, -up);
    if ground.len() >= 3 {
        painter.add(Shape::convex_polygon(ground, GROUND, Stroke::NONE));
    }
    painter.line_segment(
        [horizon - along * size.x, horizon + along * size.x],
        Stroke::new(2.0, Color32::WHITE),
    );

    for step in [-20.0f32, -10.0, 10.0, 20.0] {
        let c = horizon + up * (step * px_per_deg);
        let half = if step.abs() == 10.0 { 24.0 } else { 36.0 };
        painter.line_segment(
            [c - along * half, c + along * half],
            Stroke::new(1.0, Color32::from_white_alpha(180)),
        );
    }

    // The aircraft symbol: white with a dark edge, readable over sky and ground.
    for (width, color) in [(5.0, Color32::BLACK), (3.0, Color32::WHITE)] {
        let wing = Stroke::new(width, color);
        painter.line_segment([center - Vec2::new(46.0, 0.0), center - Vec2::new(16.0, 0.0)], wing);
        painter.line_segment([center + Vec2::new(16.0, 0.0), center + Vec2::new(46.0, 0.0)], wing);
        painter.circle_filled(center, width - 0.5, color);
    }
    painter.rect_stroke(
        rect,
        theme::RADIUS_CONTROL,
        Stroke::new(1.0, theme::HAIRLINE),
        egui::StrokeKind::Inside,
    );
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn half_plane_clip_cuts_square_in_half() {
        let sq = [
            Pos2::new(0.0, 0.0),
            Pos2::new(2.0, 0.0),
            Pos2::new(2.0, 2.0),
            Pos2::new(0.0, 2.0),
        ];
        let lower = clip_half_plane(&sq, Pos2::new(1.0, 1.0), Vec2::new(0.0, 1.0));
        assert_eq!(lower.len(), 4);
        assert!(lower.iter().all(|p| p.y >= 1.0));
    }
}
