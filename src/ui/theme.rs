//! Design tokens and shared widgets. The values and their roles are documented in DESIGN.md.

use std::sync::Arc;

use eframe::egui::{
    self, Color32, CornerRadius, FontData, FontDefinitions, FontFamily, FontId, Frame, Margin, RichText, Shadow,
    Stroke, TextStyle, Vec2,
};
use mavlink::dialects::ardupilotmega::MavSeverity;

const fn hex(rgb: u32) -> Color32 {
    Color32::from_rgb((rgb >> 16) as u8, (rgb >> 8) as u8, rgb as u8)
}

// Colour roles.
pub const SURFACE: Color32 = Color32::from_rgba_premultiplied(39, 39, 32, 235);
pub const RAISED: Color32 = hex(0x36352D);
pub const HOVER: Color32 = hex(0x424137);
pub const PRESSED: Color32 = hex(0x4E4C41);
pub const HAIRLINE: Color32 = hex(0x3D3C33);
pub const CONTROL_STROKE: Color32 = hex(0x8C8778);
pub const TEXT: Color32 = hex(0xF7EDDC);
pub const MUTED: Color32 = hex(0xB8AE9C);
pub const COMMAND: Color32 = hex(0xF29C72);
pub const COMMAND_FILL: Color32 = hex(0xB34C2A);
pub const ENGAGED: Color32 = hex(0xABBD86);
pub const CAUTION: Color32 = hex(0xF0B24A);
pub const WARNING: Color32 = hex(0xFF7370);

// Spacing.
pub const SPACE_1: f32 = 4.0;
pub const SPACE_2: f32 = 8.0;
pub const SPACE_3: f32 = 12.0;
pub const SPACE_4: f32 = 16.0;
pub const SPACE_6: f32 = 24.0;
pub const EDGE: f32 = SPACE_3;
pub const BAR_HEIGHT: f32 = 48.0;
pub const CONTENT_TOP: f32 = BAR_HEIGHT + EDGE;

// Radii.
pub const RADIUS_CONTROL: u8 = 2;
pub const RADIUS_PANEL: u8 = 4;

// Type scale.
pub const TYPE_TITLE: f32 = 18.0;
pub const TYPE_READOUT: f32 = 22.0;
pub const TYPE_BODY: f32 = 14.0;
pub const TYPE_DATA: f32 = 14.0;
pub const TYPE_CAPTION: f32 = 12.0;

pub const CONTROL_HEIGHT: f32 = 28.0;
pub const COMMAND_HEIGHT: f32 = 32.0;
pub const CHIP_HEIGHT: f32 = 22.0;

const BOLD: &str = "bold";

fn install_fonts(ctx: &egui::Context) {
    let mut fonts = FontDefinitions::default();
    let mut add = |name: &str, bytes: &'static [u8]| {
        fonts
            .font_data
            .insert(name.into(), Arc::new(FontData::from_static(bytes)));
    };
    add("b612", include_bytes!("../../assets/fonts/B612-Regular.ttf"));
    add("b612-bold", include_bytes!("../../assets/fonts/B612-Bold.ttf"));
    add("b612-mono", include_bytes!("../../assets/fonts/B612Mono-Regular.ttf"));
    // egui's own fonts stay behind B612 for the symbols it lacks.
    let proportional = fonts.families.entry(FontFamily::Proportional).or_default();
    proportional.insert(0, "b612".into());
    let mut bold = proportional.clone();
    bold[0] = "b612-bold".into();
    fonts.families.insert(FontFamily::Name(BOLD.into()), bold);
    fonts
        .families
        .entry(FontFamily::Monospace)
        .or_default()
        .insert(0, "b612-mono".into());
    ctx.set_fonts(fonts);
}

pub fn install(ctx: &egui::Context) {
    install_fonts(ctx);
    ctx.set_theme(egui::Theme::Dark);
    ctx.all_styles_mut(|style| {
        style.text_styles = [
            (TextStyle::Small, FontId::proportional(TYPE_CAPTION)),
            (TextStyle::Body, FontId::proportional(TYPE_BODY)),
            (TextStyle::Button, FontId::proportional(TYPE_BODY)),
            (
                TextStyle::Heading,
                FontId::new(TYPE_TITLE, FontFamily::Name(BOLD.into())),
            ),
            (TextStyle::Monospace, FontId::monospace(TYPE_DATA)),
        ]
        .into();
        style.animation_time = 0.08;

        let s = &mut style.spacing;
        s.item_spacing = Vec2::splat(SPACE_2);
        s.button_padding = Vec2::new(SPACE_3, SPACE_1);
        s.interact_size = Vec2::new(40.0, CONTROL_HEIGHT);
        s.window_margin = Margin::same(SPACE_4 as i8);
        s.menu_margin = Margin::same(SPACE_2 as i8);
        s.indent = SPACE_4;
        s.scroll = egui::style::ScrollStyle::thin();

        let v = &mut style.visuals;
        v.panel_fill = SURFACE;
        v.window_fill = SURFACE;
        v.window_stroke = Stroke::new(1.0, HAIRLINE);
        v.window_corner_radius = CornerRadius::same(RADIUS_PANEL);
        v.menu_corner_radius = CornerRadius::same(RADIUS_PANEL);
        v.window_shadow = panel_shadow();
        v.popup_shadow = Shadow {
            offset: [0, 4],
            blur: 12,
            spread: 0,
            color: Color32::from_black_alpha(100),
        };
        v.extreme_bg_color = hex(0x0B0F13);
        v.faint_bg_color = RAISED;
        v.selection.bg_fill = COMMAND_FILL;
        v.selection.stroke = Stroke::new(1.0, TEXT);
        v.hyperlink_color = COMMAND;
        v.text_cursor.stroke = Stroke::new(2.0, COMMAND);

        let w = &mut v.widgets;
        w.noninteractive.bg_stroke = Stroke::new(1.0, HAIRLINE);
        w.noninteractive.fg_stroke = Stroke::new(1.0, TEXT);
        w.noninteractive.corner_radius = CornerRadius::same(RADIUS_CONTROL);
        for (state, fill, stroke) in [
            (&mut w.inactive, RAISED, CONTROL_STROKE),
            (&mut w.hovered, HOVER, MUTED),
            (&mut w.active, PRESSED, TEXT),
            (&mut w.open, HOVER, MUTED),
        ] {
            state.corner_radius = CornerRadius::same(RADIUS_CONTROL);
            state.weak_bg_fill = fill;
            state.bg_fill = fill;
            state.bg_stroke = Stroke::new(1.0, stroke);
            state.fg_stroke = Stroke::new(1.0, TEXT);
            state.expansion = 0.0;
        }
    });
}

fn panel_shadow() -> Shadow {
    Shadow {
        offset: [0, 6],
        blur: 20,
        spread: 0,
        color: Color32::from_black_alpha(102),
    }
}

pub fn panel() -> Frame {
    Frame::new()
        .fill(SURFACE)
        .stroke(Stroke::new(1.0, HAIRLINE))
        .corner_radius(RADIUS_PANEL)
        .inner_margin(Margin::same(SPACE_4 as i8))
        .shadow(panel_shadow())
}

/// A floating panel anchored to the screen.
pub fn card<R>(
    ctx: &egui::Context,
    id: &str,
    anchor: egui::Align2,
    offset: [f32; 2],
    add: impl FnOnce(&mut egui::Ui) -> R,
) -> R {
    egui::Area::new(egui::Id::unique(id))
        .anchor(anchor, offset)
        .show(ctx, |ui| panel().show(ui, add).inner)
        .inner
}

/// The bar docked across the top edge.
pub fn top_bar(ctx: &egui::Context, add: impl FnOnce(&mut egui::Ui)) {
    let width = ctx.content_rect().width();
    egui::Area::new(egui::Id::unique("top_bar"))
        .fixed_pos([0.0, 0.0])
        .show(ctx, |ui| {
            Frame::new()
                .fill(SURFACE)
                .inner_margin(Margin::symmetric(SPACE_4 as i8, 0))
                .show(ui, |ui| {
                    ui.set_width(width - 2.0 * SPACE_4);
                    ui.set_height(BAR_HEIGHT);
                    ui.with_layout(egui::Layout::left_to_right(egui::Align::Center), add);
                });
            let r = ui.min_rect();
            ui.painter()
                .hline(r.x_range(), r.bottom() - 0.5, Stroke::new(1.0, HAIRLINE));
        });
}

pub fn title(ui: &mut egui::Ui, text: &str) {
    ui.label(RichText::new(text).heading());
}

pub fn caption(text: impl Into<String>) -> RichText {
    RichText::new(text).size(TYPE_CAPTION).color(MUTED)
}

/// A number or measurement. B612 figures are tabular.
pub fn data(text: impl Into<String>) -> RichText {
    RichText::new(text).size(TYPE_DATA)
}

/// A primary telemetry value.
pub fn big(text: impl Into<String>) -> RichText {
    RichText::new(text).size(TYPE_READOUT)
}

pub fn primary(text: &str) -> egui::Button<'_> {
    egui::Button::new(RichText::new(text).color(TEXT)).fill(COMMAND_FILL)
}

/// A state annunciator: coloured text in a frame of the same colour, sized to its text.
pub fn chip(ui: &mut egui::Ui, text: &str, color: Color32) {
    let galley = egui::WidgetText::from(RichText::new(text).color(color)).into_galley(
        ui,
        Some(egui::TextWrapMode::Extend),
        f32::INFINITY,
        TextStyle::Body,
    );
    let size = Vec2::new(galley.size().x + 2.0 * SPACE_2, CHIP_HEIGHT);
    let (rect, _) = ui.allocate_exact_size(size, egui::Sense::hover());
    let painter = ui.painter();
    painter.rect(
        rect,
        RADIUS_CONTROL,
        color.gamma_multiply(0.10),
        Stroke::new(1.0, color),
        egui::StrokeKind::Inside,
    );
    painter.galley(rect.center() - galley.size() / 2.0, galley, color);
}

/// A caption above its value.
pub fn readout(ui: &mut egui::Ui, caption_text: &str, value: impl Into<egui::WidgetText>) {
    ui.vertical(|ui| {
        ui.style_mut().wrap_mode = Some(egui::TextWrapMode::Extend);
        ui.spacing_mut().item_spacing.y = 0.0;
        ui.label(caption(caption_text));
        ui.label(value);
    });
}

pub fn severity_color(severity: MavSeverity) -> Color32 {
    match severity {
        MavSeverity::MAV_SEVERITY_EMERGENCY
        | MavSeverity::MAV_SEVERITY_ALERT
        | MavSeverity::MAV_SEVERITY_CRITICAL
        | MavSeverity::MAV_SEVERITY_ERROR => WARNING,
        MavSeverity::MAV_SEVERITY_WARNING => CAUTION,
        _ => TEXT,
    }
}

/// The non-colour cue for messages at warning level or higher.
pub fn severity_prefix(severity: MavSeverity) -> &'static str {
    if severity as u8 <= MavSeverity::MAV_SEVERITY_WARNING as u8 {
        "⚠ "
    } else {
        ""
    }
}

pub fn bar(progress: f32) -> egui::ProgressBar {
    egui::ProgressBar::new(progress)
        .corner_radius(RADIUS_CONTROL)
        .fill(COMMAND_FILL)
}
