//! Design tokens and shared widgets. The values and their roles are documented in DESIGN.md.

use std::sync::Arc;
use std::sync::atomic::{AtomicU8, Ordering};

use eframe::egui::{
    self, Color32, CornerRadius, FontData, FontDefinitions, FontFamily, FontId, Frame, Margin, RichText, Shadow,
    Stroke, TextStyle, Vec2,
};
use mavlink::dialects::ardupilotmega::MavSeverity;

const fn hex(rgb: u32) -> Color32 {
    Color32::from_rgb((rgb >> 16) as u8, (rgb >> 8) as u8, rgb as u8)
}

/// The colour roles of one theme. DESIGN.md gives the values and the measured contrast.
pub struct Palette {
    pub surface: Color32,
    pub raised: Color32,
    pub hover: Color32,
    pub pressed: Color32,
    pub hairline: Color32,
    pub control_stroke: Color32,
    pub text: Color32,
    pub muted: Color32,
    pub command: Color32,
    pub command_fill: Color32,
    pub on_command: Color32,
    pub engaged: Color32,
    pub caution: Color32,
    pub warning: Color32,
    pub field: Color32,
    pub spin_cw: Color32,
    pub spin_ccw: Color32,
}

pub const DARK: Palette = Palette {
    surface: Color32::from_rgba_premultiplied(39, 39, 32, 235),
    raised: hex(0x36352D),
    hover: hex(0x424137),
    pressed: hex(0x4E4C41),
    hairline: hex(0x3D3C33),
    control_stroke: hex(0x8C8778),
    text: hex(0xF7EDDC),
    muted: hex(0xB8AE9C),
    command: hex(0xF29C72),
    command_fill: hex(0xB34C2A),
    on_command: hex(0xF7EDDC),
    engaged: hex(0xABBD86),
    caution: hex(0xF0B24A),
    warning: hex(0xFF7370),
    field: hex(0x0B0F13),
    spin_cw: hex(0x7FC97F),
    spin_ccw: hex(0x7FB2E5),
};

pub const LIGHT: Palette = Palette {
    surface: Color32::from_rgba_premultiplied(227, 218, 203, 235),
    raised: hex(0xEDE1CA),
    hover: hex(0xE4D6BC),
    pressed: hex(0xD9C9AC),
    hairline: hex(0xDCCFB7),
    control_stroke: hex(0x7A7465),
    text: hex(0x2A2A23),
    muted: hex(0x5C574B),
    command: hex(0x9A3B1C),
    command_fill: hex(0xB34C2A),
    on_command: hex(0xF7EDDC),
    engaged: hex(0x4E5B33),
    caution: hex(0x8A5700),
    warning: hex(0xB0241D),
    field: hex(0xFFFAF1),
    spin_cw: hex(0x2F6B2F),
    spin_ccw: hex(0x24578F),
};

/// Glass: a cool tint at 84 % over the map, light edges, white overlays for controls. Without a blur behind it,
/// 84 % keeps all text pairs at 5.3:1 or more, also over a white map tile (DESIGN.md, Colour).
pub const GLASS: Palette = Palette {
    surface: Color32::from_rgba_premultiplied(15, 21, 29, 214),
    raised: Color32::from_rgba_premultiplied(20, 20, 20, 20),
    hover: Color32::from_rgba_premultiplied(36, 36, 36, 36),
    pressed: Color32::from_rgba_premultiplied(56, 56, 56, 56),
    hairline: Color32::from_rgba_premultiplied(51, 51, 51, 51),
    control_stroke: Color32::from_rgba_premultiplied(140, 140, 140, 140),
    text: hex(0xF2F6FA),
    muted: hex(0xC9D3DE),
    command: hex(0xA8D1FF),
    command_fill: hex(0x2F6FD6),
    on_command: hex(0xFFFFFF),
    engaged: hex(0xA8E09A),
    caution: hex(0xF7CD66),
    warning: hex(0xFF9A9A),
    field: Color32::from_rgba_premultiplied(0, 0, 0, 77),
    spin_cw: hex(0x9ADB9A),
    spin_ccw: hex(0xA3CBF2),
};

/// The look of the interface: Settings, General, Theme.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Look {
    #[default]
    Dark,
    Bright,
    Glass,
}

static LOOK: AtomicU8 = AtomicU8::new(0);

pub fn look() -> Look {
    match LOOK.load(Ordering::Relaxed) {
        1 => Look::Bright,
        2 => Look::Glass,
        _ => Look::Dark,
    }
}

pub fn palette() -> &'static Palette {
    match look() {
        Look::Dark => &DARK,
        Look::Bright => &LIGHT,
        Look::Glass => &GLASS,
    }
}

/// Panel and control radii: Glass has larger, softer corners.
pub fn radius_panel() -> u8 {
    if look() == Look::Glass {
        GLASS_RADIUS_PANEL
    } else {
        RADIUS_PANEL
    }
}

pub fn radius_control() -> u8 {
    if look() == Look::Glass {
        GLASS_RADIUS_CONTROL
    } else {
        RADIUS_CONTROL
    }
}

macro_rules! roles {
    ($($role:ident),*) => {
        $(pub fn $role() -> Color32 {
            palette().$role
        })*
    };
}
roles!(
    surface,
    hairline,
    text,
    muted,
    command,
    command_fill,
    on_command,
    engaged,
    caution,
    warning,
    spin_cw,
    spin_ccw
);

// Spacing.
pub const SPACE_1: f32 = 4.0;
pub const SPACE_2: f32 = 8.0;
pub const SPACE_3: f32 = 12.0;
pub const SPACE_4: f32 = 16.0;
pub const SPACE_6: f32 = 24.0;
pub const EDGE: f32 = SPACE_3;
/// Hover and press colour changes, in seconds.
pub const ANIMATION_TIME: f32 = 0.08;
pub const BAR_HEIGHT: f32 = 48.0;

// Radii.
pub const RADIUS_CONTROL: u8 = 2;
pub const RADIUS_PANEL: u8 = 4;
pub const GLASS_RADIUS_CONTROL: u8 = 8;
pub const GLASS_RADIUS_PANEL: u8 = 14;

// Type scale.
pub const TYPE_TITLE: f32 = 18.0;
pub const TYPE_READOUT: f32 = 22.0;
pub const TYPE_BODY: f32 = 14.0;
pub const TYPE_DATA: f32 = 14.0;
pub const TYPE_CAPTION: f32 = 12.0;

pub const CONTROL_HEIGHT: f32 = 28.0;
pub const COMMAND_HEIGHT: f32 = 32.0;
pub const CHIP_HEIGHT: f32 = 22.0;
/// A square button with a drawn symbol (window and media controls).
pub const ICON_BUTTON: f32 = 24.0;
/// Side of the motor order diagram in Setup, Motors.
pub const MOTOR_DIAGRAM: f32 = 240.0;
/// Width of a motor slider. The sliders and the diagram fit in the Setup content column.
pub const MOTOR_SLIDER: f32 = 180.0;
/// Setup, Parameters and Settings: the width of the centred panel. All tabs have it; wider content scrolls.
pub const PANEL_WIDTH: f32 = 1040.0;
/// The Connections window. All tabs have this width.
pub const LINKS_WIDTH: f32 = 860.0;
/// The Vehicle GPS window.
pub const GPS_WIDTH: f32 = 640.0;
/// The Battery window, and the height of its discharge graph.
pub const BATTERY_WIDTH: f32 = 640.0;
pub const BATTERY_GRAPH_HEIGHT: f32 = 220.0;
/// The fix and satellite graph of the Vehicle GPS window.
pub const GPS_GRAPH_HEIGHT: f32 = 160.0;
/// The GPS graph gets lower on a low screen, to this height.
pub const GPS_GRAPH_MIN: f32 = 100.0;
/// The Telemetry radio window, and the height of its three graphs together.
pub const RADIO_WIDTH: f32 = 640.0;
pub const RADIO_GRAPH_HEIGHT: f32 = 240.0;
/// The quality ribbon beside a signal value: bad, weak and good bands, and a marker at the value.
pub const RADIO_RIBBON: egui::Vec2 = egui::vec2(64.0, 4.0);
/// Setup, ESC: the card of one ESC and the slider of a setting.
pub const ESC_CARD: f32 = 150.0;
pub const SETTING_SLIDER: f32 = 180.0;
/// Setup, Modes of Betaflight: the bar of one activation range, 900 to 2100 µs.
pub const MODE_RANGE_BAR: egui::Vec2 = egui::vec2(240.0, 12.0);
/// A text setting of a Betaflight board in Setup, Configuration.
pub const TEXT_FIELD: f32 = 160.0;
/// Setup, OSD: the largest width of the OSD preview.
pub const OSD_PREVIEW: f32 = 720.0;
/// The video behind the OSD preview and its character grid, the same in both themes.
pub const OSD_VIDEO: Color32 = Color32::from_rgb(0x1C, 0x22, 0x28);
pub const OSD_GRID: Color32 = Color32::from_rgba_premultiplied(14, 14, 14, 14);
/// The edge of the cells that X and Y reach, when the video frame has more cells (OpenIPC). White at 18 %.
pub const OSD_REACH: Color32 = Color32::from_rgba_premultiplied(46, 46, 46, 46);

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
        style.animation_time = ANIMATION_TIME;

        let s = &mut style.spacing;
        s.item_spacing = Vec2::splat(SPACE_2);
        s.button_padding = Vec2::new(SPACE_3, SPACE_1);
        s.interact_size = Vec2::new(40.0, CONTROL_HEIGHT);
        s.window_margin = Margin::same(SPACE_4 as i8);
        s.menu_margin = Margin::same(SPACE_2 as i8);
        s.indent = SPACE_4;
        s.scroll = egui::style::ScrollStyle::thin();
    });
    set_look(ctx, look());
}

/// Selects the palette, radii and shadows for all panels and widgets.
pub fn set_look(ctx: &egui::Context, l: Look) {
    LOOK.store(l as u8, Ordering::Relaxed);
    let p = palette();
    let (panel_radius, control_radius) = (radius_panel(), radius_control());
    ctx.all_styles_mut(|style| {
        style.visuals.dark_mode = l != Look::Bright;
        let v = &mut style.visuals;
        v.panel_fill = p.surface;
        v.window_fill = p.surface;
        v.window_stroke = Stroke::new(1.0, p.hairline);
        v.window_corner_radius = CornerRadius::same(panel_radius);
        v.menu_corner_radius = CornerRadius::same(panel_radius);
        v.window_shadow = panel_shadow();
        v.popup_shadow = Shadow {
            offset: [0, 4],
            blur: 12,
            spread: 0,
            color: Color32::from_black_alpha(100),
        };
        v.extreme_bg_color = p.field;
        v.faint_bg_color = p.raised;
        v.selection.bg_fill = p.command_fill;
        v.selection.stroke = Stroke::new(1.0, p.on_command);
        v.hyperlink_color = p.command;
        v.text_cursor.stroke = Stroke::new(2.0, p.command);

        let w = &mut v.widgets;
        w.noninteractive.bg_stroke = Stroke::new(1.0, p.hairline);
        w.noninteractive.fg_stroke = Stroke::new(1.0, p.text);
        w.noninteractive.corner_radius = CornerRadius::same(control_radius);
        for (state, fill, stroke) in [
            (&mut w.inactive, p.raised, p.control_stroke),
            (&mut w.hovered, p.hover, p.muted),
            (&mut w.active, p.pressed, p.text),
            (&mut w.open, p.hover, p.muted),
        ] {
            state.corner_radius = CornerRadius::same(control_radius);
            state.weak_bg_fill = fill;
            state.bg_fill = fill;
            state.bg_stroke = Stroke::new(1.0, stroke);
            state.fg_stroke = Stroke::new(1.0, p.text);
            state.expansion = 0.0;
        }
    });
}

fn panel_shadow() -> Shadow {
    if look() == Look::Glass {
        // A wide, soft shadow lifts the translucent panel off the map.
        Shadow {
            offset: [0, 10],
            blur: 32,
            spread: 0,
            color: Color32::from_black_alpha(90),
        }
    } else {
        Shadow {
            offset: [0, 6],
            blur: 20,
            spread: 0,
            color: Color32::from_black_alpha(102),
        }
    }
}

pub fn panel() -> Frame {
    Frame::new()
        .fill(surface())
        .stroke(Stroke::new(1.0, hairline()))
        .corner_radius(radius_panel())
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
    let bar = egui::Area::new(egui::Id::unique("top_bar"))
        .fixed_pos([0.0, 0.0])
        .show(ctx, |ui| {
            Frame::new()
                .fill(surface())
                .inner_margin(Margin::symmetric(SPACE_4 as i8, 0))
                .show(ui, |ui| {
                    ui.set_width(width - 2.0 * SPACE_4);
                    ui.spacing_mut().item_spacing.y = 0.0;
                    ui.vertical(add);
                });
            let r = ui.min_rect();
            ui.painter()
                .hline(r.x_range(), r.bottom() - 0.5, Stroke::new(1.0, hairline()));
        });
    let height = bar.response.rect.height();
    ctx.data_mut(|d| d.insert_temp(egui::Id::unique("top_bar_height"), height));
}

/// One row of the top bar, `BAR_HEIGHT` high. A wrapping row grows by a row height for each line.
pub fn bar_row<R>(ui: &mut egui::Ui, wrap: bool, add: impl FnOnce(&mut egui::Ui) -> R) -> egui::InnerResponse<R> {
    let layout = egui::Layout::left_to_right(egui::Align::Center).with_main_wrap(wrap);
    ui.allocate_ui_with_layout(egui::vec2(ui.available_width(), BAR_HEIGHT), layout, |ui| {
        ui.set_min_height(BAR_HEIGHT);
        if wrap {
            ui.spacing_mut().item_spacing.y = SPACE_2;
        }
        add(ui)
    })
}

/// Where the panels start: below the top bar, which has one or more rows.
pub fn content_top(ctx: &egui::Context) -> f32 {
    ctx.data(|d| d.get_temp(egui::Id::unique("top_bar_height")))
        .unwrap_or(BAR_HEIGHT)
        + EDGE
}

pub fn title(ui: &mut egui::Ui, text: &str) {
    ui.label(RichText::new(text).heading());
}

/// The heading of a section in a panel, 16 below the section above it.
pub fn section(ui: &mut egui::Ui, text: &str) {
    ui.add_space(SPACE_4);
    ui.label(RichText::new(text).strong());
    ui.add_space(SPACE_1);
}

pub fn caption(text: impl Into<String>) -> RichText {
    RichText::new(text).size(TYPE_CAPTION).color(muted())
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
    egui::Button::new(RichText::new(text).color(on_command())).fill(command_fill())
}

/// The symbols of [`icon_button`], drawn as lines in a 12 × 12 area.
#[derive(Clone, Copy)]
pub enum Icon {
    Play,
    Stop,
    /// A line at the bottom.
    Minimize,
    /// A square.
    Maximize,
    /// Two squares, one behind the other.
    Restore,
    /// Corners that point out.
    Expand,
    /// Corners that point in.
    Shrink,
    /// A square and an arrow out of it.
    Detach,
    /// A square and an arrow into it.
    Attach,
}

/// A square button with a symbol. `name` is the tooltip and the accessible name.
pub fn icon_button(ui: &mut egui::Ui, icon: Icon, name: &str) -> egui::Response {
    let (rect, response) = ui.allocate_exact_size(Vec2::splat(ICON_BUTTON), egui::Sense::click());
    response.widget_info(|| egui::WidgetInfo::labeled(egui::Role::Button, ui.is_enabled(), name));
    let v = ui.style().interact(&response);
    let painter = ui.painter();
    painter.rect(
        rect,
        RADIUS_CONTROL,
        v.weak_bg_fill,
        v.bg_stroke,
        egui::StrokeKind::Inside,
    );
    let color = v.fg_stroke.color;
    let line = Stroke::new(1.5, color);
    let a = egui::Rect::from_center_size(rect.center(), Vec2::splat(12.0));
    let p = |x: f32, y: f32| a.min + Vec2::new(x, y);
    // An L at corner (x, y) with arms of 4 that point in the direction (dx, dy). Also an arrow head.
    let corner = |x: f32, y: f32, dx: f32, dy: f32| {
        painter.line(vec![p(x + 4.0 * dx, y), p(x, y), p(x, y + 4.0 * dy)], line);
    };
    match icon {
        Icon::Play => {
            let shape = egui::Shape::convex_polygon(vec![p(2.0, 0.0), p(12.0, 6.0), p(2.0, 12.0)], color, Stroke::NONE);
            painter.add(shape);
        }
        Icon::Stop => {
            painter.rect_filled(a.shrink(1.0), 0.0, color);
        }
        Icon::Minimize => {
            painter.line_segment([p(1.0, 11.0), p(11.0, 11.0)], line);
        }
        Icon::Maximize => {
            painter.rect_stroke(a.shrink(1.0), 0.0, line, egui::StrokeKind::Middle);
        }
        Icon::Restore => {
            painter.line(
                vec![p(4.0, 3.0), p(4.0, 1.0), p(11.0, 1.0), p(11.0, 8.0), p(9.0, 8.0)],
                line,
            );
            painter.rect_stroke(
                egui::Rect::from_min_max(p(1.0, 4.0), p(8.0, 11.0)),
                0.0,
                line,
                egui::StrokeKind::Middle,
            );
        }
        Icon::Expand => {
            corner(1.0, 1.0, 1.0, 1.0);
            corner(11.0, 1.0, -1.0, 1.0);
            corner(1.0, 11.0, 1.0, -1.0);
            corner(11.0, 11.0, -1.0, -1.0);
        }
        Icon::Shrink => {
            corner(4.0, 4.0, -1.0, -1.0);
            corner(8.0, 4.0, 1.0, -1.0);
            corner(4.0, 8.0, -1.0, 1.0);
            corner(8.0, 8.0, 1.0, 1.0);
        }
        Icon::Detach => {
            painter.line_segment([p(1.5, 10.5), p(10.5, 1.5)], line);
            corner(10.5, 1.5, -1.0, 1.0);
            corner(1.5, 10.5, 1.0, -1.0);
        }
        Icon::Attach => {
            painter.line_segment([p(11.0, 1.0), p(7.0, 5.0)], line);
            painter.line_segment([p(1.0, 11.0), p(5.0, 7.0)], line);
            corner(7.0, 5.0, 1.0, -1.0);
            corner(5.0, 7.0, -1.0, 1.0);
        }
    }
    response.on_hover_text(name)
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

/// Readouts that open a window: one click area. On hover they look like a button (`hover` fill, `control_stroke`
/// frame); while the window is open they have a `command` frame, as a selected item.
pub fn clickable_readouts(ui: &mut egui::Ui, open: bool, hint: &str, add: impl FnOnce(&mut egui::Ui)) -> bool {
    // The fill goes below the readouts: its place in the paint list is kept before they are drawn.
    let background = ui.painter().add(egui::Shape::Noop);
    let response = ui
        .scope_builder(egui::UiBuilder::new().sense(egui::Sense::click()), |ui| {
            // Selectable text would take the click.
            ui.style_mut().interaction.selectable_labels = false;
            add(ui);
        })
        .response
        .on_hover_cursor(egui::CursorIcon::PointingHand)
        .on_hover_text(hint);
    let p = palette();
    let hover = ui
        .ctx()
        .animate_bool_with_time(response.id, response.hovered(), ANIMATION_TIME);
    let rect = response.rect.expand(SPACE_1);
    let fill = Color32::TRANSPARENT.lerp_to_gamma(
        if response.is_pointer_button_down_on() {
            p.pressed
        } else {
            p.hover
        },
        hover,
    );
    let stroke = if open {
        egui::Stroke::new(1.0, p.command)
    } else {
        egui::Stroke::new(1.0, Color32::TRANSPARENT.lerp_to_gamma(p.control_stroke, hover))
    };
    ui.painter().set(
        background,
        egui::epaint::RectShape::new(rect, RADIUS_CONTROL, fill, stroke, egui::StrokeKind::Outside),
    );
    response.clicked()
}

pub fn severity_color(severity: MavSeverity) -> Color32 {
    match severity {
        MavSeverity::MAV_SEVERITY_EMERGENCY
        | MavSeverity::MAV_SEVERITY_ALERT
        | MavSeverity::MAV_SEVERITY_CRITICAL
        | MavSeverity::MAV_SEVERITY_ERROR => warning(),
        MavSeverity::MAV_SEVERITY_WARNING => caution(),
        MavSeverity::MAV_SEVERITY_DEBUG => muted(),
        _ => text(),
    }
}

/// The level word of a message that needs attention, for the message list.
pub fn severity_word(severity: MavSeverity) -> Option<&'static str> {
    match severity {
        MavSeverity::MAV_SEVERITY_EMERGENCY => Some("EMERGENCY"),
        MavSeverity::MAV_SEVERITY_ALERT => Some("ALERT"),
        MavSeverity::MAV_SEVERITY_CRITICAL => Some("CRITICAL"),
        MavSeverity::MAV_SEVERITY_ERROR => Some("ERROR"),
        MavSeverity::MAV_SEVERITY_WARNING => Some("WARNING"),
        _ => None,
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
        .fill(command_fill())
}
