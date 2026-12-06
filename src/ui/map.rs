use std::collections::BTreeMap;

use eframe::egui::{self, Align2, Color32, FontId, Pos2, Shape, Stroke, Vec2};
use walkers::{Map, MapMemory, Projector, Tiles, lat_lon};

/// The map centre while no vehicle sends a position.
const DEFAULT_POSITION: (f64, f64) = (51.493_689_362_5, 7.420_122_207_9);

use super::{theme, units};
use crate::manager::Traffic;
use crate::mission::{self, FenceShape, PlanItem};
use crate::tiles::{MapTiles, Source};
use crate::vehicle::Vehicle;

const VEHICLE_ZOOM: f64 = 17.0;
/// The zoom at the default position, before a vehicle sends its position.
const DEFAULT_ZOOM: f64 = 15.0;
const GRAB_RADIUS: f32 = 14.0;

pub struct MapView {
    memory: MapMemory,
    satellite: MapTiles,
    street: MapTiles,
    pub source: Source,
    zoomed_to_vehicle: bool,
    /// Screen positions of the markers of the edited layer in the last frame, for grabbing them.
    markers: Vec<(usize, Pos2)>,
    dragging: Option<usize>,
    /// (south-west, north-east) of the last frame, for offline downloads.
    pub visible: Option<((f64, f64), (f64, f64))>,
}

/// The mission, the fence and the rally points.
pub struct Layers<'a> {
    pub mission: &'a mut [PlanItem],
    pub fence: &'a mut [PlanItem],
    pub rally: &'a mut [PlanItem],
    /// The survey area, as fence polygon vertices, and the lines that the survey will fly.
    pub survey: &'a mut [PlanItem],
    pub survey_lines: &'a [PlanItem],
    /// The routes of leader and followers in a formation. The leader route replaces the mission line.
    pub formation: &'a [Vec<(f64, f64)>],
    /// Positions of the RTK corrections: the GGA position, the reference stations, the mountpoint.
    pub points: &'a [MapPoint],
}

/// A position with a one-letter symbol in a square and a name beside it.
pub struct MapPoint {
    pub at: (f64, f64),
    pub symbol: &'static str,
    pub name: String,
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Layer {
    Mission,
    Fence,
    Rally,
    Survey,
    Formation,
}

pub struct VehicleMarker<'a> {
    pub vehicle: &'a Vehicle,
    pub system: u8,
    pub active: bool,
}

impl MapView {
    pub fn new(ctx: &egui::Context) -> Self {
        let mut memory = MapMemory::default();
        let _ = memory.set_zoom(DEFAULT_ZOOM);
        Self {
            memory,
            satellite: MapTiles::new(Source::Satellite, ctx),
            street: MapTiles::new(Source::Street, ctx),
            source: Source::Satellite,
            zoomed_to_vehicle: false,
            markers: Vec::new(),
            dragging: None,
            visible: None,
        }
    }

    pub fn follow_vehicle(&mut self) {
        self.memory.follow_my_position();
    }

    pub fn following(&self) -> bool {
        self.memory.detached().is_none()
    }

    pub fn zoom(&self) -> f64 {
        self.memory.zoom()
    }

    /// The centre of the visible map, where new fence shapes go.
    pub fn centre(&self) -> Option<(f64, f64)> {
        self.visible.map(|((s, w), (n, e))| ((s + n) / 2.0, (w + e) / 2.0))
    }

    pub fn refresh_offline(&mut self) {
        self.satellite.refresh();
        self.street.refresh();
    }

    /// Draws the map with overlays. The markers of the `edit` layer can be dragged, and a click on empty map
    /// returns its (lat, lon).
    pub fn show(
        &mut self,
        ui: &mut egui::Ui,
        vehicles: &[VehicleMarker],
        traffic: &BTreeMap<u32, Traffic>,
        layers: Layers,
        edit: Option<Layer>,
    ) -> Option<(f64, f64)> {
        let editable = edit.is_some();
        let active = vehicles.iter().find(|v| v.active).map(|v| v.vehicle);
        let position = active.and_then(|v| v.position);
        if position.is_some() && !self.zoomed_to_vehicle {
            self.zoomed_to_vehicle = true;
            let _ = self.memory.set_zoom(VEHICLE_ZOOM);
            self.memory.follow_my_position();
        }

        let (pressed, down, pointer) = ui.input(|i| {
            (
                i.pointer.primary_pressed(),
                i.pointer.primary_down(),
                i.pointer.interact_pos(),
            )
        });
        if !down {
            self.dragging = None;
        }
        if editable
            && pressed
            && let Some(p) = pointer
        {
            self.dragging = self
                .markers
                .iter()
                .find(|(_, m)| m.distance(p) < GRAB_RADIUS)
                .map(|(i, _)| *i);
        }
        let dragging = self.dragging;

        let (lat, lon) = position.unwrap_or(DEFAULT_POSITION);
        let tiles = match self.source {
            Source::Satellite => &mut self.satellite,
            Source::Street => &mut self.street,
        };
        let attribution = tiles.attribution().text;
        let markers = &mut self.markers;
        let visible = &mut self.visible;

        // The map draws no tiles itself: `MapTiles::paint` fades them in.
        Map::new(None, &mut self.memory, lat_lon(lat, lon))
            .double_click_to_zoom(!editable)
            .zoom_with_ctrl(false)
            // A held marker must not pan the map as well.
            .drag_pan_buttons(if dragging.is_some() {
                egui::DragPanButtons::empty()
            } else {
                egui::DragPanButtons::PRIMARY
            })
            .show(ui, |ui, response, projector, _| {
                tiles.paint(ui.painter(), projector);
                let rect = response.rect;
                let sw = projector.unproject(rect.left_bottom().to_vec2());
                let ne = projector.unproject(rect.right_top().to_vec2());
                *visible = Some(((sw.y(), sw.x()), (ne.y(), ne.x())));

                let Layers {
                    mission,
                    fence,
                    rally,
                    survey,
                    survey_lines,
                    formation,
                    points,
                } = layers;
                {
                    let edited: &mut [PlanItem] = match edit {
                        Some(Layer::Fence) => &mut *fence,
                        Some(Layer::Rally) => &mut *rally,
                        Some(Layer::Survey) => &mut *survey,
                        _ => &mut *mission,
                    };
                    if let (Some(i), Some(p)) = (dragging, pointer) {
                        let at = projector.unproject(p.to_vec2());
                        if let Some(item) = edited.get_mut(i) {
                            item.lat = at.y();
                            item.lon = at.x();
                        }
                    }
                    *markers = if editable {
                        edited
                            .iter()
                            .enumerate()
                            .filter(|(_, it)| it.has_position())
                            .map(|(i, it)| (i, to_screen(projector, (it.lat, it.lon))))
                            .collect()
                    } else {
                        Vec::new()
                    };
                }

                let painter = ui.painter();
                let grabbed = |layer| dragging.filter(|_| edit == Some(layer));
                draw_fence(
                    painter,
                    projector,
                    fence,
                    edit == Some(Layer::Fence),
                    grabbed(Layer::Fence),
                    false,
                );
                draw_fence(painter, projector, survey, true, grabbed(Layer::Survey), true);
                let lines: Vec<Pos2> = survey_lines
                    .iter()
                    .filter(|it| it.has_position())
                    .map(|it| to_screen(projector, (it.lat, it.lon)))
                    .collect();
                painter.add(Shape::line(lines, Stroke::new(1.5, theme::DARK.command)));
                for (k, path) in formation.iter().enumerate().skip(1) {
                    let line: Vec<Pos2> = path.iter().map(|&p| to_screen(projector, p)).collect();
                    let Some(&start) = line.first() else { continue };
                    painter.add(Shape::line(
                        line.clone(),
                        Stroke::new(3.5, Color32::from_black_alpha(160)),
                    ));
                    painter.add(Shape::line(line, Stroke::new(1.5, theme::DARK.text)));
                    painter.circle(
                        start,
                        9.0,
                        Color32::from_black_alpha(200),
                        Stroke::new(1.5, theme::DARK.text),
                    );
                    painter.text(
                        start,
                        Align2::CENTER_CENTER,
                        format!("F{k}"),
                        FontId::proportional(theme::TYPE_CAPTION),
                        theme::DARK.text,
                    );
                }
                if let Some(leader) = formation.first() {
                    let line: Vec<Pos2> = leader.iter().map(|&p| to_screen(projector, p)).collect();
                    route_line(painter, line);
                }
                draw_mission(
                    painter,
                    projector,
                    mission,
                    grabbed(Layer::Mission),
                    formation.is_empty(),
                );
                draw_rally(painter, projector, rally, grabbed(Layer::Rally));
                for v in vehicles {
                    draw_trail(painter, projector, v.vehicle, v.active);
                }
                if let Some(home) = active.and_then(|v| v.home) {
                    let p = to_screen(projector, home);
                    painter.circle(
                        p,
                        10.0,
                        Color32::from_black_alpha(190),
                        Stroke::new(2.0, theme::DARK.text),
                    );
                    painter.text(
                        p,
                        Align2::CENTER_CENTER,
                        "H",
                        FontId::proportional(theme::TYPE_CAPTION),
                        theme::DARK.text,
                    );
                }
                for p in points {
                    draw_point(painter, to_screen(projector, p.at), p);
                }
                for t in traffic.values() {
                    draw_traffic(painter, to_screen(projector, (t.lat, t.lon)), t, active);
                }
                for v in vehicles {
                    if let Some(pos) = v.vehicle.position {
                        let label = (vehicles.len() > 1).then_some(v.system);
                        draw_vehicle(painter, to_screen(projector, pos), v.vehicle, v.active, label);
                    }
                }
                let corner = rect.center_bottom() + Vec2::new(0.0, -6.0);
                painter.text(
                    corner,
                    Align2::CENTER_BOTTOM,
                    attribution,
                    FontId::proportional(theme::TYPE_CAPTION),
                    theme::DARK.muted,
                );

                if editable && dragging.is_none() && response.clicked() {
                    let click = response.interact_pointer_pos()?;
                    let p = projector.unproject(click.to_vec2());
                    return Some((p.y(), p.x()));
                }
                None
            })
            .inner
    }
}

fn to_screen(projector: &Projector, (lat, lon): (f64, f64)) -> Pos2 {
    projector.project(lat_lon(lat, lon)).to_pos2()
}

/// Traffic this close to the vehicle is drawn as an advisory.
const ADVISORY_M: (f64, f32) = (1000.0, 150.0);

fn draw_traffic(painter: &egui::Painter, at: Pos2, t: &Traffic, own: Option<&Vehicle>) {
    let own = own.filter(|v| v.position.is_some());
    let (close, label) = match own {
        Some(v) => {
            let (lat, lon) = v.position.unwrap_or_default();
            let dn = (t.lat - lat) * 111_320.0;
            let de = (t.lon - lon) * 111_320.0 * lat.to_radians().cos();
            let dz = t.alt_m - v.alt_amsl_m;
            let close = (dn * dn + de * de).sqrt() < ADVISORY_M.0 && dz.abs() < ADVISORY_M.1;
            (close, format!("{} {}", t.callsign, units::distance(dz, 0, true)))
        }
        None => (false, format!("{} {}", t.callsign, units::distance(t.alt_m, 0, false))),
    };
    let color = if close { theme::DARK.caution } else { theme::DARK.text };
    let r = 7.0;
    let diamond = vec![
        at + Vec2::new(0.0, -r),
        at + Vec2::new(r, 0.0),
        at + Vec2::new(0.0, r),
        at + Vec2::new(-r, 0.0),
    ];
    // Filled when close, so the advisory does not rely on colour alone.
    let fill = if close { color } else { Color32::from_black_alpha(160) };
    painter.add(Shape::convex_polygon(diamond, fill, Stroke::new(1.5, color)));
    let dir = Vec2::angled((t.heading_deg - 90.0).to_radians());
    painter.line_segment([at + dir * r, at + dir * (r + 8.0)], Stroke::new(1.5, color));
    painter.text(
        at + Vec2::new(r + 4.0, r),
        Align2::LEFT_TOP,
        label,
        FontId::proportional(theme::TYPE_CAPTION),
        color,
    );
}

fn draw_trail(painter: &egui::Painter, projector: &Projector, vehicle: &Vehicle, active: bool) {
    let points: Vec<Pos2> = vehicle.trail.iter().map(|p| to_screen(projector, *p)).collect();
    let color = if active { theme::DARK.text } else { theme::DARK.muted };
    if points.len() > 1 {
        painter.add(Shape::line(points, Stroke::new(2.0, color.gamma_multiply(0.5))));
    }
}

fn draw_vehicle(painter: &egui::Painter, at: Pos2, vehicle: &Vehicle, active: bool, label: Option<u8>) {
    let color = match (vehicle.connected(), active) {
        (false, _) => theme::DARK.warning,
        (true, true) => theme::DARK.text,
        (true, false) => theme::DARK.muted,
    };
    let rot = egui::emath::Rot2::from_angle(vehicle.heading_deg.to_radians());
    let shape = [
        Vec2::new(0.0, -16.0),
        Vec2::new(11.0, 12.0),
        Vec2::new(0.0, 6.0),
        Vec2::new(-11.0, 12.0),
    ];
    painter.add(Shape::convex_polygon(
        shape.iter().map(|v| at + rot * *v).collect(),
        color,
        Stroke::new(2.0, Color32::BLACK),
    ));
    if let Some(system) = label {
        let pos = at + Vec2::new(18.0, -18.0);
        painter.text(
            pos,
            Align2::LEFT_BOTTOM,
            system.to_string(),
            FontId::proportional(theme::TYPE_CAPTION),
            color,
        );
    }
}

/// A dark edge keeps the rust route readable over bright imagery.
fn route_line(painter: &egui::Painter, line: Vec<Pos2>) {
    painter.add(Shape::line(
        line.clone(),
        Stroke::new(4.0, Color32::from_black_alpha(160)),
    ));
    painter.add(Shape::line(line, Stroke::new(2.0, theme::DARK.command)));
}

fn draw_mission(
    painter: &egui::Painter,
    projector: &Projector,
    mission: &[PlanItem],
    dragging: Option<usize>,
    line: bool,
) {
    let points: Vec<(usize, Pos2)> = mission
        .iter()
        .enumerate()
        .filter(|(_, it)| it.has_position())
        .map(|(i, it)| (i, to_screen(projector, (it.lat, it.lon))))
        .collect();
    if line && points.len() > 1 {
        let line = mission::smooth_path(mission, mission::SPLINE_STEP_M / 2.0, 1.0)
            .into_iter()
            .map(|(lat, lon, _, _)| to_screen(projector, (lat, lon)))
            .collect();
        route_line(painter, line);
    }
    for &(i, p) in &points {
        let radius = if dragging == Some(i) { 14.0 } else { 11.0 };
        painter.circle(
            p,
            radius,
            Color32::from_black_alpha(200),
            Stroke::new(2.0, theme::DARK.command),
        );
        painter.text(
            p,
            Align2::CENTER_CENTER,
            (i + 1).to_string(),
            FontId::proportional(theme::TYPE_CAPTION),
            theme::DARK.text,
        );
    }
}

/// Inclusion shapes are olive, exclusion shapes red. Vertex handles show while the fence is edited.
fn draw_fence(
    painter: &egui::Painter,
    projector: &Projector,
    items: &[PlanItem],
    editing: bool,
    dragging: Option<usize>,
    survey_area: bool,
) {
    let color = |inclusion| {
        if survey_area {
            theme::DARK.text
        } else if inclusion {
            theme::DARK.engaged
        } else {
            theme::DARK.warning
        }
    };
    let pos = |i: usize| to_screen(projector, (items[i].lat, items[i].lon));
    let handle = |i: usize, color| {
        if editing {
            let size = if dragging == Some(i) { 14.0 } else { 10.0 };
            let r = egui::Rect::from_center_size(pos(i), Vec2::splat(size));
            painter.rect(
                r,
                1,
                Color32::from_black_alpha(200),
                Stroke::new(2.0, color),
                egui::StrokeKind::Inside,
            );
        }
    };
    for shape in mission::fence_shapes(items) {
        match shape {
            FenceShape::Polygon {
                inclusion,
                items: range,
            } => {
                let ring: Vec<Pos2> = range.clone().map(pos).collect();
                let c = color(inclusion);
                painter.add(Shape::closed_line(
                    ring.clone(),
                    Stroke::new(4.0, Color32::from_black_alpha(160)),
                ));
                painter.add(Shape::closed_line(ring, Stroke::new(2.0, c)));
                range.for_each(|i| handle(i, c));
            }
            FenceShape::Circle { inclusion, item } => {
                let it = &items[item];
                let north = to_screen(projector, (it.lat + it.params[0] as f64 / 111_320.0, it.lon));
                let centre = pos(item);
                let radius = centre.distance(north);
                let c = color(inclusion);
                painter.circle_stroke(centre, radius, Stroke::new(4.0, Color32::from_black_alpha(160)));
                painter.circle_stroke(centre, radius, Stroke::new(2.0, c));
                handle(item, c);
            }
            FenceShape::ReturnPoint(item) => {
                label_marker(painter, pos(item), "F", theme::DARK.engaged, dragging == Some(item));
            }
        }
    }
}

fn draw_rally(painter: &egui::Painter, projector: &Projector, items: &[PlanItem], dragging: Option<usize>) {
    for (i, it) in items.iter().enumerate() {
        let p = to_screen(projector, (it.lat, it.lon));
        label_marker(painter, p, "R", theme::DARK.caution, dragging == Some(i));
    }
}

/// A square, so that it is not taken for a mission, rally or home marker.
fn draw_point(painter: &egui::Painter, at: Pos2, point: &MapPoint) {
    let square = egui::Rect::from_center_size(at, Vec2::splat(18.0));
    painter.rect(
        square,
        theme::RADIUS_CONTROL,
        Color32::from_black_alpha(200),
        Stroke::new(2.0, theme::DARK.caution),
        egui::StrokeKind::Inside,
    );
    let font = FontId::proportional(theme::TYPE_CAPTION);
    painter.text(
        at,
        Align2::CENTER_CENTER,
        point.symbol,
        font.clone(),
        theme::DARK.caution,
    );
    let galley = painter.layout_no_wrap(point.name.clone(), font, theme::DARK.text);
    let label = egui::Rect::from_min_size(
        egui::pos2(square.right() + theme::SPACE_1, at.y - galley.size().y / 2.0),
        galley.size(),
    )
    .expand(2.0);
    painter.rect_filled(label, theme::RADIUS_CONTROL, Color32::from_black_alpha(170));
    painter.galley(label.min + Vec2::splat(2.0), galley, theme::DARK.text);
}

fn label_marker(painter: &egui::Painter, p: Pos2, text: &str, color: Color32, grabbed: bool) {
    let radius = if grabbed { 14.0 } else { 10.0 };
    painter.circle(p, radius, Color32::from_black_alpha(200), Stroke::new(2.0, color));
    painter.text(
        p,
        Align2::CENTER_CENTER,
        text,
        FontId::proportional(theme::TYPE_CAPTION),
        color,
    );
}
