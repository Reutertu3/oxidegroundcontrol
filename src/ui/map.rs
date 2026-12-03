use std::collections::BTreeMap;

use eframe::egui::{self, Align2, Color32, FontId, Pos2, Shape, Stroke, Vec2};
use walkers::{Map, MapMemory, Projector, Tiles, lat_lon};

use super::{theme, units};
use crate::manager::Traffic;
use crate::mission::PlanItem;
use crate::tiles::{MapTiles, Source};
use crate::vehicle::Vehicle;

const VEHICLE_ZOOM: f64 = 17.0;
const WORLD_ZOOM: f64 = 3.0;
const GRAB_RADIUS: f32 = 14.0;

pub struct MapView {
    memory: MapMemory,
    satellite: MapTiles,
    street: MapTiles,
    pub source: Source,
    zoomed_to_vehicle: bool,
    /// Screen positions of mission markers in the last frame, for grabbing them.
    markers: Vec<(usize, Pos2)>,
    dragging: Option<usize>,
    /// (south-west, north-east) of the last frame, for offline downloads.
    pub visible: Option<((f64, f64), (f64, f64))>,
}

pub struct VehicleMarker<'a> {
    pub vehicle: &'a Vehicle,
    pub system: u8,
    pub active: bool,
}

impl MapView {
    pub fn new(ctx: &egui::Context) -> Self {
        let mut memory = MapMemory::default();
        let _ = memory.set_zoom(WORLD_ZOOM);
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

    pub fn refresh_offline(&mut self) {
        self.satellite.refresh();
        self.street.refresh();
    }

    /// Draws the map with overlays. When `editable`, mission markers can be dragged and a click on empty map
    /// returns its (lat, lon).
    pub fn show(
        &mut self,
        ui: &mut egui::Ui,
        vehicles: &[VehicleMarker],
        traffic: &BTreeMap<u32, Traffic>,
        mission: &mut [PlanItem],
        editable: bool,
    ) -> Option<(f64, f64)> {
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

        let (lat, lon) = position.unwrap_or((0.0, 0.0));
        let tiles = match self.source {
            Source::Satellite => &mut self.satellite,
            Source::Street => &mut self.street,
        };
        let attribution = tiles.attribution().text;
        let markers = &mut self.markers;
        let visible = &mut self.visible;

        Map::new(Some(tiles), &mut self.memory, lat_lon(lat, lon))
            .double_click_to_zoom(!editable)
            .zoom_with_ctrl(false)
            .panning(dragging.is_none())
            .show(ui, |ui, response, projector, _| {
                let rect = response.rect;
                let sw = projector.unproject(rect.left_bottom().to_vec2());
                let ne = projector.unproject(rect.right_top().to_vec2());
                *visible = Some(((sw.y(), sw.x()), (ne.y(), ne.x())));

                if let (Some(i), Some(p)) = (dragging, pointer) {
                    let at = projector.unproject(p.to_vec2());
                    if let Some(item) = mission.get_mut(i) {
                        item.lat = at.y();
                        item.lon = at.x();
                    }
                }

                let painter = ui.painter();
                *markers = draw_mission(painter, projector, mission, dragging);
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

fn draw_mission(
    painter: &egui::Painter,
    projector: &Projector,
    mission: &[PlanItem],
    dragging: Option<usize>,
) -> Vec<(usize, Pos2)> {
    let points: Vec<(usize, Pos2)> = mission
        .iter()
        .enumerate()
        .filter(|(_, it)| it.has_position())
        .map(|(i, it)| (i, to_screen(projector, (it.lat, it.lon))))
        .collect();
    if points.len() > 1 {
        let line: Vec<Pos2> = points.iter().map(|(_, p)| *p).collect();
        // A dark edge keeps the rust route readable over bright imagery.
        painter.add(Shape::line(
            line.clone(),
            Stroke::new(4.0, Color32::from_black_alpha(160)),
        ));
        painter.add(Shape::line(line, Stroke::new(2.0, theme::DARK.command)));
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
    points
}
