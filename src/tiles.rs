//! Map tile sources with an offline store that is filled ahead of a flight.

use std::collections::HashMap;
use std::f64::consts::PI;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

use eframe::egui;
use walkers::sources::{Attribution, OpenStreetMap, TileUrls};
use walkers::{HttpOptions, HttpTiles, Projector, Tile, TileId, TilePiece, Tiles, lat_lon};

/// Larger areas belong in a proper tile package; this keeps a misclick from hammering the tile server.
pub const MAX_DOWNLOAD_TILES: usize = 20_000;
const TEXTURE_CACHE_MAX: usize = 400;
/// A sharp tile that arrives fades in over its blurred stand-in in this time, in seconds.
const FADE: f64 = 0.3;
/// A tile drawn this recently, in seconds, can stand in for another while that one fades in.
const RECENT: f64 = 5.0;
/// Tiles that the fade remembers. Past this, it starts again; then the tiles on screen show without a fade.
/// After a zoom out, the loaded tiles of up to this many zoom levels above stand in.
const STAND_IN_LEVELS: u8 = 3;
/// The map loads the tiles this many zoom levels below the view, as blurred stand-ins.
const LOW_RES_LEVELS: u8 = 2;
const FADE_MEMORY_MAX: usize = 4000;
const FULL_UV: egui::Rect = egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0));
const USER_AGENT: &str = "OxideGroundControl/0.1";

struct EsriImagery;

impl TileUrls for EsriImagery {
    fn tile_url(&self, t: TileId) -> String {
        format!(
            "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{}/{}/{}",
            t.zoom, t.y, t.x
        )
    }

    fn attribution(&self) -> Attribution {
        Attribution {
            text: "Esri, Maxar, Earthstar Geographics",
            url: "https://www.esri.com",
            logo_light: None,
            logo_dark: None,
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Source {
    Satellite,
    Street,
}

impl Source {
    fn name(self) -> &'static str {
        match self {
            Source::Satellite => "esri",
            Source::Street => "osm",
        }
    }

    /// OpenStreetMap's tile policy forbids bulk downloading.
    pub fn allows_offline(self) -> bool {
        self == Source::Satellite
    }
}

pub fn base_dir() -> Option<PathBuf> {
    let base = std::env::var_os("XDG_CACHE_HOME")
        .map(PathBuf::from)
        .or_else(|| std::env::var_os("LOCALAPPDATA").map(PathBuf::from))
        .or_else(|| std::env::var_os("HOME").map(|h| PathBuf::from(h).join(".cache")))?;
    Some(base.join("oxide-gcs"))
}

fn offline_dir(source: Source) -> Option<PathBuf> {
    Some(base_dir()?.join("offline").join(source.name()))
}

fn tile_path(dir: &Path, t: TileId) -> PathBuf {
    dir.join(t.zoom.to_string())
        .join(t.x.to_string())
        .join(format!("{}.tile", t.y))
}

impl TileUrls for Source {
    fn tile_url(&self, t: TileId) -> String {
        match self {
            Source::Satellite => EsriImagery.tile_url(t),
            Source::Street => OpenStreetMap.tile_url(t),
        }
    }

    fn attribution(&self) -> Attribution {
        match self {
            Source::Satellite => EsriImagery.attribution(),
            Source::Street => OpenStreetMap.attribution(),
        }
    }
}

/// Online tiles with an offline store in front of them.
pub struct MapTiles {
    online: HttpTiles,
    offline: Option<PathBuf>,
    textures: HashMap<TileId, Option<egui::TextureHandle>>,
    ctx: egui::Context,
    /// When each tile was first drawn sharp.
    sharp_since: HashMap<TileId, f64>,
    /// When each tile was last drawn sharp and opaque.
    drawn: HashMap<TileId, f64>,
    /// The blurred stand-in of each tile that was not loaded when it was drawn. Only these tiles fade in.
    waited: HashMap<TileId, Option<TilePiece>>,
}

impl MapTiles {
    pub fn new(source: Source, ctx: &egui::Context) -> Self {
        let options = HttpOptions {
            cache: base_dir().map(|d| d.join("tiles").join(source.name())),
            user_agent: Some(walkers::HeaderValue::from_static(USER_AGENT)),
            ..Default::default()
        };
        Self {
            online: HttpTiles::with_options(source, options, ctx.clone()),
            offline: offline_dir(source),
            textures: HashMap::new(),
            ctx: ctx.clone(),
            sharp_since: HashMap::new(),
            drawn: HashMap::new(),
            waited: HashMap::new(),
        }
    }

    /// Forget which tiles were missing, after a download added some.
    pub fn refresh(&mut self) {
        self.textures.clear();
    }

    fn offline_tile(&mut self, id: TileId) -> Option<egui::TextureHandle> {
        if let Some(cached) = self.textures.get(&id) {
            return cached.clone();
        }
        if self.textures.len() > TEXTURE_CACHE_MAX {
            self.textures.clear();
        }
        let texture = self.offline.as_ref().and_then(|dir| {
            let bytes = std::fs::read(tile_path(dir, id)).ok()?;
            let image = image::load_from_memory(&bytes).ok()?.to_rgba8();
            let size = [image.width() as usize, image.height() as usize];
            let color = egui::ColorImage::from_rgba_unmultiplied(size, &image);
            Some(
                self.ctx
                    .load_texture(format!("tile-{}-{}-{}", id.zoom, id.x, id.y), color, Default::default()),
            )
        });
        self.textures.insert(id, texture.clone());
        texture
    }
}

impl MapTiles {
    /// Paints the tiles of the map view. A tile that is not loaded yet shows the tiles of the zoom level above
    /// that are loaded (after a zoom out), on the blurred tile of a lower zoom level (after a zoom in). When the
    /// tile comes, it fades in over them.
    pub fn paint(&mut self, painter: &egui::Painter, projector: &Projector) {
        if self.sharp_since.len() > FADE_MEMORY_MAX {
            self.sharp_since.clear();
            self.drawn.clear();
            self.waited.clear();
        }
        let rect = projector.map_rect();
        let zoom = projector.zoom().round().clamp(0.0, 25.0) as u8;
        let nw = projector.unproject(rect.left_top().to_vec2());
        let se = projector.unproject(rect.right_bottom().to_vec2());
        let (x0, y0) = tile_xy(nw.y(), nw.x(), zoom);
        let (x1, y1) = tile_xy(se.y(), se.x(), zoom);
        let now = painter.ctx().input(|i| i.time);
        // Load ahead, the low-resolution cover first: then a blurred stand-in is there before the sharp tiles.
        let low = zoom.saturating_sub(LOW_RES_LEVELS);
        let shift = zoom - low;
        for x in (x0 >> shift).saturating_sub(1)..=(x1 >> shift) + 1 {
            for y in (y0 >> shift).saturating_sub(1)..=(y1 >> shift) + 1 {
                self.preload(TileId { x, y, zoom: low });
            }
        }
        for x in x0.saturating_sub(1)..=x1 + 1 {
            for y in y0.saturating_sub(1)..=y1 + 1 {
                if x < x0 || x > x1 || y < y0 || y > y1 {
                    self.preload(TileId { x, y, zoom });
                }
            }
        }
        let mut fading = false;
        for x in x0..=x1 {
            for y in y0..=y1 {
                fading |= self.paint_tile(painter, projector, TileId { x, y, zoom }, now);
            }
        }
        if fading {
            painter.ctx().request_repaint_after(crate::FRAME);
        }
    }

    /// Returns true while the tile fades in.
    fn paint_tile(&mut self, painter: &egui::Painter, projector: &Projector, id: TileId, now: f64) -> bool {
        let rect = tile_rect(projector, id);
        let piece = self.at(id);
        let sharp = piece.as_ref().is_some_and(|p| p.uv == FULL_UV);
        let alpha = if sharp {
            let since = match self.sharp_since.get(&id) {
                Some(since) => *since,
                // Drawn sharp for the first time: it fades in when something stands in for it. That is so when it
                // loaded while its blurred stand-in showed, and when the zoom level changed (the tiles of the level
                // before are on screen).
                None => {
                    let fade = self.waited.contains_key(&id) || self.stand_in_from_level_change(id, now);
                    let since = if fade { now } else { now - FADE };
                    self.sharp_since.insert(id, since);
                    since
                }
            };
            ease(((now - since) / FADE).clamp(0.0, 1.0))
        } else {
            let stand_in = piece.as_ref().map(|p| TilePiece::new(p.tile.clone(), p.uv));
            self.waited.insert(id, stand_in);
            0.0
        };
        if alpha < 1.0 {
            // The stand-in: the blurred part of a lower zoom level, then the sharp tiles of the level above.
            if let Some(Some(lower)) = self.waited.get(&id) {
                draw(painter, rect, lower, 1.0);
            }
            self.paint_sharper(painter, projector, id, now, STAND_IN_LEVELS);
        }
        if let Some(p) = piece.filter(|_| sharp) {
            draw(painter, rect, &p, alpha);
            if alpha >= 1.0 {
                self.drawn.insert(id, now);
            }
        }
        sharp && alpha < 1.0
    }

    /// Starts to load a tile that is not drawn yet.
    fn preload(&mut self, id: TileId) {
        if id.x < 1 << id.zoom && id.y < 1 << id.zoom {
            let _ = self.at(id);
        }
    }

    fn recent(&self, id: TileId, now: f64) -> bool {
        self.drawn.get(&id).is_some_and(|t| now - t < RECENT)
    }

    /// After a change of the zoom level: true when a tile of the level above was on screen here, or when the tile of
    /// the level below was. The tile of the level below becomes the blurred stand-in.
    fn stand_in_from_level_change(&mut self, id: TileId, now: f64) -> bool {
        if children(id).iter().any(|c| self.recent(*c, now)) {
            return true;
        }
        let Some(zoom) = id.zoom.checked_sub(1) else {
            return false;
        };
        let parent = TileId {
            x: id.x / 2,
            y: id.y / 2,
            zoom,
        };
        if !self.recent(parent, now) {
            return false;
        }
        let Some(p) = self.at(parent).filter(|p| p.uv == FULL_UV) else {
            return false;
        };
        let corner = egui::pos2((id.x % 2) as f32 * 0.5, (id.y % 2) as f32 * 0.5);
        let uv = egui::Rect::from_min_size(corner, egui::vec2(0.5, 0.5));
        self.waited.insert(id, Some(TilePiece::new(p.tile, uv)));
        true
    }

    /// Paints the loaded tiles of the `levels` zoom levels above `id` on its place, the nearest first.
    fn paint_sharper(&mut self, painter: &egui::Painter, projector: &Projector, id: TileId, now: f64, levels: u8) {
        if levels == 0 {
            return;
        }
        for child in children(id) {
            if self.recent(child, now)
                && let Some(p) = self.at(child).filter(|p| p.uv == FULL_UV)
            {
                draw(painter, tile_rect(projector, child), &p, 1.0);
            } else {
                self.paint_sharper(painter, projector, child, now, levels - 1);
            }
        }
    }
}

/// Ease-in-out: the fade starts and ends softly.
fn ease(t: f64) -> f32 {
    (t * t * (3.0 - 2.0 * t)) as f32
}

fn children(id: TileId) -> [TileId; 4] {
    let (x, y, zoom) = (id.x * 2, id.y * 2, id.zoom + 1);
    [(0, 0), (1, 0), (0, 1), (1, 1)].map(|(dx, dy)| TileId {
        x: x + dx,
        y: y + dy,
        zoom,
    })
}

fn draw(painter: &egui::Painter, rect: egui::Rect, piece: &TilePiece, alpha: f32) {
    let Tile::Raster(texture) = &piece.tile;
    painter.image(texture.id(), rect, piece.uv, egui::Color32::WHITE.gamma_multiply(alpha));
}

/// Where tile `id` is on the screen.
fn tile_rect(projector: &Projector, id: TileId) -> egui::Rect {
    let corner = |x: u32, y: u32| {
        let (lat, lon) = tile_corner(x, y, id.zoom);
        projector.project(lat_lon(lat, lon)).to_pos2()
    };
    egui::Rect::from_min_max(corner(id.x, id.y), corner(id.x + 1, id.y + 1))
}

/// Latitude and longitude of the north-west corner of tile x/y (Web Mercator).
fn tile_corner(x: u32, y: u32, zoom: u8) -> (f64, f64) {
    let n = 2f64.powi(zoom as i32);
    let lon = x as f64 / n * 360.0 - 180.0;
    let lat = (PI * (1.0 - 2.0 * y as f64 / n)).sinh().atan().to_degrees();
    (lat, lon)
}

impl Tiles for MapTiles {
    fn at(&mut self, id: TileId) -> Option<TilePiece> {
        if let Some(texture) = self.offline_tile(id) {
            return Some(TilePiece::new(Tile::Raster(texture), FULL_UV));
        }
        self.online.at(id)
    }

    fn attribution(&self) -> Attribution {
        self.online.attribution()
    }

    fn tile_size(&self) -> u32 {
        256
    }
}

/// Tile x/y containing a position at a zoom level (Web Mercator).
pub fn tile_xy(lat: f64, lon: f64, zoom: u8) -> (u32, u32) {
    let n = 2f64.powi(zoom as i32);
    let lat = lat.clamp(-85.0511, 85.0511).to_radians();
    let x = ((lon + 180.0) / 360.0 * n).floor().clamp(0.0, n - 1.0);
    let y = ((1.0 - (lat.tan() + 1.0 / lat.cos()).ln() / PI) / 2.0 * n)
        .floor()
        .clamp(0.0, n - 1.0);
    (x as u32, y as u32)
}

/// Number of tiles covering a lat/lon box, without listing them (a world view holds billions).
pub fn count_tiles(south_west: (f64, f64), north_east: (f64, f64), zooms: std::ops::RangeInclusive<u8>) -> u64 {
    zooms
        .map(|zoom| {
            let (x0, y1) = tile_xy(south_west.0, south_west.1, zoom);
            let (x1, y0) = tile_xy(north_east.0, north_east.1, zoom);
            (x1.saturating_sub(x0) as u64 + 1) * (y1.saturating_sub(y0) as u64 + 1)
        })
        .sum()
}

/// All tiles covering a lat/lon box between two zoom levels.
pub fn tiles_in(south_west: (f64, f64), north_east: (f64, f64), zooms: std::ops::RangeInclusive<u8>) -> Vec<TileId> {
    let mut out = Vec::new();
    for zoom in zooms {
        let (x0, y1) = tile_xy(south_west.0, south_west.1, zoom);
        let (x1, y0) = tile_xy(north_east.0, north_east.1, zoom);
        for x in x0..=x1 {
            for y in y0..=y1 {
                out.push(TileId { x, y, zoom });
            }
        }
    }
    out
}

pub struct Download {
    pub total: usize,
    pub done: AtomicUsize,
    pub failed: AtomicUsize,
    pub cancel: AtomicBool,
    pub finished: AtomicBool,
    /// Set once the map has picked up the finished download.
    pub refreshed: AtomicBool,
}

pub fn start_download(source: Source, tiles: Vec<TileId>, ctx: egui::Context) -> Arc<Download> {
    let job = Arc::new(Download {
        total: tiles.len(),
        done: AtomicUsize::new(0),
        failed: AtomicUsize::new(0),
        cancel: AtomicBool::new(false),
        finished: AtomicBool::new(false),
        refreshed: AtomicBool::new(false),
    });
    let state = job.clone();
    std::thread::spawn(move || {
        let client = reqwest::blocking::Client::builder().user_agent(USER_AGENT).build();
        let (Some(dir), Ok(client)) = (offline_dir(source), client) else {
            state.failed.store(state.total, Ordering::Relaxed);
            state.finished.store(true, Ordering::Relaxed);
            return;
        };
        for id in tiles {
            if state.cancel.load(Ordering::Relaxed) {
                break;
            }
            let path = tile_path(&dir, id);
            let ok = path.exists() || fetch(&client, &source.tile_url(id), &path).is_ok();
            if !ok {
                state.failed.fetch_add(1, Ordering::Relaxed);
            }
            state.done.fetch_add(1, Ordering::Relaxed);
            ctx.request_repaint_after(crate::FRAME);
        }
        state.finished.store(true, Ordering::Relaxed);
        ctx.request_repaint_after(crate::FRAME);
    });
    job
}

fn fetch(client: &reqwest::blocking::Client, url: &str, path: &Path) -> Result<(), Box<dyn std::error::Error>> {
    let bytes = client.get(url).send()?.error_for_status()?.bytes()?;
    std::fs::create_dir_all(path.parent().ok_or("bad path")?)?;
    std::fs::write(path, bytes)?;
    Ok(())
}

/// Size of the offline store on disk, in bytes.
pub fn offline_size(source: Source) -> u64 {
    fn walk(p: &Path) -> u64 {
        std::fs::read_dir(p)
            .into_iter()
            .flatten()
            .flatten()
            .map(|e| match e.metadata() {
                Ok(m) if m.is_dir() => walk(&e.path()),
                Ok(m) => m.len(),
                Err(_) => 0,
            })
            .sum()
    }
    offline_dir(source).map_or(0, |d| walk(&d))
}

pub fn clear_offline(source: Source) {
    if let Some(d) = offline_dir(source) {
        let _ = std::fs::remove_dir_all(d);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Talks to the real tile server: `cargo test -- --ignored`.
    #[test]
    #[ignore]
    fn downloaded_tile_is_served_offline() {
        let ctx = egui::Context::default();
        let tile = TileId { x: 0, y: 0, zoom: 0 };
        let job = start_download(Source::Satellite, vec![tile], ctx.clone());
        while !job.finished.load(Ordering::Relaxed) {
            std::thread::sleep(std::time::Duration::from_millis(50));
        }
        assert_eq!(job.failed.load(Ordering::Relaxed), 0);
        let mut tiles = MapTiles::new(Source::Satellite, &ctx);
        assert!(tiles.offline_tile(tile).is_some());
    }

    #[test]
    fn tile_corner_is_the_inverse_of_tile_xy() {
        for (x, y, zoom) in [(0, 0, 0), (34_000, 21_800, 16), (5, 9, 4)] {
            let (lat, lon) = tile_corner(x, y, zoom);
            // A point just inside the corner is in the same tile.
            assert_eq!(tile_xy(lat - 1e-9, lon + 1e-9, zoom), (x, y));
        }
        assert_eq!(
            children(TileId { x: 3, y: 5, zoom: 7 })[3],
            TileId { x: 7, y: 11, zoom: 8 }
        );
    }

    #[test]
    fn tile_math_matches_known_tiles() {
        // Zurich at zoom 10 is tile 536/358 in the standard slippy-map scheme.
        assert_eq!(tile_xy(47.3769, 8.5417, 10), (536, 358));
        assert_eq!(tile_xy(0.0, 0.0, 0), (0, 0));
        let tiles = tiles_in((47.37, 8.53), (47.38, 8.55), 10..=11);
        assert!(tiles.iter().any(|t| t.zoom == 10 && t.x == 536 && t.y == 358));
        assert!(tiles.iter().all(|t| t.zoom == 10 || t.zoom == 11));
        assert_eq!(count_tiles((47.37, 8.53), (47.38, 8.55), 10..=11), tiles.len() as u64);
        // The whole world at zoom 18 must be counted, not listed.
        assert_eq!(count_tiles((-89.0, -180.0), (89.0, 180.0), 18..=18), 1 << 36);
    }
}
