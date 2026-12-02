//! Map tile sources with an offline store that is filled ahead of a flight.

use std::collections::HashMap;
use std::f64::consts::PI;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

use eframe::egui;
use walkers::sources::{Attribution, OpenStreetMap, TileUrls};
use walkers::{HttpOptions, HttpTiles, Tile, TileId, TilePiece, Tiles};

/// Larger areas belong in a proper tile package; this keeps a misclick from hammering the tile server.
pub const MAX_DOWNLOAD_TILES: usize = 20_000;
const TEXTURE_CACHE_MAX: usize = 400;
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

fn base_dir() -> Option<PathBuf> {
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

impl Tiles for MapTiles {
    fn at(&mut self, id: TileId) -> Option<TilePiece> {
        if let Some(texture) = self.offline_tile(id) {
            let full = egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0));
            return Some(TilePiece::new(Tile::Raster(texture), full));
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
            ctx.request_repaint();
        }
        state.finished.store(true, Ordering::Relaxed);
        ctx.request_repaint();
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
