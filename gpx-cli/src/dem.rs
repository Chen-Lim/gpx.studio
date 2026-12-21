//! Digital Elevation Model (DEM) provider engine.
//!
//! Supports Terrarium-encoded WebP/PNG elevation tiles (matching `gpx.studio`),
//! offline SQLite region stores (`dem.sqlite`), and on-demand HTTPS tile fetching
//! with strict separation (online tiles are cached in memory only and never written to disk).

use std::collections::{HashMap, HashSet};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use image::RgbImage;
use rayon::prelude::*;
use reqwest::blocking::Client;
use rusqlite::{Connection, OpenFlags, OptionalExtension, params};

use crate::config::Config;
use crate::region::{RegionManifest, list_regions};
use crate::types::{BBox, CliError, CliResult, DataMode, LatLon};

/// Maximum Web Mercator latitude (EPSG:3857 bounds).
const MAX_MERCATOR_LAT: f64 = 85.051_128_779_806_6;

/// Abstraction over elevation data sources (offline region packs, online tiles, etc.).
pub trait DemProvider {
    /// Returns elevation in meters at `(lat, lon)`.
    fn elevation(&self, lat: f64, lon: f64) -> CliResult<f64>;

    /// Batch elevation lookup for a slice of coordinates.
    fn elevations(&self, coords: &[LatLon]) -> CliResult<Vec<f64>> {
        coords
            .iter()
            .map(|c| self.elevation(c.lat, c.lon))
            .collect()
    }
}

/// Placeholder no-op provider kept for backwards compatibility and tests.
pub struct StubDemProvider;

impl DemProvider for StubDemProvider {
    fn elevation(&self, _lat: f64, _lon: f64) -> CliResult<f64> {
        Err(CliError::OfflineDataMissing(
            "DEM provider not yet implemented".to_owned(),
        ))
    }
}

/// Converts WGS84 `(lon, lat)` to fractional Web Mercator tile coordinates `(x, y)` at `zoom`.
pub fn point_to_tile_fraction(lon: f64, lat: f64, zoom: u8) -> (f64, f64) {
    let n = 2.0_f64.powi(i32::from(zoom));
    let clamped_lat = lat.clamp(-MAX_MERCATOR_LAT, MAX_MERCATOR_LAT);
    let lat_rad = clamped_lat.to_radians();

    let x = ((lon + 180.0) / 360.0) * n;
    let y = (1.0 - (lat_rad.tan() + 1.0 / lat_rad.cos()).ln() / std::f64::consts::PI) * 0.5 * n;
    (x, y)
}

/// Converts fractional tile coordinates `(fx, fy)` into clamped integer tile indices `(tx, ty)`.
#[inline]
fn tile_index_from_fraction(fx: f64, fy: f64, zoom: u8) -> (u32, u32) {
    let max_idx = ((1u64 << zoom) - 1) as i64;
    let tx = (fx.floor() as i64).clamp(0, max_idx) as u32;
    let ty = (fy.floor() as i64).clamp(0, max_idx) as u32;
    (tx, ty)
}

/// Converts WGS84 `(lon, lat)` to integer Web Mercator tile indices `(x, y)` at `zoom`.
pub fn point_to_tile(lon: f64, lat: f64, zoom: u8) -> (u32, u32) {
    let (fx, fy) = point_to_tile_fraction(lon, lat, zoom);
    tile_index_from_fraction(fx, fy, zoom)
}

/// Returns all `(x, y)` Web Mercator tiles covering `bbox` at `zoom`.
pub fn bbox_to_tiles(bbox: &BBox, zoom: u8) -> Vec<(u32, u32)> {
    // In Web Mercator, north has smaller Y and south has larger Y.
    let (x0, y0) = point_to_tile(bbox.west, bbox.north, zoom);
    let (x1, y1) = point_to_tile(bbox.east, bbox.south, zoom);
    let (x_min, x_max) = if x0 <= x1 { (x0, x1) } else { (x1, x0) };
    let (y_min, y_max) = if y0 <= y1 { (y0, y1) } else { (y1, y0) };

    let mut tiles = Vec::with_capacity(((x_max - x_min + 1) * (y_max - y_min + 1)) as usize);
    for x in x_min..=x_max {
        for y in y_min..=y_max {
            tiles.push((x, y));
        }
    }
    tiles
}

/// Decodes a Terrarium RGB pixel into elevation in meters.
///
/// Formula: `-32768.0 + r * 256.0 + g + b / 256.0`.
#[inline]
pub fn decode_terrarium_rgb(r: u8, g: u8, b: u8) -> f64 {
    -32768.0 + (r as f64) * 256.0 + (g as f64) + (b as f64) / 256.0
}

/// Encodes an elevation in meters into a Terrarium RGB pixel `(r, g, b)`.
#[inline]
pub fn encode_terrarium_rgb(elevation_m: f64) -> (u8, u8, u8) {
    let shifted = (elevation_m + 32_768.0).clamp(0.0, 65_535.996_093_75);
    let fixed = (shifted * 256.0).round() as u32;
    let r = ((fixed >> 16) & 0xFF) as u8;
    let g = ((fixed >> 8) & 0xFF) as u8;
    let b = (fixed & 0xFF) as u8;
    (r, g, b)
}

/// Decodes a raw WebP or PNG DEM tile buffer into an `image::RgbImage`.
pub fn decode_tile_image(bytes: &[u8]) -> CliResult<RgbImage> {
    let dyn_img = image::load_from_memory(bytes)
        .map_err(|e| CliError::FileError(format!("failed to decode DEM tile image: {e}")))?;
    Ok(dyn_img.to_rgb8())
}

/// Bilinearly samples a Terrarium-encoded tile at normalized tile coordinates `frac_x, frac_y` in `[0, 1]`.
///
/// Clamps boundary neighbors `x + 1` / `y + 1` to `width - 1` / `height - 1`.
pub fn sample_tile_bilinear(img: &RgbImage, frac_x: f64, frac_y: f64) -> f64 {
    let w = img.width();
    let h = img.height();
    if w == 0 || h == 0 {
        return 0.0;
    }

    let px = frac_x.clamp(0.0, 1.0) * (w as f64);
    let py = frac_y.clamp(0.0, 1.0) * (h as f64);

    let x0 = (px.floor() as u32).min(w - 1);
    let y0 = (py.floor() as u32).min(h - 1);
    let x1 = (x0 + 1).min(w - 1);
    let y1 = (y0 + 1).min(h - 1);

    let dx = (px - x0 as f64).clamp(0.0, 1.0);
    let dy = (py - y0 as f64).clamp(0.0, 1.0);

    let sample = |x: u32, y: u32| -> f64 {
        let p = img.get_pixel(x, y);
        decode_terrarium_rgb(p[0], p[1], p[2])
    };

    let v00 = sample(x0, y0);
    let v10 = sample(x1, y0);
    let v01 = sample(x0, y1);
    let v11 = sample(x1, y1);

    let top = v00 * (1.0 - dx) + v10 * dx;
    let bottom = v01 * (1.0 - dx) + v11 * dx;
    top * (1.0 - dy) + bottom * dy
}

/// Substitutes `{z}`, `{x}`, `{y}` placeholders in a DEM tile URL template.
pub fn render_dem_url(template: &str, z: u8, x: u32, y: u32) -> String {
    template
        .replace("{z}", &z.to_string())
        .replace("{x}", &x.to_string())
        .replace("{y}", &y.to_string())
}

/// Canonical SQLite tile store backing `<region>/dem.sqlite`.
pub struct DemTileStore {
    conn: Connection,
}

impl DemTileStore {
    /// Opens (or creates) a read-write DEM SQLite database and ensures the canonical schema exists.
    pub fn open(path: &Path) -> CliResult<Self> {
        if let Some(parent) = path.parent()
            && !parent.as_os_str().is_empty()
        {
            std::fs::create_dir_all(parent)?;
        }
        let conn = Connection::open(path).map_err(|e| {
            CliError::FileError(format!(
                "failed to open DEM sqlite '{}': {e}",
                path.display()
            ))
        })?;
        conn.execute_batch(
            "CREATE TABLE IF NOT EXISTS tiles (
                z INTEGER NOT NULL,
                x INTEGER NOT NULL,
                y INTEGER NOT NULL,
                data BLOB NOT NULL,
                etag TEXT,
                last_modified TEXT,
                fetched_at TEXT NOT NULL,
                PRIMARY KEY (z, x, y)
            );",
        )
        .map_err(|e| {
            CliError::FileError(format!(
                "failed to initialize DEM sqlite schema '{}': {e}",
                path.display()
            ))
        })?;
        Ok(Self { conn })
    }

    /// Opens an existing DEM SQLite database strictly read-only (never creates or modifies files).
    pub fn open_read_only(path: &Path) -> CliResult<Self> {
        let conn = Connection::open_with_flags(
            path,
            OpenFlags::SQLITE_OPEN_READ_ONLY | OpenFlags::SQLITE_OPEN_NO_MUTEX,
        )
        .map_err(|e| {
            CliError::FileError(format!(
                "failed to open DEM sqlite read-only '{}': {e}",
                path.display()
            ))
        })?;
        Ok(Self { conn })
    }

    /// Retrieves raw tile image bytes for `(z, x, y)`, if present.
    pub fn get_tile(&self, z: u8, x: u32, y: u32) -> CliResult<Option<Vec<u8>>> {
        let mut stmt = self
            .conn
            .prepare_cached("SELECT data FROM tiles WHERE z = ?1 AND x = ?2 AND y = ?3")
            .map_err(|e| CliError::FileError(format!("DEM sqlite query error: {e}")))?;
        let data: Option<Vec<u8>> = stmt
            .query_row(params![i64::from(z), i64::from(x), i64::from(y)], |row| {
                row.get(0)
            })
            .optional()
            .map_err(|e| CliError::FileError(format!("DEM sqlite read error: {e}")))?;
        Ok(data)
    }

    /// Retrieves `(etag, last_modified)` metadata for `(z, x, y)`, if present.
    pub fn get_tile_validators(
        &self,
        z: u8,
        x: u32,
        y: u32,
    ) -> CliResult<Option<(Option<String>, Option<String>)>> {
        let mut stmt = self
            .conn
            .prepare_cached(
                "SELECT etag, last_modified FROM tiles WHERE z = ?1 AND x = ?2 AND y = ?3",
            )
            .map_err(|e| CliError::FileError(format!("DEM sqlite query error: {e}")))?;
        let row = stmt
            .query_row(params![i64::from(z), i64::from(x), i64::from(y)], |row| {
                Ok((
                    row.get::<_, Option<String>>(0)?,
                    row.get::<_, Option<String>>(1)?,
                ))
            })
            .optional()
            .map_err(|e| CliError::FileError(format!("DEM sqlite read error: {e}")))?;
        Ok(row)
    }

    /// Inserts or replaces a single tile row.
    #[allow(clippy::too_many_arguments)]
    pub fn put_tile(
        &self,
        z: u8,
        x: u32,
        y: u32,
        data: &[u8],
        etag: Option<&str>,
        last_modified: Option<&str>,
        fetched_at: &str,
    ) -> CliResult<()> {
        self.conn
            .execute(
                "INSERT OR REPLACE INTO tiles (z, x, y, data, etag, last_modified, fetched_at)
                 VALUES (?1, ?2, ?3, ?4, ?5, ?6, ?7)",
                params![
                    i64::from(z),
                    i64::from(x),
                    i64::from(y),
                    data,
                    etag,
                    last_modified,
                    fetched_at
                ],
            )
            .map_err(|e| CliError::FileError(format!("DEM sqlite write error: {e}")))?;
        Ok(())
    }

    /// Inserts or replaces a batch of tiles inside a single transaction.
    #[allow(clippy::type_complexity)]
    pub fn put_tiles_batch(
        &mut self,
        tiles: &[(
            u8,
            u32,
            u32,
            Vec<u8>,
            Option<String>,
            Option<String>,
            String,
        )],
    ) -> CliResult<()> {
        let tx = self
            .conn
            .transaction()
            .map_err(|e| CliError::FileError(format!("DEM sqlite transaction error: {e}")))?;
        {
            let mut stmt = tx
                .prepare_cached(
                    "INSERT OR REPLACE INTO tiles (z, x, y, data, etag, last_modified, fetched_at)
                     VALUES (?1, ?2, ?3, ?4, ?5, ?6, ?7)",
                )
                .map_err(|e| CliError::FileError(format!("DEM sqlite prepare error: {e}")))?;
            for (z, x, y, data, etag, last_modified, fetched_at) in tiles {
                stmt.execute(params![
                    i64::from(*z),
                    i64::from(*x),
                    i64::from(*y),
                    data,
                    etag.as_deref(),
                    last_modified.as_deref(),
                    fetched_at.as_str()
                ])
                .map_err(|e| CliError::FileError(format!("DEM sqlite insert error: {e}")))?;
            }
        }
        tx.commit()
            .map_err(|e| CliError::FileError(format!("DEM sqlite commit error: {e}")))?;
        Ok(())
    }

    /// Returns the total number of stored tiles.
    pub fn tile_count(&self) -> CliResult<u64> {
        let count: i64 = self
            .conn
            .query_row("SELECT COUNT(*) FROM tiles", [], |row| row.get(0))
            .map_err(|e| CliError::FileError(format!("DEM sqlite count error: {e}")))?;
        Ok(count.max(0) as u64)
    }

    /// Runs `PRAGMA integrity_check` and returns `true` if SQLite reports `"ok"`.
    pub fn integrity_check(&self) -> CliResult<bool> {
        let status: String = self
            .conn
            .query_row("PRAGMA integrity_check", [], |row| row.get(0))
            .map_err(|e| CliError::FileError(format!("DEM sqlite integrity_check error: {e}")))?;
        Ok(status.eq_ignore_ascii_case("ok"))
    }
}

#[derive(Debug, Clone)]
struct LocalDemRegion {
    manifest: RegionManifest,
    db_path: PathBuf,
}

/// Dual-mode DEM provider supporting offline region SQLite stores and in-memory-only online HTTPS tiles.
///
/// **Strict separation**:
/// - In `Auto` and `Offline` modes, local region `dem.sqlite` stores under `config.regions_dir()`
///   are checked first (prioritizing `preferred_region` when set).
/// - In `Offline` mode, any tile miss returns `Err(CliError::OfflineDataMissing(...))`.
/// - In `Auto` (on miss) and `Online` modes, tiles are fetched over HTTPS from `config.dem_url`
///   and cached **only** in memory for the lifetime of this provider instance. No files are ever
///   written to disk.
pub struct DualModeDemProvider {
    dem_url: String,
    default_zoom: u8,
    mode: DataMode,
    local_regions: Vec<LocalDemRegion>,
    mem_cache: Mutex<HashMap<(u8, u32, u32), Arc<RgbImage>>>,
    http_client: Client,
}

impl DualModeDemProvider {
    /// Constructs a new `DualModeDemProvider` from `config`, `mode`, and an optional `preferred_region`.
    pub fn new(
        config: &Config,
        mode: DataMode,
        preferred_region: Option<String>,
    ) -> CliResult<Self> {
        let regions_dir = config.regions_dir();
        let mut local_regions: Vec<LocalDemRegion> = Vec::new();

        if mode != DataMode::Online && regions_dir.exists() {
            let manifests = list_regions(&regions_dir)?;
            for m in manifests {
                if !m.has_dem {
                    continue;
                }
                let db_path = regions_dir.join(&m.name).join("dem.sqlite");
                if db_path.is_file() {
                    local_regions.push(LocalDemRegion {
                        manifest: m,
                        db_path,
                    });
                }
            }
            if let Some(ref pref) = preferred_region {
                local_regions.sort_by_key(|r| if &r.manifest.name == pref { 0u8 } else { 1u8 });
            }
        }

        let http_client = Client::builder()
            .timeout(Duration::from_secs(config.http_timeout_secs))
            .user_agent(&config.user_agent)
            .build()
            .map_err(|e| CliError::Network(format!("failed to initialize HTTP client: {e}")))?;

        Ok(Self {
            dem_url: config.dem_url.clone(),
            default_zoom: config.dem_zoom,
            mode,
            local_regions,
            mem_cache: Mutex::new(HashMap::new()),
            http_client,
        })
    }

    fn get_cached(&self, key: (u8, u32, u32)) -> Option<Arc<RgbImage>> {
        self.mem_cache
            .lock()
            .ok()
            .and_then(|cache| cache.get(&key).cloned())
    }

    fn put_cached(&self, key: (u8, u32, u32), img: Arc<RgbImage>) {
        if let Ok(mut cache) = self.mem_cache.lock() {
            cache.insert(key, img);
        }
    }

    fn fetch_remote_tile(&self, z: u8, x: u32, y: u32) -> CliResult<Arc<RgbImage>> {
        let url = render_dem_url(&self.dem_url, z, x, y);
        let resp = self
            .http_client
            .get(&url)
            .send()
            .map_err(|e| CliError::Network(format!("failed to fetch DEM tile {url}: {e}")))?;
        if !resp.status().is_success() {
            return Err(CliError::Network(format!(
                "DEM tile request failed with HTTP {} for {url}",
                resp.status()
            )));
        }
        let bytes = resp
            .bytes()
            .map_err(|e| CliError::Network(format!("failed to read DEM tile body {url}: {e}")))?;
        let img = Arc::new(decode_tile_image(&bytes)?);
        self.put_cached((z, x, y), Arc::clone(&img));
        Ok(img)
    }

    /// Tries to resolve a tile from installed local regions covering `pt`.
    /// Returns `Ok(Some((zoom, tile_x, tile_y, img)))` if found locally.
    #[allow(clippy::type_complexity)]
    fn try_load_local_for_point(
        &self,
        pt: LatLon,
    ) -> CliResult<Option<(u8, u32, u32, Arc<RgbImage>)>> {
        for region in &self.local_regions {
            if !region.manifest.bbox.contains(pt) {
                continue;
            }
            let z = region.manifest.dem_zoom.unwrap_or(self.default_zoom);
            let (tx, ty) = point_to_tile(pt.lon, pt.lat, z);
            if let Some(img) = self.get_cached((z, tx, ty)) {
                return Ok(Some((z, tx, ty, img)));
            }
            let store = DemTileStore::open_read_only(&region.db_path)?;
            if let Some(bytes) = store.get_tile(z, tx, ty)? {
                let img = Arc::new(decode_tile_image(&bytes)?);
                self.put_cached((z, tx, ty), Arc::clone(&img));
                return Ok(Some((z, tx, ty, img)));
            }
        }
        Ok(None)
    }
}

impl DemProvider for DualModeDemProvider {
    fn elevation(&self, lat: f64, lon: f64) -> CliResult<f64> {
        let pt = LatLon::new(lat, lon)?;

        if self.mode != DataMode::Online
            && let Some((z, tx, ty, img)) = self.try_load_local_for_point(pt)?
        {
            let (fx, fy) = point_to_tile_fraction(lon, lat, z);
            let frac_x = (fx - tx as f64).clamp(0.0, 1.0);
            let frac_y = (fy - ty as f64).clamp(0.0, 1.0);
            return Ok(sample_tile_bilinear(&img, frac_x, frac_y));
        }

        if self.mode == DataMode::Offline {
            return Err(CliError::OfflineDataMissing(format!(
                "no local DEM tile covering ({lat:.5}, {lon:.5}) at zoom {}",
                self.default_zoom
            )));
        }

        let z = self.default_zoom;
        let (fx, fy) = point_to_tile_fraction(lon, lat, z);
        let (tx, ty) = tile_index_from_fraction(fx, fy, z);
        let img = match self.get_cached((z, tx, ty)) {
            Some(cached) => cached,
            None => self.fetch_remote_tile(z, tx, ty)?,
        };
        let frac_x = (fx - tx as f64).clamp(0.0, 1.0);
        let frac_y = (fy - ty as f64).clamp(0.0, 1.0);
        Ok(sample_tile_bilinear(&img, frac_x, frac_y))
    }

    fn elevations(&self, coords: &[LatLon]) -> CliResult<Vec<f64>> {
        if coords.is_empty() {
            return Ok(Vec::new());
        }

        // Validate all coordinates up front.
        for c in coords {
            LatLon::new(c.lat, c.lon)?;
        }

        // Per-coordinate resolved tile key once found.
        let mut resolved_keys: Vec<Option<(u8, u32, u32)>> = vec![None; coords.len()];

        // Phase 1: Batch-load local tiles per region (opening each SQLite DB at most once).
        if self.mode != DataMode::Online && !self.local_regions.is_empty() {
            for region in &self.local_regions {
                let z = region.manifest.dem_zoom.unwrap_or(self.default_zoom);
                let mut needed_for_region: HashSet<(u32, u32)> = HashSet::new();
                let mut candidate_indices: Vec<(usize, u32, u32)> = Vec::new();

                for (idx, pt) in coords.iter().enumerate() {
                    if resolved_keys[idx].is_some() || !region.manifest.bbox.contains(*pt) {
                        continue;
                    }
                    let (tx, ty) = point_to_tile(pt.lon, pt.lat, z);
                    candidate_indices.push((idx, tx, ty));
                    if self.get_cached((z, tx, ty)).is_none() {
                        needed_for_region.insert((tx, ty));
                    }
                }

                if candidate_indices.is_empty() {
                    continue;
                }

                if !needed_for_region.is_empty() {
                    let store = DemTileStore::open_read_only(&region.db_path)?;
                    for (tx, ty) in needed_for_region {
                        if let Some(bytes) = store.get_tile(z, tx, ty)? {
                            let img = Arc::new(decode_tile_image(&bytes)?);
                            self.put_cached((z, tx, ty), img);
                        }
                    }
                }

                for (idx, tx, ty) in candidate_indices {
                    if self.get_cached((z, tx, ty)).is_some() {
                        resolved_keys[idx] = Some((z, tx, ty));
                    }
                }
            }
        }

        // Phase 2: Collect any unresolved coordinates and fetch unique missing remote tiles in parallel.
        let mut missing_remote: HashSet<(u8, u32, u32)> = HashSet::new();
        for (idx, pt) in coords.iter().enumerate() {
            if resolved_keys[idx].is_some() {
                continue;
            }
            if self.mode == DataMode::Offline {
                return Err(CliError::OfflineDataMissing(format!(
                    "no local DEM tile covering ({:.5}, {:.5}) at zoom {}",
                    pt.lat, pt.lon, self.default_zoom
                )));
            }
            let z = self.default_zoom;
            let (tx, ty) = point_to_tile(pt.lon, pt.lat, z);
            resolved_keys[idx] = Some((z, tx, ty));
            if self.get_cached((z, tx, ty)).is_none() {
                missing_remote.insert((z, tx, ty));
            }
        }

        if !missing_remote.is_empty() {
            let to_fetch: Vec<(u8, u32, u32)> = missing_remote.into_iter().collect();
            to_fetch.par_iter().try_for_each(|&(z, x, y)| {
                let _ = self.fetch_remote_tile(z, x, y)?;
                Ok::<(), CliError>(())
            })?;
        }

        // Phase 3: Sample all coordinates from the in-memory tile cache.
        let mut out = Vec::with_capacity(coords.len());
        for (idx, pt) in coords.iter().enumerate() {
            let (z, tx, ty) = resolved_keys[idx].ok_or_else(|| {
                CliError::OfflineDataMissing(format!(
                    "no DEM tile resolved for ({:.5}, {:.5})",
                    pt.lat, pt.lon
                ))
            })?;
            let img = self.get_cached((z, tx, ty)).ok_or_else(|| {
                CliError::General(format!("DEM tile ({z}/{tx}/{ty}) missing from cache"))
            })?;
            let (fx, fy) = point_to_tile_fraction(pt.lon, pt.lat, z);
            let frac_x = (fx - tx as f64).clamp(0.0, 1.0);
            let frac_y = (fy - ty as f64).clamp(0.0, 1.0);
            out.push(sample_tile_bilinear(&img, frac_x, frac_y));
        }

        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use image::{ImageFormat, Rgb};
    use std::io::Cursor;

    fn encode_synthetic_tile(
        width: u32,
        height: u32,
        format: ImageFormat,
        ele_fn: impl Fn(u32, u32) -> f64,
    ) -> Vec<u8> {
        let mut img = RgbImage::new(width, height);
        for y in 0..height {
            for x in 0..width {
                let (r, g, b) = encode_terrarium_rgb(ele_fn(x, y));
                img.put_pixel(x, y, Rgb([r, g, b]));
            }
        }
        let mut buf = Cursor::new(Vec::new());
        img.write_to(&mut buf, format).unwrap();
        buf.into_inner()
    }

    #[test]
    fn test_web_mercator_tile_math() {
        // Null Island (0, 0) at zoom 1 -> (1, 1), fractional (1.0, 1.0)
        let (fx, fy) = point_to_tile_fraction(0.0, 0.0, 1);
        assert!((fx - 1.0).abs() < 1e-9);
        assert!((fy - 1.0).abs() < 1e-9);
        assert_eq!(point_to_tile(0.0, 0.0, 1), (1, 1));

        // Lausanne, Switzerland (6.6323, 46.5197) at zoom 12
        let (tx, ty) = point_to_tile(6.6323, 46.5197, 12);
        assert_eq!(tx, 2123);
        assert_eq!(ty, 1448);

        // bbox_to_tiles handles north->south Y inversion
        let bbox = BBox::new(6.60, 46.50, 6.70, 46.55).unwrap();
        let tiles = bbox_to_tiles(&bbox, 12);
        assert!(tiles.contains(&(tx, ty)));
        assert!(!tiles.is_empty());
        // All tile coords unique
        let unique: HashSet<_> = tiles.iter().copied().collect();
        assert_eq!(unique.len(), tiles.len());
    }

    #[test]
    fn test_terrarium_encode_decode_and_bilinear() {
        for &ele in &[-400.0, 0.0, 512.25, 2431.75, 8848.86] {
            let (r, g, b) = encode_terrarium_rgb(ele);
            let decoded = decode_terrarium_rgb(r, g, b);
            assert!((decoded - ele).abs() < 0.01, "ele={ele}, decoded={decoded}");
        }

        // 4x4 synthetic PNG tile with linear elevation ramp: ele(x, y) = 100 + 10*x + 20*y
        let png_bytes = encode_synthetic_tile(4, 4, ImageFormat::Png, |x, y| {
            100.0 + 10.0 * (x as f64) + 20.0 * (y as f64)
        });
        let img = decode_tile_image(&png_bytes).unwrap();
        assert_eq!(img.dimensions(), (4, 4));

        // Exact pixel (1, 2): frac_x = 1/4 = 0.25, frac_y = 2/4 = 0.5 -> 100 + 10 + 40 = 150
        let v_exact = sample_tile_bilinear(&img, 0.25, 0.5);
        assert!((v_exact - 150.0).abs() < 0.05);

        // Midpoint between (1,1)=130, (2,1)=140, (1,2)=150, (2,2)=160 -> 145
        let v_mid = sample_tile_bilinear(&img, 1.5 / 4.0, 1.5 / 4.0);
        assert!((v_mid - 145.0).abs() < 0.05);

        // Boundary clamping at bottom-right corner (1.0, 1.0) -> pixel (3, 3) = 190
        let v_corner = sample_tile_bilinear(&img, 1.0, 1.0);
        assert!((v_corner - 190.0).abs() < 0.05);

        // Also test WebP decoding (lossless WebP via image crate)
        let webp_bytes = encode_synthetic_tile(4, 4, ImageFormat::WebP, |_, _| 1234.5);
        let webp_img = decode_tile_image(&webp_bytes).unwrap();
        let v_webp = sample_tile_bilinear(&webp_img, 0.5, 0.5);
        assert!((v_webp - 1234.5).abs() < 0.05);
    }

    #[test]
    fn test_sqlite_store_and_dual_mode_offline_provider() {
        let dir = tempfile::tempdir().unwrap();
        let cfg = Config {
            data_dir: dir.path().to_path_buf(),
            dem_zoom: 12,
            ..Default::default()
        };

        // Create a local region "alps-test" with a synthetic DEM tile
        let region_dir = cfg.regions_dir().join("alps-test");
        std::fs::create_dir_all(&region_dir).unwrap();
        let bbox = BBox::new(6.50, 46.45, 6.75, 46.60).unwrap();
        let manifest = RegionManifest {
            name: "alps-test".to_owned(),
            bbox,
            has_dem: true,
            has_graph: false,
            dem_zoom: Some(12),
            created_at: "2026-01-01T00:00:00Z".to_owned(),
            updated_at: None,
            dem_tile_count: 1,
            graph_nodes: 0,
            graph_edges: 0,
            source: Some("dem_only".to_owned()),
            size_bytes: 0,
        };
        std::fs::write(
            region_dir.join("manifest.json"),
            serde_json::to_string_pretty(&manifest).unwrap(),
        )
        .unwrap();

        let pt = LatLon {
            lat: 46.5197,
            lon: 6.6323,
        };
        let (tx, ty) = point_to_tile(pt.lon, pt.lat, 12);
        let tile_bytes = encode_synthetic_tile(8, 8, ImageFormat::Png, |_, _| 850.25);

        let store = DemTileStore::open(&region_dir.join("dem.sqlite")).unwrap();
        store
            .put_tile(
                12,
                tx,
                ty,
                &tile_bytes,
                Some("\"etag-1\""),
                Some("Mon, 01 Jan 2026 00:00:00 GMT"),
                "2026-01-01T00:00:00Z",
            )
            .unwrap();
        assert_eq!(store.tile_count().unwrap(), 1);
        assert!(store.integrity_check().unwrap());
        assert_eq!(
            store.get_tile_validators(12, tx, ty).unwrap(),
            Some((
                Some("\"etag-1\"".to_owned()),
                Some("Mon, 01 Jan 2026 00:00:00 GMT".to_owned())
            ))
        );
        drop(store);

        // Offline provider reads local region
        let provider = DualModeDemProvider::new(&cfg, DataMode::Offline, None).unwrap();
        let ele = provider.elevation(pt.lat, pt.lon).unwrap();
        assert!((ele - 850.25).abs() < 0.05);

        // Batch elevations
        let batch = provider.elevations(&[pt, pt]).unwrap();
        assert_eq!(batch.len(), 2);
        assert!((batch[0] - 850.25).abs() < 0.05);

        // Point outside region fails cleanly in Offline mode with OfflineDataMissing
        let err = provider.elevation(48.8566, 2.3522).unwrap_err();
        assert_eq!(
            err.exit_code(),
            crate::types::exit_code::OFFLINE_DATA_MISSING
        );
    }

    #[test]
    fn test_strict_no_disk_writes_on_online_or_miss() {
        let dir = tempfile::tempdir().unwrap();
        let cfg = Config {
            data_dir: dir.path().to_path_buf(),
            dem_url: "http://127.0.0.1:1/tiles/{z}/{x}/{y}.png".to_owned(),
            http_timeout_secs: 1,
            ..Default::default()
        };

        // Offline miss creates zero files
        let offline = DualModeDemProvider::new(&cfg, DataMode::Offline, None).unwrap();
        assert!(offline.elevation(46.5, 6.6).is_err());
        assert_eq!(std::fs::read_dir(dir.path()).unwrap().count(), 0);

        // Online fetch attempt (fails on unreachable localhost port) creates zero files/dirs
        let online = DualModeDemProvider::new(&cfg, DataMode::Online, None).unwrap();
        let err = online.elevation(46.5, 6.6).unwrap_err();
        assert_eq!(err.exit_code(), crate::types::exit_code::NETWORK);
        assert_eq!(std::fs::read_dir(dir.path()).unwrap().count(), 0);
        assert!(!cfg.data_dir.join("dem-cache").exists());
        assert!(!cfg.regions_dir().exists());
    }

    #[test]
    fn test_online_http_fetch_in_memory_cache_and_zero_disk_writes() {
        use std::io::{Read, Write};
        use std::net::TcpListener;
        use std::sync::atomic::{AtomicUsize, Ordering};
        use std::thread;

        let tile_bytes = encode_synthetic_tile(8, 8, ImageFormat::Png, |_, _| 1500.5);
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let hits = Arc::new(AtomicUsize::new(0));
        let hits_bg = Arc::clone(&hits);
        let body_bg = tile_bytes.clone();

        let handle = thread::spawn(move || {
            // Serve up to 1 request (second lookup must hit in-memory cache).
            if let Ok((mut stream, _)) = listener.accept() {
                let mut buf = [0u8; 1024];
                let _ = stream.read(&mut buf);
                hits_bg.fetch_add(1, Ordering::SeqCst);
                let header = format!(
                    "HTTP/1.1 200 OK\r\nContent-Type: image/png\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
                    body_bg.len()
                );
                let _ = stream.write_all(header.as_bytes());
                let _ = stream.write_all(&body_bg);
            }
        });

        let dir = tempfile::tempdir().unwrap();
        let cfg = Config {
            data_dir: dir.path().to_path_buf(),
            dem_url: format!("http://{addr}/tiles/{{z}}/{{x}}/{{y}}.png"),
            dem_zoom: 12,
            ..Default::default()
        };

        let provider = DualModeDemProvider::new(&cfg, DataMode::Online, None).unwrap();
        let pt1 = LatLon {
            lat: 46.5197,
            lon: 6.6323,
        };
        let pt2 = LatLon {
            lat: 46.5198,
            lon: 6.6324,
        };
        let eles = provider.elevations(&[pt1, pt2]).unwrap();
        assert_eq!(eles.len(), 2);
        assert!((eles[0] - 1500.5).abs() < 0.05);
        assert!((eles[1] - 1500.5).abs() < 0.05);

        // Repeat lookup hits in-memory cache without another HTTP call.
        let ele_again = provider.elevation(pt1.lat, pt1.lon).unwrap();
        assert!((ele_again - 1500.5).abs() < 0.05);

        handle.join().unwrap();
        assert_eq!(hits.load(Ordering::SeqCst), 1);

        // Strict separation: ZERO files or directories created on disk.
        assert_eq!(std::fs::read_dir(dir.path()).unwrap().count(), 0);
    }

    #[test]
    fn test_preferred_region_priority() {
        let dir = tempfile::tempdir().unwrap();
        let cfg = Config {
            data_dir: dir.path().to_path_buf(),
            dem_zoom: 12,
            ..Default::default()
        };

        let pt = LatLon {
            lat: 46.5197,
            lon: 6.6323,
        };
        let (tx, ty) = point_to_tile(pt.lon, pt.lat, 12);
        let bbox = BBox::new(6.50, 46.45, 6.75, 46.60).unwrap();

        for (name, ele) in [("alpha", 500.0), ("zeta", 900.0)] {
            let rdir = cfg.regions_dir().join(name);
            std::fs::create_dir_all(&rdir).unwrap();
            let manifest = RegionManifest {
                name: name.to_owned(),
                bbox,
                has_dem: true,
                has_graph: false,
                dem_zoom: Some(12),
                created_at: "2026-01-01T00:00:00Z".to_owned(),
                ..Default::default()
            };
            std::fs::write(
                rdir.join("manifest.json"),
                serde_json::to_string_pretty(&manifest).unwrap(),
            )
            .unwrap();
            let store = DemTileStore::open(&rdir.join("dem.sqlite")).unwrap();
            let bytes = encode_synthetic_tile(4, 4, ImageFormat::Png, |_, _| ele);
            store
                .put_tile(12, tx, ty, &bytes, None, None, "2026-01-01T00:00:00Z")
                .unwrap();
        }

        let provider =
            DualModeDemProvider::new(&cfg, DataMode::Offline, Some("zeta".to_owned())).unwrap();
        let ele = provider.elevation(pt.lat, pt.lon).unwrap();
        assert!((ele - 900.0).abs() < 0.05);
    }
}
