//! Configuration loading and XDG path resolution for `gpx-cli`.

use std::env;
use std::fs;
use std::path::{Path, PathBuf};

use directories::ProjectDirs;
use serde::{Deserialize, Serialize};

use crate::types::{CliError, CliResult};

pub const DEFAULT_DEM_URL: &str = "https://tiles.gpx.studio/mapterhorn/{z}/{x}/{y}.webp";
pub const DEFAULT_DEM_ZOOM: u8 = 12;
pub const DEFAULT_DEM_TILE_SIZE: u32 = 512;
pub const DEFAULT_GRAPHHOPPER_URL: &str = "https://graphhopper.gpx.studio/route";
pub const DEFAULT_BROUTER_URL: &str = "https://brouter.de/brouter";
pub const DEFAULT_OVERPASS_URL: &str = "https://overpass.gpx.studio/api/interpreter";
pub const DEFAULT_BAIDU_GEOCONV_URL: &str = "https://api.map.baidu.com/geoconv/v2/";
pub const DEFAULT_HTTP_TIMEOUT_SECS: u64 = 30;
pub const DEFAULT_USER_AGENT: &str = concat!("gpx-cli/", env!("CARGO_PKG_VERSION"));

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct Config {
    pub data_dir: PathBuf,
    pub dem_url: String,
    pub dem_zoom: u8,
    pub dem_tile_size: u32,
    pub graphhopper_url: String,
    pub brouter_url: String,
    pub overpass_url: String,
    pub remote_match_url: Option<String>,
    /// Baidu Maps AK for BD-09 geoconv. Also read from `GPX_CLI_BAIDU_AK`.
    pub baidu_ak: Option<String>,
    pub baidu_geoconv_url: String,
    pub http_timeout_secs: u64,
    pub user_agent: String,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            data_dir: Self::default_data_dir(),
            dem_url: DEFAULT_DEM_URL.to_owned(),
            dem_zoom: DEFAULT_DEM_ZOOM,
            dem_tile_size: DEFAULT_DEM_TILE_SIZE,
            graphhopper_url: DEFAULT_GRAPHHOPPER_URL.to_owned(),
            brouter_url: DEFAULT_BROUTER_URL.to_owned(),
            overpass_url: DEFAULT_OVERPASS_URL.to_owned(),
            remote_match_url: None,
            baidu_ak: None,
            baidu_geoconv_url: DEFAULT_BAIDU_GEOCONV_URL.to_owned(),
            http_timeout_secs: DEFAULT_HTTP_TIMEOUT_SECS,
            user_agent: DEFAULT_USER_AGENT.to_owned(),
        }
    }
}

impl Config {
    /// Default XDG config file path (`~/.config/gpx-cli/config.toml`).
    pub fn default_config_path() -> PathBuf {
        if let Some(dirs) = ProjectDirs::from("", "", "gpx-cli") {
            dirs.config_dir().join("config.toml")
        } else {
            let home = env::var_os("HOME")
                .map(PathBuf::from)
                .unwrap_or_else(|| PathBuf::from("."));
            home.join(".config").join("gpx-cli").join("config.toml")
        }
    }

    /// Default XDG data directory (`~/.local/share/gpx-cli`).
    pub fn default_data_dir() -> PathBuf {
        if let Some(dirs) = ProjectDirs::from("", "", "gpx-cli") {
            dirs.data_dir().to_path_buf()
        } else {
            let home = env::var_os("HOME")
                .map(PathBuf::from)
                .unwrap_or_else(|| PathBuf::from("."));
            home.join(".local").join("share").join("gpx-cli")
        }
    }

    /// Directory containing downloaded offline regions (`<data_dir>/regions`).
    pub fn regions_dir(&self) -> PathBuf {
        self.data_dir.join("regions")
    }

    /// Loads configuration from file (explicit `--config`, `GPX_CLI_CONFIG`, or default XDG path),
    /// then applies environment variable overrides and optional CLI `--data-dir` override.
    pub fn load(config_path: Option<&Path>, data_dir_override: Option<&Path>) -> CliResult<Self> {
        let env_config = env::var_os("GPX_CLI_CONFIG").map(PathBuf::from);
        let (path, explicit) = match config_path {
            Some(p) => (p.to_path_buf(), true),
            None => match env_config {
                Some(p) if !p.as_os_str().is_empty() => (p, true),
                _ => (Self::default_config_path(), false),
            },
        };

        let mut cfg = if path.exists() {
            let raw = fs::read_to_string(&path).map_err(|e| {
                CliError::FileError(format!("failed to read config '{}': {e}", path.display()))
            })?;
            toml::from_str::<Config>(&raw).map_err(|e| {
                CliError::InvalidInput(format!("invalid config TOML '{}': {e}", path.display()))
            })?
        } else if explicit {
            return Err(CliError::FileError(format!(
                "config file not found: '{}'",
                path.display()
            )));
        } else {
            Config::default()
        };

        cfg.apply_env_overrides();

        if let Some(dir) = data_dir_override {
            cfg.data_dir = dir.to_path_buf();
        }

        Ok(cfg)
    }

    fn apply_env_overrides(&mut self) {
        if let Ok(v) = env::var("GPX_CLI_DATA_DIR")
            && !v.is_empty()
        {
            self.data_dir = PathBuf::from(v);
        }
        if let Ok(v) = env::var("GPX_CLI_DEM_URL")
            && !v.is_empty()
        {
            self.dem_url = v;
        }
        if let Ok(v) = env::var("GPX_CLI_GRAPHHOPPER_URL")
            && !v.is_empty()
        {
            self.graphhopper_url = v;
        }
        if let Ok(v) = env::var("GPX_CLI_BROUTER_URL")
            && !v.is_empty()
        {
            self.brouter_url = v;
        }
        if let Ok(v) = env::var("GPX_CLI_OVERPASS_URL")
            && !v.is_empty()
        {
            self.overpass_url = v;
        }
        if let Ok(v) = env::var("GPX_CLI_REMOTE_MATCH_URL") {
            if v.is_empty() {
                self.remote_match_url = None;
            } else {
                self.remote_match_url = Some(v);
            }
        }
        if let Ok(v) = env::var("GPX_CLI_BAIDU_AK") {
            if v.is_empty() {
                self.baidu_ak = None;
            } else {
                self.baidu_ak = Some(v);
            }
        }
        if let Ok(v) = env::var("GPX_CLI_BAIDU_GEOCONV_URL")
            && !v.is_empty()
        {
            self.baidu_geoconv_url = v;
        }
    }

    /// Renders a commented default TOML configuration string.
    pub fn default_toml() -> String {
        let cfg = Config::default();
        toml::to_string_pretty(&cfg).unwrap_or_default()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_default_toml_roundtrip() {
        let rendered = Config::default_toml();
        let parsed: Config = toml::from_str(&rendered).unwrap();
        assert_eq!(parsed.dem_url, DEFAULT_DEM_URL);
        assert_eq!(parsed.dem_zoom, 12);
        assert_eq!(parsed.dem_tile_size, 512);
        assert_eq!(parsed.graphhopper_url, DEFAULT_GRAPHHOPPER_URL);
        assert_eq!(parsed.brouter_url, DEFAULT_BROUTER_URL);
        assert_eq!(parsed.overpass_url, DEFAULT_OVERPASS_URL);
        assert_eq!(parsed.remote_match_url, None);
        assert_eq!(parsed.baidu_ak, None);
        assert_eq!(parsed.baidu_geoconv_url, DEFAULT_BAIDU_GEOCONV_URL);
    }

    #[test]
    fn test_load_explicit_config_and_data_dir_override() {
        let dir = tempfile::tempdir().unwrap();
        let cfg_path = dir.path().join("config.toml");
        fs::write(
            &cfg_path,
            r#"
dem_zoom = 11
graphhopper_url = "https://example.test/route"
"#,
        )
        .unwrap();

        let override_dir = dir.path().join("custom-data");
        let cfg = Config::load(Some(&cfg_path), Some(&override_dir)).unwrap();
        assert_eq!(cfg.dem_zoom, 11);
        assert_eq!(cfg.graphhopper_url, "https://example.test/route");
        assert_eq!(cfg.data_dir, override_dir);
        assert_eq!(cfg.regions_dir(), override_dir.join("regions"));
    }

    #[test]
    fn test_missing_explicit_config_errors() {
        let dir = tempfile::tempdir().unwrap();
        let missing = dir.path().join("nonexistent.toml");
        let err = Config::load(Some(&missing), None).unwrap_err();
        assert_eq!(err.exit_code(), crate::types::exit_code::FILE_IO);
    }
}
