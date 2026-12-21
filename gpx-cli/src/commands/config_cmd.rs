//! `gpx-cli config` subcommand (`show`, `init`, `path`).

use std::fs;
use std::path::PathBuf;

use clap::{Args, Subcommand};
use serde::Serialize;

use crate::config::Config;
use crate::output::{OutputMode, print_result};
use crate::types::{CliError, CliResult};

#[derive(Debug, Args)]
pub struct ConfigArgs {
    #[command(subcommand)]
    pub action: Option<ConfigAction>,
}

#[derive(Debug, Subcommand)]
pub enum ConfigAction {
    /// Print effective configuration (default when no subcommand is given).
    Show,
    /// Write a default `config.toml` file.
    Init {
        /// Destination path (defaults to XDG config path).
        #[arg(long)]
        path: Option<PathBuf>,
        /// Overwrite existing config file if present.
        #[arg(long)]
        force: bool,
    },
    /// Print resolved configuration and data directory paths.
    Path,
}

#[derive(Debug, Serialize)]
struct ConfigShowOutput<'a> {
    config: &'a Config,
}

#[derive(Debug, Serialize)]
pub struct ConfigInitOutput {
    pub path: PathBuf,
    pub overwritten: bool,
}

#[derive(Debug, Serialize)]
pub struct ConfigPathOutput {
    pub config_path: PathBuf,
    pub config_exists: bool,
    pub data_dir: PathBuf,
    pub regions_dir: PathBuf,
    pub dem_cache_dir: PathBuf,
}

pub fn run_config(args: ConfigArgs, config: &Config, output: OutputMode) -> CliResult<()> {
    match args.action.unwrap_or(ConfigAction::Show) {
        ConfigAction::Show => {
            let view = ConfigShowOutput { config };
            print_result(output, &view, || {
                toml::to_string_pretty(config).unwrap_or_default()
            })
        }
        ConfigAction::Init { path, force } => {
            let target = path.unwrap_or_else(Config::default_config_path);
            let res = init_config_at(&target, force)?;
            print_result(output, &res, || {
                format!("Wrote default config to {}", res.path.display())
            })
        }
        ConfigAction::Path => {
            let info = build_config_paths(config);
            print_result(output, &info, || {
                format!(
                    "config_path: {} ({})\ndata_dir: {}\nregions_dir: {}\ndem_cache_dir: {}",
                    info.config_path.display(),
                    if info.config_exists {
                        "exists"
                    } else {
                        "not found"
                    },
                    info.data_dir.display(),
                    info.regions_dir.display(),
                    info.dem_cache_dir.display()
                )
            })
        }
    }
}

pub fn init_config_at(target: &PathBuf, force: bool) -> CliResult<ConfigInitOutput> {
    let existed = target.exists();
    if existed && !force {
        return Err(CliError::FileError(format!(
            "config file '{}' already exists (pass --force to overwrite)",
            target.display()
        )));
    }
    if let Some(parent) = target.parent()
        && !parent.as_os_str().is_empty()
    {
        fs::create_dir_all(parent).map_err(|e| {
            CliError::FileError(format!(
                "failed to create directory '{}': {e}",
                parent.display()
            ))
        })?;
    }
    let body = Config::default_toml();
    fs::write(target, body).map_err(|e| {
        CliError::FileError(format!(
            "failed to write config '{}': {e}",
            target.display()
        ))
    })?;
    Ok(ConfigInitOutput {
        path: target.clone(),
        overwritten: existed,
    })
}

pub fn build_config_paths(config: &Config) -> ConfigPathOutput {
    let config_path = Config::default_config_path();
    ConfigPathOutput {
        config_exists: config_path.exists(),
        config_path,
        data_dir: config.data_dir.clone(),
        regions_dir: config.regions_dir(),
        dem_cache_dir: config.dem_cache_dir(),
    }
}
