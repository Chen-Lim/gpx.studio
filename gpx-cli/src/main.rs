use std::path::PathBuf;
use std::process::ExitCode;

use clap::Parser;
use gpx_cli::commands::{Commands, dispatch};
use gpx_cli::config::Config;
use gpx_cli::output::{OutputMode, print_error};
use gpx_cli::types::exit_code;

#[derive(Debug, Parser)]
#[command(
    name = "gpx-cli",
    version,
    about = "Pure-Rust GIS CLI wrapping gpx-engine for AI Agents and humans"
)]
struct Cli {
    /// Path to TOML configuration file (overrides default XDG config path).
    #[arg(long, global = true, env = "GPX_CLI_CONFIG")]
    config: Option<PathBuf>,

    /// Data directory for offline regions and DEM tile cache.
    #[arg(long, global = true, env = "GPX_CLI_DATA_DIR")]
    data_dir: Option<PathBuf>,

    /// Output format: auto (JSON when piped, text on TTY), json, or text.
    #[arg(long, global = true, value_enum, default_value_t = OutputMode::Auto)]
    output: OutputMode,

    /// Shorthand for --output json.
    #[arg(long, global = true, conflicts_with = "output")]
    json: bool,

    #[command(subcommand)]
    command: Commands,
}

fn main() -> ExitCode {
    let cli = Cli::parse();
    let mode = if cli.json {
        OutputMode::Json
    } else {
        cli.output
    };

    let result = (|| {
        let cfg = Config::load(cli.config.as_deref(), cli.data_dir.as_deref())?;
        dispatch(cli.command, &cfg, mode)
    })();

    match result {
        Ok(()) => ExitCode::from(exit_code::OK as u8),
        Err(err) => {
            print_error(mode, &err);
            ExitCode::from(err.exit_code() as u8)
        }
    }
}
