//! CLI subcommand definitions and handlers.
//!
//! Stub module — full subcommands provided by Wave 2.

use clap::Subcommand;
use serde::Serialize;

use crate::config::Config;
use crate::output::{OutputMode, print_result};
use crate::types::CliResult;

#[derive(Debug, Subcommand)]
pub enum Commands {
    /// Print effective configuration as JSON or TOML.
    Config,
}

#[derive(Serialize)]
struct ConfigView<'a> {
    config: &'a Config,
}

pub fn dispatch(cmd: Commands, config: &Config, output: OutputMode) -> CliResult<()> {
    match cmd {
        Commands::Config => {
            let view = ConfigView { config };
            print_result(output, &view, || {
                toml::to_string_pretty(config).unwrap_or_default()
            })
        }
    }
}
