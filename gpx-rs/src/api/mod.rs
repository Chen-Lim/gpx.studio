//! The interface to the engine used by workspace hosts such as `gpx-cli`. Callers convert only
//! what crosses this boundary to their own way of passing data.
//!
//! - `commands`: the functions that edit the files or change the selection. Each returns an
//!   `Outcome`: whether anything changed, what changed (to update what the caller keeps), and why
//!   nothing was done when that is so (the command had nothing to do, the data is invalid, an
//!   argument is wrong).
//! - `queries`: the functions that read the state of the engine.
//! - `dto`: the data that crosses, as serde types.
//!
//! Ids are `Uuid`s: how a caller sends them (strings, bytes) is for that caller to parse.
//! Coordinates and statistics are slices of numbers, which the caller copies as needed.

pub mod commands;
pub mod dto;
pub mod queries;

pub use commands::*;
pub use dto::*;
pub use queries::*;
