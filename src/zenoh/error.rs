use thiserror::Error;

#[derive(Debug, Error)]
pub enum ZenohError {
    #[error("Failed to open Zenoh session: {0}")]
    Open(String),
}