use serde::{Deserialize, Serialize};

use super::builtin_interfaces::Time;

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct String {
    pub data: ::std::string::String,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Header {
    pub stamp: Time,
    pub frame_id: String,
}
