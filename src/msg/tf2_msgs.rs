use serde::{Deserialize, Serialize};

use super::geometry_msgs::Transform;
use super::std_msgs::{Header, String};

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct TransformStamped {
    pub header: Header,
    pub child_frame_id: String,
    pub transform: Transform,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct TFMessage {
    pub transforms: Vec<TransformStamped>,
}
