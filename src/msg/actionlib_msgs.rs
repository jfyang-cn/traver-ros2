use serde::{Deserialize, Serialize};

use super::builtin_interfaces::Time;
use super::std_msgs::String;

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct GoalID {
    pub stamp: Time,
    pub id: String,
}
