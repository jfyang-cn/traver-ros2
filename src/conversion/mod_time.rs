use common::Timestamp;
use crate::msg::builtin_interfaces::Time;

/// ROS 2 Time -> common::Timestamp
pub fn ros_time_to_core(t: &Time) -> Timestamp {
    Timestamp {
        sec: t.sec as i64,
        nanosec: t.nanosec,
    }
}
