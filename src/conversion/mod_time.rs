use anyhow::{Context, Result};
use common::Timestamp;

use crate::msg::builtin_interfaces::Time;

/// ROS 2 Time -> common::Timestamp
pub fn ros_time_to_core(t: &Time) -> Timestamp {
    Timestamp {
        sec: t.sec as i64,
        nanosec: t.nanosec,
    }
}

/// ROS time
pub fn time_from_seconds(seconds: f64) -> Result<Time> {
    if !seconds.is_finite() || seconds < 0.0 {
        anyhow::bail!("ROS 时间戳必须是有限的非负秒数: {seconds}");
    }

    let whole = seconds.floor();

    if whole > i32::MAX as f64 {
        anyhow::bail!("ROS 时间戳超出 builtin_interfaces/Time 范围");
    }

    let mut sec = whole as i32;
    let mut nanosec = ((seconds - whole) * 1e9).round() as u32;

    if nanosec >= 1_000_000_000 {
        sec = sec.checked_add(1).context("ROS 时间戳秒数溢出")?;
        nanosec -= 1_000_000_000;
    }

    Ok(Time { sec, nanosec })
}

/// ROS 2 Time -> seconds (f64)
pub fn time_to_seconds(t: &Time) -> f64 {
    t.sec as f64 + t.nanosec as f64 * 1e-9
}
