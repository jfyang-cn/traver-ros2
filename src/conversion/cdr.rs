use anyhow::{Context, Result};
use serde::de::DeserializeOwned;
use re_cdr::{from_bytes, LittleEndian};

/// 反序列化 ROS2 CDR 消息。
///
/// payload 包含完整的 4 字节 CDR encapsulation header。
pub fn decode_ros2<T: DeserializeOwned>(
    payload: &[u8],
    name: &str,
) -> Result<T> {
    anyhow::ensure!(
        payload.len() >= 4,
        "{name} CDR payload too short: {}",
        payload.len()
    );

    // 当前只支持 ROS2 常用的 CDR Little Endian。
    anyhow::ensure!(
        payload[..2] == [0x00, 0x01],
        "{name} has unsupported CDR encapsulation: {:02X?}",
        &payload[..4]
    );

    let (message, _) = from_bytes::<T, LittleEndian>(&payload[4..])
        .with_context(|| format!("decode {name} CDR"))?;

    Ok(message)
}