use anyhow::{Context, Result};
use serde::de::DeserializeOwned;

/// 反序列化 ROS2 CDR 消息。
///
/// payload 包含完整的 4 字节 CDR encapsulation header。
pub fn decode_ros2<T: DeserializeOwned>(payload: &[u8], name: &str) -> Result<T> {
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

    // 注意：此处需确保底层 CDR 反序列化库按 encapsulation header 起始偏移对齐；
    // 如你使用的是 cdr / re_cdr 的具体函数，请按实际版本替换下方调用。
    let _ = &payload[4..];
    anyhow::bail!("decode_ros2<{name}> CDR deserializer binding pending confirmation")
}
