use std::sync::{Arc, RwLock};

use anyhow::Result;
use nalgebra::{Isometry3, Quaternion, Translation3, UnitQuaternion};
use tokio::task::JoinHandle;
use zenoh::Session;

use common::{TfBuffer, Timestamp};

use crate::conversion::decode_ros2;
use crate::msg::tf2_msgs::TFMessage;

pub struct TfSubscriber {
    tasks: Vec<JoinHandle<()>>,
    tf_buffers: Arc<RwLock<Vec<Arc<TfBuffer>>>>,
}

impl TfSubscriber {
    pub async fn new(session: Arc<Session>) -> Result<Arc<Self>> {
        let tf_buffers: Arc<RwLock<Vec<Arc<TfBuffer>>>> = Arc::new(RwLock::new(Vec::new()));
        let mut tasks = Vec::new();

        tasks.push(Self::spawn_tf_listener(
            Arc::clone(&session),
            "tf",
            "/tf",
            Arc::clone(&tf_buffers),
        ).await?);

        tasks.push(Self::spawn_tf_listener(
            session,
            "tf_static",
            "/tf_static",
            Arc::clone(&tf_buffers),
        ).await?);

        Ok(Arc::new(Self { tasks, tf_buffers }))
    }

    async fn spawn_tf_listener(
        session: Arc<Session>,
        key_expr: &'static str,
        topic_label: &'static str,
        tf_buffers: Arc<RwLock<Vec<Arc<TfBuffer>>>>,
    ) -> Result<JoinHandle<()>> {
        let subscriber = session
            .declare_subscriber(key_expr)
            .await
            .map_err(|e| anyhow::anyhow!("创建 {topic_label} Subscriber 失败: {e}"))?;

        Ok(tokio::spawn(async move {
            while let Ok(sample) = subscriber.recv_async().await {
                let payload = sample.payload().to_bytes();

                match decode_ros2::<TFMessage>(payload.as_ref(), topic_label) {
                    Ok(message) => {
                        Self::handle_tf_message(&tf_buffers, &message);
                    }
                    Err(e) => {
                        log::warn!("解析 {topic_label} 失败: {e:#}");
                    }
                }
            }
        }))
    }

    /// 把一条 TFMessage 写入所有已注册的 TfBuffer
    fn handle_tf_message(
        tf_buffers: &Arc<RwLock<Vec<Arc<TfBuffer>>>>,
        msg: &TFMessage,
    ) {
        let guard = match tf_buffers.read() {
            Ok(g) => g,
            Err(poisoned) => {
                log::warn!("tf_buffers read lock poisoned, recovering");
                poisoned.into_inner()
            }
        };

        if guard.is_empty() {
            return;
        }

        for tf in &msg.transforms {
            let q = &tf.transform.rotation;
            let norm_sq = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
            if !norm_sq.is_finite() || norm_sq < 1e-12 {
                log::warn!(
                    "skip invalid quaternion for {} -> {}",
                    tf.header.frame_id.data,
                    tf.child_frame_id.data
                );
                continue;
            }

            let timestamp = Timestamp {
                sec: tf.header.stamp.sec as i64,
                nanosec: tf.header.stamp.nanosec,
            };
            let t = &tf.transform.translation;

            let pose = Isometry3::from_parts(
                Translation3::new(t.x, t.y, t.z),
                UnitQuaternion::from_quaternion(Quaternion::new(q.w, q.x, q.y, q.z)),
            );

            for buf in guard.iter() {
                buf.push_transform(
                    &tf.header.frame_id.data,
                    &tf.child_frame_id.data,
                    timestamp,
                    &pose,
                );
            }
        }
    }

    /// 注册一个新的 TfBuffer，供订阅回调写入数据
    pub fn register_buffer(&self, buffer: Arc<TfBuffer>) {
        let mut guard = match self.tf_buffers.write() {
            Ok(g) => g,
            Err(poisoned) => {
                log::warn!("tf_buffers write lock poisoned, recovering");
                poisoned.into_inner()
            }
        };

        if !guard.iter().any(|existing| Arc::ptr_eq(existing, &buffer)) {
            guard.push(buffer);
        }
    }

    /// 可选：模块卸载或不再需要时移除对应的 TfBuffer
    pub fn unregister_buffer(&self, buffer: &Arc<TfBuffer>) {
        let mut guard = match self.tf_buffers.write() {
            Ok(g) => g,
            Err(poisoned) => {
                log::warn!("tf_buffers write lock poisoned, recovering");
                poisoned.into_inner()
            }
        };

        guard.retain(|existing| !Arc::ptr_eq(existing, buffer));
    }
}

impl Drop for TfSubscriber {
    fn drop(&mut self) {
        for task in &self.tasks {
            task.abort();
        }
    }
}
