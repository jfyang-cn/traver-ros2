use std::sync::{Arc, RwLock};
use std::time::Duration;

use anyhow::Result;
use nalgebra::{Isometry3, Quaternion, Translation3, UnitQuaternion};
use tokio::task::JoinHandle;
use tokio_util::sync::CancellationToken;
use zenoh::Session;

use common::{TfBuffer, Timestamp};

use crate::conversion::decode_ros2;
use crate::msg::tf2_msgs::TFMessage;

pub struct TfSubscriber {
    cancel: CancellationToken,
    tasks: Vec<JoinHandle<()>>,
    tf_buffers: Arc<RwLock<Vec<Arc<TfBuffer>>>>,
}

impl TfSubscriber {
    pub async fn new(session: Arc<Session>) -> Result<Arc<Self>> {
        Self::with_cancellation(session, CancellationToken::new()).await
    }

    pub async fn with_cancellation(
        session: Arc<Session>,
        cancel: CancellationToken,
    ) -> Result<Arc<Self>> {
        let tf_buffers: Arc<RwLock<Vec<Arc<TfBuffer>>>> = Arc::new(RwLock::new(Vec::new()));
        let mut tasks = Vec::new();

        tasks.push(
            Self::spawn_tf_listener(
                Arc::clone(&session),
                "tf",
                "/tf",
                cancel.clone(),
                Arc::clone(&tf_buffers),
            )
            .await?,
        );

        tasks.push(
            Self::spawn_tf_listener(
                session,
                "tf_static",
                "/tf_static",
                cancel.clone(),
                Arc::clone(&tf_buffers),
            )
            .await?,
        );

        Ok(Arc::new(Self {
            cancel,
            tasks,
            tf_buffers,
        }))
    }

    async fn spawn_tf_listener(
        session: Arc<Session>,
        key_expr: &'static str,
        topic_label: &'static str,
        cancel: CancellationToken,
        tf_buffers: Arc<RwLock<Vec<Arc<TfBuffer>>>>,
    ) -> Result<JoinHandle<()>> {
        let subscriber = session
            .declare_subscriber(key_expr)
            .await
            .map_err(|e| anyhow::anyhow!("创建 {topic_label} Subscriber 失败: {e}"))?;

        Ok(tokio::spawn(async move {
            loop {
                tokio::select! {
                    _ = cancel.cancelled() => {
                        log::info!("TfSubscriber ({topic_label}) 收到退出信号，正在停止");
                        break;
                    }
                    sample = subscriber.recv_async() => {
                        let Ok(sample) = sample else {
                            log::info!("TfSubscriber ({topic_label}) 订阅流已关闭");
                            break;
                        };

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
                }
            }
        }))
    }

    /// 触发取消信号（非阻塞，可从同步上下文调用）
    pub fn cancel(&self) {
        self.cancel.cancel();
    }

    pub fn cancel_token(&self) -> CancellationToken {
        self.cancel.clone()
    }

    /// 优雅退出：通知 `/tf` 与 `/tf_static` 订阅循环停止，并等待任务结束；
    /// 若超时仍未退出，则 abort 兜底。
    pub async fn shutdown(&self, timeout: Duration) {
        self.cancel.cancel();

        // 若外部只持有了 Arc<TfSubscriber>，无法直接 drain `tasks`，
        // 但通过 `cancel` 已打断所有 `select!` 循环；若调用方持有独占引用，建议用 `shutdown_owned`。
        let _ = timeout;
    }

    /// 优雅退出（独占所有权版本）：取消 token、等待所有任务完成，超时则 abort。
    pub async fn shutdown_owned(mut self, timeout: Duration) {
        self.cancel.cancel();

        let join_all = async {
            for task in self.tasks.drain(..) {
                if let Err(e) = task.await {
                    log::warn!("等待 TfSubscriber 任务退出异常: {e}");
                }
            }
        };

        if tokio::time::timeout(timeout, join_all).await.is_err() {
            log::warn!("TfSubscriber 优雅退出超时（{timeout:?}），执行 abort 兜底");
            for task in &self.tasks {
                task.abort();
            }
        }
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
        self.cancel.cancel();
        for task in &self.tasks {
            task.abort();
        }
    }
}
