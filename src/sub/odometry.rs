use std::sync::Arc;
use std::time::Duration;

use anyhow::Result;
use tokio::task::JoinHandle;
use tokio_util::sync::CancellationToken;
use zenoh::Session;

use common::TfBuffer;

use crate::conversion::{decode_ros2, odometry_to_isometry3, ros_time_to_core};
use crate::msg::nav_msgs::Odometry;

pub struct OdometrySubscriber {
    cancel: CancellationToken,
    tasks: Vec<JoinHandle<()>>,
}

impl OdometrySubscriber {
    pub async fn new(
        session: Arc<Session>,
        topic: impl Into<String>,
        _queue_size: usize,
        odom_buf: Arc<TfBuffer>,
    ) -> Result<Self> {
        Self::with_cancellation(session, topic, _queue_size, odom_buf, CancellationToken::new()).await
    }

    pub async fn with_cancellation(
        session: Arc<Session>,
        topic: impl Into<String>,
        _queue_size: usize,
        odom_buf: Arc<TfBuffer>,
        cancel: CancellationToken,
    ) -> Result<Self> {
        let topic = topic.into();
        let key_expr = topic.trim_start_matches('/').to_string();
        let subscriber = session
            .declare_subscriber(key_expr)
            .await
            .map_err(|e| anyhow::anyhow!("创建 Odometry Subscriber ({topic}) 失败: {e}"))?;

        let task_cancel = cancel.clone();
        let task = tokio::spawn(async move {
            loop {
                tokio::select! {
                    _ = task_cancel.cancelled() => {
                        log::info!("OdometrySubscriber ({topic}) 收到退出信号，正在停止");
                        break;
                    }
                    sample = subscriber.recv_async() => {
                        let Ok(sample) = sample else {
                            log::info!("OdometrySubscriber ({topic}) 订阅流已关闭");
                            break;
                        };

                        let payload = sample.payload().to_bytes();
                        match decode_ros2::<Odometry>(payload.as_ref(), "Odometry") {
                            Ok(message) => {
                                let tf = odometry_to_isometry3(&message);
                                let ts = ros_time_to_core(&message.header.stamp);
                                odom_buf.push(ts, tf);
                            }
                            Err(e) => {
                                log::error!("解析 Odometry ({topic}) 失败: {e:#}");
                            }
                        }
                    }
                }
            }
        });

        Ok(Self {
            cancel,
            tasks: vec![task],
        })
    }

    pub fn cancel(&self) {
        self.cancel.cancel();
    }

    pub fn cancel_token(&self) -> CancellationToken {
        self.cancel.clone()
    }

    /// 优雅退出：取消 token、等待所有后台任务结束，超时则 abort 兜底。
    pub async fn shutdown(mut self, timeout: Duration) {
        self.cancel.cancel();

        let join_all = async {
            for task in self.tasks.drain(..) {
                if let Err(e) = task.await {
                    log::warn!("等待 OdometrySubscriber 任务退出异常: {e}");
                }
            }
        };

        if tokio::time::timeout(timeout, join_all).await.is_err() {
            log::warn!("OdometrySubscriber 优雅退出超时（{timeout:?}），执行 abort 兜底");
            for task in &self.tasks {
                task.abort();
            }
        }
    }
}

impl Drop for OdometrySubscriber {
    fn drop(&mut self) {
        self.cancel.cancel();
        for task in &self.tasks {
            task.abort();
        }
    }
}
