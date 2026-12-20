use std::sync::Arc;
use std::time::Duration;

use anyhow::Result;
use tokio::task::JoinHandle;
use tokio_util::sync::CancellationToken;
use zenoh::Session;

use common::CostMapStore;

use crate::conversion::{decode_ros2, occupancy_grid_to_core};
use crate::msg::nav_msgs::OccupancyGrid;

pub struct CostmapSubscriber {
    cancel: CancellationToken,
    tasks: Vec<JoinHandle<()>>,
}

impl CostmapSubscriber {
    pub async fn new(
        session: Arc<Session>,
        topic: impl Into<String>,
        _queue_size: usize,
        store: Arc<CostMapStore>,
    ) -> Result<Self> {
        Self::with_cancellation(session, topic, _queue_size, store, CancellationToken::new()).await
    }

    pub async fn with_cancellation(
        session: Arc<Session>,
        topic: impl Into<String>,
        _queue_size: usize,
        store: Arc<CostMapStore>,
        cancel: CancellationToken,
    ) -> Result<Self> {
        let topic = topic.into();
        let key_expr = topic.trim_start_matches('/').to_string();
        let subscriber = session
            .declare_subscriber(key_expr)
            .await
            .map_err(|e| anyhow::anyhow!("创建 {topic} Subscriber 失败: {e}"))?;

        let task_cancel = cancel.clone();
        let task = tokio::spawn(async move {
            loop {
                tokio::select! {
                    _ = task_cancel.cancelled() => {
                        log::info!("CostmapSubscriber ({topic}) 收到退出信号，正在停止");
                        break;
                    }
                    sample = subscriber.recv_async() => {
                        let Ok(sample) = sample else {
                            log::info!("CostmapSubscriber ({topic}) 订阅流已关闭");
                            break;
                        };

                        let payload = sample.payload().to_bytes();
                        match decode_ros2::<OccupancyGrid>(payload.as_ref(), &topic) {
                            Ok(message) => match occupancy_grid_to_core(&message) {
                                Ok(map) => {
                                    store.update(Arc::new(map));
                                }
                                Err(e) => {
                                    log::error!("Failed to build costmap ({topic}): {e}");
                                }
                            },
                            Err(e) => {
                                log::error!("解析 {topic} 失败: {e:#}");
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

    /// 优雅退出：取消 token、等待后台任务结束，超时则 abort 兜底。
    pub async fn shutdown(mut self, timeout: Duration) {
        self.cancel.cancel();

        let join_all = async {
            for task in self.tasks.drain(..) {
                if let Err(e) = task.await {
                    log::warn!("等待 CostmapSubscriber 任务退出异常: {e}");
                }
            }
        };

        if tokio::time::timeout(timeout, join_all).await.is_err() {
            log::warn!("CostmapSubscriber 优雅退出超时（{timeout:?}），执行 abort 兜底");
            for task in &self.tasks {
                task.abort();
            }
        }
    }
}

impl Drop for CostmapSubscriber {
    fn drop(&mut self) {
        self.cancel.cancel();
        for task in &self.tasks {
            task.abort();
        }
    }
}
