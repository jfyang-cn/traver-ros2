use std::sync::Arc;
use std::time::Duration;

use anyhow::Result;
use patrol_proto::commands::ModeKind;
use patrol_proto::ports::NavigationHandler;
use tokio::task::JoinHandle;
use tokio_util::sync::CancellationToken;
use zenoh::Session;

use crate::conversion::{decode_ros2, ros2_path_to_core, ros2_pose_stamped_to_core};
use crate::msg::actionlib_msgs::GoalID;
use crate::msg::geometry_msgs::PoseStamped;
use crate::msg::nav_msgs::Path as Ros2Path;

#[derive(Debug, Clone)]
pub struct NavigationCmdTopics {
    pub set_plan: String,
    pub set_goal: String,
    pub cancel: String,
    pub set_mode: String,
}

impl NavigationCmdTopics {
    fn normalize(topic: &str) -> String {
        topic.trim_start_matches('/').to_string()
    }
}

pub struct NavigationCommandSubscriber {
    cancel: CancellationToken,
    tasks: Vec<JoinHandle<()>>,
}

impl NavigationCommandSubscriber {
    pub async fn new(
        session: Arc<Session>,
        topics: NavigationCmdTopics,
        handler: Arc<dyn NavigationHandler>,
    ) -> Result<Self> {
        Self::with_cancellation(session, topics, handler, CancellationToken::new()).await
    }

    pub async fn with_cancellation(
        session: Arc<Session>,
        topics: NavigationCmdTopics,
        handler: Arc<dyn NavigationHandler>,
        cancel: CancellationToken,
    ) -> Result<Self> {
        let mut tasks = Vec::new();

        // 1. set_plan (CDR nav_msgs/Path)
        {
            let key = NavigationCmdTopics::normalize(&topics.set_plan);
            let sub = session
                .declare_subscriber(key.clone())
                .await
                .map_err(|e| anyhow::anyhow!("创建 set_plan Subscriber ({key}) 失败: {e}"))?;
            let h = Arc::clone(&handler);
            let c = cancel.clone();
            tasks.push(tokio::spawn(async move {
                loop {
                    tokio::select! {
                        _ = c.cancelled() => {
                            log::info!("set_plan subscriber ({key}) 收到退出信号");
                            break;
                        }
                        sample = sub.recv_async() => {
                            let Ok(sample) = sample else { break; };
                            let bytes = sample.payload().to_bytes();
                            match decode_ros2::<Ros2Path>(bytes.as_ref(), "set_plan") {
                                Ok(msg) => {
                                    let core_path = ros2_path_to_core(&msg);
                                    h.set_plan(core_path);
                                }
                                Err(e) => log::error!("解析 set_plan ({key}) 失败: {e:#}"),
                            }
                        }
                    }
                }
            }));
        }

        // 2. set_goal (CDR geometry_msgs/PoseStamped -> CorePose)
        {
            let key = NavigationCmdTopics::normalize(&topics.set_goal);
            let sub = session
                .declare_subscriber(key.clone())
                .await
                .map_err(|e| anyhow::anyhow!("创建 set_goal Subscriber ({key}) 失败: {e}"))?;
            let h = Arc::clone(&handler);
            let c = cancel.clone();
            tasks.push(tokio::spawn(async move {
                loop {
                    tokio::select! {
                        _ = c.cancelled() => {
                            log::info!("set_goal subscriber ({key}) 收到退出信号");
                            break;
                        }
                        sample = sub.recv_async() => {
                            let Ok(sample) = sample else { break; };
                            let bytes = sample.payload().to_bytes();
                            match decode_ros2::<PoseStamped>(bytes.as_ref(), "set_goal") {
                                Ok(msg) => {
                                    let pose = ros2_pose_stamped_to_core(&msg, 0);
                                    h.set_goal(pose);
                                }
                                Err(e) => log::error!("解析 set_goal ({key}) 失败: {e:#}"),
                            }
                        }
                    }
                }
            }));
        }

        // 3. cancel (CDR actionlib_msgs/GoalID)
        {
            let key = NavigationCmdTopics::normalize(&topics.cancel);
            let sub = session
                .declare_subscriber(key.clone())
                .await
                .map_err(|e| anyhow::anyhow!("创建 cancel Subscriber ({key}) 失败: {e}"))?;
            let h = Arc::clone(&handler);
            let c = cancel.clone();
            tasks.push(tokio::spawn(async move {
                loop {
                    tokio::select! {
                        _ = c.cancelled() => {
                            log::info!("cancel subscriber ({key}) 收到退出信号");
                            break;
                        }
                        sample = sub.recv_async() => {
                            let Ok(sample) = sample else { break; };
                            let bytes = sample.payload().to_bytes();
                            let goal_id = if bytes.is_empty() {
                                log::warn!("收到空 cancel payload ({key})，使用空 goal_id 触发 cancel");
                                String::new()
                            } else {
                                match decode_ros2::<GoalID>(bytes.as_ref(), "cancel") {
                                    Ok(msg) => {
                                        let id = msg.id.data.trim().to_string();
                                        if id.is_empty() {
                                            log::warn!("收到空 goal_id 的 cancel 消息 ({key})，触发 cancel");
                                        }
                                        id
                                    }
                                    Err(e) => {
                                        log::warn!("解析 cancel ({key}) 失败: {e:#}，使用空 goal_id 触发 cancel");
                                        String::new()
                                    }
                                }
                            };
                            h.cancel(goal_id);
                        }
                    }
                }
            }));
        }

        // 4. set_mode (JSON {"goal_id": "...", "mode": ...})
        {
            let key = NavigationCmdTopics::normalize(&topics.set_mode);
            let sub = session
                .declare_subscriber(key.clone())
                .await
                .map_err(|e| anyhow::anyhow!("创建 set_mode Subscriber ({key}) 失败: {e}"))?;
            let h = handler;
            let c = cancel.clone();
            tasks.push(tokio::spawn(async move {
                #[derive(serde::Deserialize)]
                struct ModeCmd {
                    goal_id: String,
                    mode: ModeKind,
                }
                loop {
                    tokio::select! {
                        _ = c.cancelled() => {
                            log::info!("set_mode subscriber ({key}) 收到退出信号");
                            break;
                        }
                        sample = sub.recv_async() => {
                            let Ok(sample) = sample else { break; };
                            let bytes = sample.payload().to_bytes();
                            match serde_json::from_slice::<ModeCmd>(bytes.as_ref()) {
                                Ok(cmd) => h.set_mode(cmd.goal_id, cmd.mode),
                                Err(e) => log::error!("解析 set_mode ({key}) 失败: {e:#}"),
                            }
                        }
                    }
                }
            }));
        }

        Ok(Self { cancel, tasks })
    }

    pub fn cancel(&self) {
        self.cancel.cancel();
    }

    pub fn cancel_token(&self) -> CancellationToken {
        self.cancel.clone()
    }

    pub async fn shutdown(mut self, timeout: Duration) {
        self.cancel.cancel();

        let join_all = async {
            for task in self.tasks.drain(..) {
                if let Err(e) = task.await {
                    log::warn!("等待 NavigationCommandSubscriber 任务退出异常: {e}");
                }
            }
        };

        if tokio::time::timeout(timeout, join_all).await.is_err() {
            log::warn!("NavigationCommandSubscriber 优雅退出超时（{timeout:?}），执行 abort 兜底");
            for task in &self.tasks {
                task.abort();
            }
        }
    }
}

impl Drop for NavigationCommandSubscriber {
    fn drop(&mut self) {
        self.cancel.cancel();
        for task in &self.tasks {
            task.abort();
        }
    }
}
