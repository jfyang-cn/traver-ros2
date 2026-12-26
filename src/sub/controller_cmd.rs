use std::sync::Arc;
use std::time::Duration;

use anyhow::Result;
use patrol_proto::commands::ModeKind;
use patrol_proto::ports::ControllerCommandHandler;
use tokio::task::JoinHandle;
use tokio_util::sync::CancellationToken;
use zenoh::Session;

use crate::conversion::{decode_ros2, ros2_path_to_core, ros2_pose_stamped_to_core};
use crate::msg::actionlib_msgs::GoalID;
use crate::msg::geometry_msgs::PoseStamped;
use crate::msg::nav_msgs::Path as Ros2Path;
use crate::msg::std_msgs::String as RosString;

#[derive(Debug, Clone)]
pub struct ControllerCommandTopics {
    pub path: String,
    pub goal: String,
    pub mode: String,
    pub tick: String,
    pub cancel: String,
}

impl ControllerCommandTopics {
    fn normalize(topic: &str) -> String {
        topic.trim_start_matches('/').to_string()
    }
}

pub struct ControllerCommandSubscriber {
    cancel: CancellationToken,
    tasks: Vec<JoinHandle<()>>,
}

impl ControllerCommandSubscriber {
    pub async fn new(
        session: Arc<Session>,
        topics: ControllerCommandTopics,
        handler: Arc<dyn ControllerCommandHandler>,
    ) -> Result<Self> {
        Self::with_cancellation(session, topics, handler, CancellationToken::new()).await
    }

    pub async fn with_cancellation(
        session: Arc<Session>,
        topics: ControllerCommandTopics,
        handler: Arc<dyn ControllerCommandHandler>,
        cancel: CancellationToken,
    ) -> Result<Self> {
        let mut tasks = Vec::new();

        // 1. path (CDR nav_msgs/Path)
        {
            let key = ControllerCommandTopics::normalize(&topics.path);
            let sub = session
                .declare_subscriber(key.clone())
                .await
                .map_err(|e| anyhow::anyhow!("创建 path Subscriber ({key}) 失败: {e}"))?;
            let h = Arc::clone(&handler);
            let c = cancel.clone();
            tasks.push(tokio::spawn(async move {
                loop {
                    tokio::select! {
                        _ = c.cancelled() => {
                            log::info!("path subscriber ({key}) 收到退出信号");
                            break;
                        }
                        sample = sub.recv_async() => {
                            let Ok(sample) = sample else { break; };
                            let bytes = sample.payload().to_bytes();
                            match decode_ros2::<Ros2Path>(bytes.as_ref(), "path") {
                                Ok(msg) => {
                                    let core_path = ros2_path_to_core(&msg);
                                    h.on_path(core_path);
                                }
                                Err(e) => log::error!("解析 path ({key}) 失败: {e:#}"),
                            }
                        }
                    }
                }
            }));
        }

        // 2. goal (CDR geometry_msgs/PoseStamped)
        {
            let key = ControllerCommandTopics::normalize(&topics.goal);
            let sub = session
                .declare_subscriber(key.clone())
                .await
                .map_err(|e| anyhow::anyhow!("创建 goal Subscriber ({key}) 失败: {e}"))?;
            let h = Arc::clone(&handler);
            let c = cancel.clone();
            tasks.push(tokio::spawn(async move {
                loop {
                    tokio::select! {
                        _ = c.cancelled() => {
                            log::info!("goal subscriber ({key}) 收到退出信号");
                            break;
                        }
                        sample = sub.recv_async() => {
                            let Ok(sample) = sample else { break; };
                            let bytes = sample.payload().to_bytes();
                            match decode_ros2::<PoseStamped>(bytes.as_ref(), "goal") {
                                Ok(msg) => {
                                    let pose = ros2_pose_stamped_to_core(&msg, 0);
                                    h.on_goal(pose);
                                }
                                Err(e) => log::error!("解析 goal ({key}) 失败: {e:#}"),
                            }
                        }
                    }
                }
            }));
        }

        // 3. mode (CDR std_msgs/String 或 JSON {"goal"/"goal_id": "...", "mode": ...})
        {
            let key = ControllerCommandTopics::normalize(&topics.mode);
            let sub = session
                .declare_subscriber(key.clone())
                .await
                .map_err(|e| anyhow::anyhow!("创建 mode Subscriber ({key}) 失败: {e}"))?;
            let h = Arc::clone(&handler);
            let c = cancel.clone();
            tasks.push(tokio::spawn(async move {
                #[derive(serde::Deserialize)]
                struct ModeCmd {
                    #[serde(default, alias = "goal_id")]
                    goal: String,
                    mode: ModeKind,
                }
                loop {
                    tokio::select! {
                        _ = c.cancelled() => {
                            log::info!("mode subscriber ({key}) 收到退出信号");
                            break;
                        }
                        sample = sub.recv_async() => {
                            let Ok(sample) = sample else { break; };
                            let bytes = sample.payload().to_bytes();
                            match decode_ros2::<RosString>(bytes.as_ref(), "mode") {
                                Ok(msg) => match msg.data.parse::<ModeKind>() {
                                    Ok(mode) => h.on_mode(String::new(), mode),
                                    Err(e) => log::error!("解析 mode 字符串 ({key}) 失败: {e}"),
                                },
                                Err(cdr_err) => {
                                    if let Ok(cmd) = serde_json::from_slice::<ModeCmd>(bytes.as_ref()) {
                                        h.on_mode(cmd.goal, cmd.mode);
                                    } else if let Ok(text) = std::str::from_utf8(bytes.as_ref()) {
                                        match text.parse::<ModeKind>() {
                                            Ok(mode) => h.on_mode(String::new(), mode),
                                            Err(_) => log::error!(
                                                "解析 mode ({key}) 失败: {cdr_err:#}"
                                            ),
                                        }
                                    } else {
                                        log::error!("解析 mode ({key}) 失败: {cdr_err:#}");
                                    }
                                }
                            }
                        }
                    }
                }
            }));
        }

        // 4. tick (空载荷或 CDR std_msgs/String 心跳)
        {
            let key = ControllerCommandTopics::normalize(&topics.tick);
            let sub = session
                .declare_subscriber(key.clone())
                .await
                .map_err(|e| anyhow::anyhow!("创建 tick Subscriber ({key}) 失败: {e}"))?;
            let h = Arc::clone(&handler);
            let c = cancel.clone();
            tasks.push(tokio::spawn(async move {
                loop {
                    tokio::select! {
                        _ = c.cancelled() => {
                            log::info!("tick subscriber ({key}) 收到退出信号");
                            break;
                        }
                        sample = sub.recv_async() => {
                            let Ok(_sample) = sample else { break; };
                            h.on_tick();
                        }
                    }
                }
            }));
        }

        // 5. cancel (CDR actionlib_msgs/GoalID)
        {
            let key = ControllerCommandTopics::normalize(&topics.cancel);
            let sub = session
                .declare_subscriber(key.clone())
                .await
                .map_err(|e| anyhow::anyhow!("创建 cancel Subscriber ({key}) 失败: {e}"))?;
            let h = handler;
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
                            match decode_ros2::<GoalID>(bytes.as_ref(), "cancel") {
                                Ok(msg) => {
                                    let goal_id = msg.id.data.trim().to_string();
                                    if !goal_id.is_empty() {
                                        h.on_cancel(goal_id);
                                    }
                                }
                                Err(e) => log::error!("解析 cancel ({key}) 失败: {e:#}"),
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
                    log::warn!("等待 ControllerCommandSubscriber 任务退出异常: {e}");
                }
            }
        };

        if tokio::time::timeout(timeout, join_all).await.is_err() {
            log::warn!(
                "ControllerCommandSubscriber 优雅退出超时（{timeout:?}），执行 abort 兜底"
            );
            for task in &self.tasks {
                task.abort();
            }
        }
    }
}

impl Drop for ControllerCommandSubscriber {
    fn drop(&mut self) {
        self.cancel.cancel();
        for task in &self.tasks {
            task.abort();
        }
    }
}
