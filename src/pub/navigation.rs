use std::sync::Arc;

use async_trait::async_trait;
use common::{Path as CorePath, Pose as CorePose};
use patrol_proto::commands::ModeKind;
use patrol_proto::messages::{GoalFeedback, GoalResult, PublishError};
use patrol_proto::ports::{ControllerPublisher, GoalStatusReporter};
use serde::Serialize;
use zenoh::Session;
use zenoh::pubsub::Publisher;

use crate::conversion::{
    core_path_to_ros2, core_pose_to_stamped, encode_goal_feedback_json, encode_goal_result_json,
};
use crate::msg::{actionlib_msgs::GoalID, std_msgs::String as RosString};

#[derive(Debug, Clone)]
pub struct NavigationPubTopics {
    /// 下游控制器路径 topic（用于 `ControllerPublisher::pub_path`）。
    pub path: String,
    /// 下游控制器单点目标 topic（用于 `ControllerPublisher::pub_goal`）。
    pub goal: String,
    /// 上游回显前瞻路径 topic（用于 `GoalStatusReporter::pub_follow_path`）。
    pub follow_path: String,
    pub mode: String,
    pub cancel: String,
    pub feedback: String,
    pub result: String,
    pub tick: String,
}

impl NavigationPubTopics {
    fn normalize(topic: &str) -> String {
        topic.trim_start_matches('/').to_string()
    }
}

pub struct ZenohNavigationPublisher<'a> {
    path_pub: Publisher<'a>,
    goal_pub: Publisher<'a>,
    follow_path_pub: Publisher<'a>,
    mode_pub: Publisher<'a>,
    cancel_pub: Publisher<'a>,
    feedback_pub: Publisher<'a>,
    result_pub: Publisher<'a>,
    tick_pub: Publisher<'a>,
    _session: Arc<Session>,
}

impl<'a> ZenohNavigationPublisher<'a> {
    pub async fn new(
        session: Arc<Session>,
        topics: NavigationPubTopics,
    ) -> Result<Self, PublishError> {
        let path_key = NavigationPubTopics::normalize(&topics.path);
        let goal_key = NavigationPubTopics::normalize(&topics.goal);
        let follow_path_key = NavigationPubTopics::normalize(&topics.follow_path);
        let mode_key = NavigationPubTopics::normalize(&topics.mode);
        let cancel_key = NavigationPubTopics::normalize(&topics.cancel);
        let feedback_key = NavigationPubTopics::normalize(&topics.feedback);
        let result_key = NavigationPubTopics::normalize(&topics.result);
        let tick_key = NavigationPubTopics::normalize(&topics.tick);

        let path_pub = session
            .declare_publisher(path_key)
            .await
            .map_err(|e| PublishError::TransportUnavailable(e.to_string()))?;
        let goal_pub = session
            .declare_publisher(goal_key)
            .await
            .map_err(|e| PublishError::TransportUnavailable(e.to_string()))?;
        let follow_path_pub = session
            .declare_publisher(follow_path_key)
            .await
            .map_err(|e| PublishError::TransportUnavailable(e.to_string()))?;
        let mode_pub = session
            .declare_publisher(mode_key)
            .await
            .map_err(|e| PublishError::TransportUnavailable(e.to_string()))?;
        let cancel_pub = session
            .declare_publisher(cancel_key)
            .await
            .map_err(|e| PublishError::TransportUnavailable(e.to_string()))?;
        let feedback_pub = session
            .declare_publisher(feedback_key)
            .await
            .map_err(|e| PublishError::TransportUnavailable(e.to_string()))?;
        let result_pub = session
            .declare_publisher(result_key)
            .await
            .map_err(|e| PublishError::TransportUnavailable(e.to_string()))?;
        let tick_pub = session
            .declare_publisher(tick_key)
            .await
            .map_err(|e| PublishError::TransportUnavailable(e.to_string()))?;

        Ok(Self {
            path_pub,
            goal_pub,
            follow_path_pub,
            mode_pub,
            cancel_pub,
            feedback_pub,
            result_pub,
            tick_pub,
            _session: session,
        })
    }

    async fn publish_cdr<T: Serialize>(
        publisher: &Publisher<'_>,
        msg: &T,
    ) -> Result<(), PublishError> {
        let payload = cdr::serialize::<_, _, cdr::CdrLe>(msg, cdr::Infinite)
            .map_err(|e| PublishError::Serialization(e.to_string()))?;

        publisher
            .put(payload)
            .await
            .map_err(|e| PublishError::TransportUnavailable(e.to_string()))?;

        Ok(())
    }

    async fn publish_path(
        publisher: &Publisher<'_>,
        path: &CorePath,
    ) -> Result<(), PublishError> {
        let message =
            core_path_to_ros2(path).map_err(|e| PublishError::Serialization(e.to_string()))?;

        Self::publish_cdr(publisher, &message).await
    }
}

#[async_trait]
impl ControllerPublisher for ZenohNavigationPublisher<'_> {
    async fn pub_path(&self, path: &CorePath) -> Result<(), PublishError> {
        Self::publish_path(&self.path_pub, path).await
    }

    async fn pub_goal(&self, pose: &CorePose) -> Result<(), PublishError> {
        let message =
            core_pose_to_stamped(pose).map_err(|e| PublishError::Serialization(e.to_string()))?;

        Self::publish_cdr(&self.goal_pub, &message).await
    }

    async fn pub_mode(
        &self,
        goal: &str,
        mode: ModeKind,
        timestamp: &str,
    ) -> Result<(), PublishError> {
        let _ = (goal, timestamp);
        let msg = RosString {
            data: mode.as_str().to_string(),
        };

        Self::publish_cdr(&self.mode_pub, &msg).await
    }

    async fn pub_tick(&self) -> Result<(), PublishError> {
        let msg = RosString {
            data: String::new(),
        };

        Self::publish_cdr(&self.tick_pub, &msg).await
    }

    async fn pub_cancel(&self, goal: &str, timestamp: &str) -> Result<(), PublishError> {
        let _ = timestamp;
        let msg = GoalID {
            stamp: Default::default(),
            id: RosString {
                data: goal.to_string(),
            },
        };

        Self::publish_cdr(&self.cancel_pub, &msg).await
    }
}

#[async_trait]
impl GoalStatusReporter for ZenohNavigationPublisher<'_> {
    async fn pub_follow_path(&self, path: &CorePath) -> Result<(), PublishError> {
        Self::publish_path(&self.follow_path_pub, path).await
    }

    async fn pub_goal_feedback(&self, feedback: &GoalFeedback) -> Result<(), PublishError> {
        let payload = encode_goal_feedback_json(feedback)
            .map_err(|e| PublishError::Serialization(e.to_string()))?;

        let msg = RosString {
            data: payload,
        };

        Self::publish_cdr(&self.feedback_pub, &msg).await
    }

    async fn pub_goal_result(&self, result: &GoalResult) -> Result<(), PublishError> {
        let payload = encode_goal_result_json(result)
            .map_err(|e| PublishError::Serialization(e.to_string()))?;
        
        let msg = RosString {
            data: payload,
        };

        Self::publish_cdr(&self.result_pub, &msg).await
    }
}
