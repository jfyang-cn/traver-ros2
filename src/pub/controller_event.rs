use std::sync::Arc;

use async_trait::async_trait;
use patrol_proto::messages::{GoalFeedback, GoalResult, PublishError};
use patrol_proto::ports::ControllerEventPublisher;
use serde::Serialize;
use zenoh::Session;
use zenoh::pubsub::Publisher;

use crate::conversion::{encode_goal_feedback_json, encode_goal_result_json};
use crate::msg::std_msgs::String as RosString;

#[derive(Debug, Clone)]
pub struct ControllerEventPubTopics {
    pub feedback: String,
    pub result: String,
}

impl ControllerEventPubTopics {
    fn normalize(topic: &str) -> String {
        topic.trim_start_matches('/').to_string()
    }
}

pub struct ZenohControllerEventPublisher<'a> {
    feedback_pub: Publisher<'a>,
    result_pub: Publisher<'a>,
    _session: Arc<Session>,
}

impl<'a> ZenohControllerEventPublisher<'a> {
    pub async fn new(
        session: Arc<Session>,
        topics: ControllerEventPubTopics,
    ) -> Result<Self, PublishError> {
        let feedback_key = ControllerEventPubTopics::normalize(&topics.feedback);
        let result_key = ControllerEventPubTopics::normalize(&topics.result);

        let feedback_pub = session
            .declare_publisher(feedback_key)
            .await
            .map_err(|e| PublishError::TransportUnavailable(e.to_string()))?;
        let result_pub = session
            .declare_publisher(result_key)
            .await
            .map_err(|e| PublishError::TransportUnavailable(e.to_string()))?;

        Ok(Self {
            feedback_pub,
            result_pub,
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
}

#[async_trait]
impl ControllerEventPublisher for ZenohControllerEventPublisher<'_> {
    async fn pub_feedback(&self, feedback: &GoalFeedback) -> Result<(), PublishError> {
        let payload = encode_goal_feedback_json(feedback)
            .map_err(|e| PublishError::Serialization(e.to_string()))?;

        let msg = RosString { data: payload };

        Self::publish_cdr(&self.feedback_pub, &msg).await
    }

    async fn pub_result(&self, result: &GoalResult) -> Result<(), PublishError> {
        let payload = encode_goal_result_json(result)
            .map_err(|e| PublishError::Serialization(e.to_string()))?;

        let msg = RosString { data: payload };

        Self::publish_cdr(&self.result_pub, &msg).await
    }
}
