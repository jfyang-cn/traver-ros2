use std::sync::Arc;

use common::Twist as CoreTwist;
use patrol_proto::messages::PublishError;
use patrol_proto::ports::CmdVelPublisher;
use zenoh::pubsub::Publisher;
use zenoh::{Session, Wait};

use crate::conversion::core_twist_to_ros2;

pub struct ZenohCmdVelPublisher<'a> {
    publisher: Publisher<'a>,
    _session: Arc<Session>,
}

impl<'a> ZenohCmdVelPublisher<'a> {
    pub async fn new(
        session: Arc<Session>,
        topic: impl Into<String>,
    ) -> Result<Self, PublishError> {
        let key = topic.into().trim_start_matches('/').to_string();

        let publisher = session
            .declare_publisher(key)
            .await
            .map_err(|e| PublishError::TransportUnavailable(e.to_string()))?;

        Ok(Self {
            publisher,
            _session: session,
        })
    }
}

impl CmdVelPublisher for ZenohCmdVelPublisher<'_> {
    fn pub_cmd_vel(&self, cmd: &CoreTwist) -> Result<(), PublishError> {
        if !cmd.is_finite() {
            return Err(PublishError::Rejected(
                "cmd_vel contains non-finite value".to_string(),
            ));
        }

        let msg = core_twist_to_ros2(cmd);
        let payload = cdr::serialize::<_, _, cdr::CdrLe>(&msg, cdr::Infinite)
            .map_err(|e| PublishError::Serialization(e.to_string()))?;

        self.publisher
            .put(payload)
            .wait()
            .map_err(|e| PublishError::TransportUnavailable(e.to_string()))?;

        Ok(())
    }
}
