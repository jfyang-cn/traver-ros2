use anyhow::Result;
use common::{Path as CorePath, Pose as CorePose};
use patrol_proto::messages::{GoalFeedback, GoalResult};

use crate::msg::builtin_interfaces::Time;
use crate::msg::geometry_msgs::{Point, Pose, PoseStamped, Quaternion};
use crate::msg::nav_msgs::Path as Ros2Path;
use crate::msg::std_msgs::{Header, String as RosString};

pub fn core_pose_to_ros2(pose: &CorePose) -> Pose {
    let q = pose.orientation.quaternion();
    Pose {
        position: Point {
            x: pose.position.x,
            y: pose.position.y,
            z: pose.position.z,
        },
        orientation: Quaternion {
            x: q.x,
            y: q.y,
            z: q.z,
            w: q.w,
        },
    }
}

pub fn core_path_to_ros2(path: &CorePath) -> Result<Ros2Path> {
    let stamp = Time {
        sec: path.timestamp.sec as i32,
        nanosec: path.timestamp.nanosec,
    };
    let header = Header {
        stamp,
        frame_id: RosString {
            data: path.frame_id.clone(),
        },
    };

    let poses = path
        .poses
        .iter()
        .map(|pose| PoseStamped {
            header: header.clone(),
            pose: core_pose_to_ros2(pose),
        })
        .collect();

    Ok(Ros2Path { header, poses })
}

pub fn encode_goal_feedback_json(feedback: &GoalFeedback) -> Result<String> {
    serde_json::to_string(feedback).map_err(Into::into)
}

pub fn encode_goal_result_json(result: &GoalResult) -> Result<String> {
    serde_json::to_string(result).map_err(Into::into)
}
