use anyhow::Result;
use common::{Path as CorePath, Pose as CorePose};
use nalgebra::{Isometry3, Quaternion as NalgebraQuaternion, Translation3, UnitQuaternion};
use patrol_proto::messages::{GoalFeedback, GoalResult};

use crate::conversion::mod_time::{time_from_seconds, time_to_seconds};
use crate::msg::geometry_msgs::{Point, Pose, PoseStamped, Quaternion};
use crate::msg::nav_msgs::Path;
use crate::msg::std_msgs::{Header, String as RosString};

/// common::Pose -> geometry_msgs/Pose
pub fn core_pose_to_ros2(pose: &CorePose) -> Pose {
    let t = &pose.pose.translation;
    let q = pose.pose.rotation.quaternion();
    Pose {
        position: Point {
            x: t.x,
            y: t.y,
            z: t.z,
        },
        orientation: Quaternion {
            x: q.i,
            y: q.j,
            z: q.k,
            w: q.w,
        },
    }
}

/// common::Pose -> geometry_msgs/PoseStamped
pub fn core_pose_to_stamped(pose: &CorePose) -> Result<PoseStamped> {
    Ok(PoseStamped {
        header: Header {
            stamp: time_from_seconds(pose.timestamp)?,
            frame_id: RosString {
                data: pose.frame_id.clone(),
            },
        },
        pose: core_pose_to_ros2(pose),
    })
}

/// common::Path -> nav_msgs/Path
pub fn core_path_to_ros2(path: &CorePath) -> Result<Path> {
    let poses = path
        .poses
        .iter()
        .map(core_pose_to_stamped)
        .collect::<Result<Vec<_>>>()?;

    Ok(Path {
        header: Header {
            stamp: time_from_seconds(path.timestamp)?,
            frame_id: RosString {
                data: path.frame_id.clone(),
            },
        },
        poses,
    })
}

/// geometry_msgs/Pose -> nalgebra Isometry3<f64>
pub fn ros2_pose_to_isometry3(pose: &Pose) -> Isometry3<f64> {
    let p = &pose.position;
    let q = &pose.orientation;
    let norm_sq = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    let rotation = if norm_sq.is_finite() && norm_sq >= 1e-12 {
        UnitQuaternion::from_quaternion(NalgebraQuaternion::new(q.w, q.x, q.y, q.z))
    } else {
        UnitQuaternion::identity()
    };

    Isometry3::from_parts(Translation3::new(p.x, p.y, p.z), rotation)
}

/// geometry_msgs/PoseStamped -> common::Pose
pub fn ros2_pose_stamped_to_core(ps: &PoseStamped, seq: u32) -> CorePose {
    CorePose {
        timestamp: time_to_seconds(&ps.header.stamp),
        seq,
        frame_id: ps.header.frame_id.data.clone(),
        pose: ros2_pose_to_isometry3(&ps.pose),
    }
}

/// nav_msgs/Path -> common::Path
pub fn ros2_path_to_core(msg: &Path) -> CorePath {
    let timestamp = time_to_seconds(&msg.header.stamp);
    let poses = msg
        .poses
        .iter()
        .enumerate()
        .map(|(idx, ps)| ros2_pose_stamped_to_core(ps, idx as u32))
        .collect();

    CorePath::new(timestamp, &msg.header.frame_id.data, poses)
}

/// JSON 载荷 -> common::Pose（兼容 PoseStamped 与 Pose 两种结构）。
pub fn decode_goal_pose_json(payload: &[u8]) -> Result<CorePose> {
    if let Ok(ps) = serde_json::from_slice::<PoseStamped>(payload) {
        return Ok(ros2_pose_stamped_to_core(&ps, 0));
    }

    let pose = serde_json::from_slice::<Pose>(payload)?;
    Ok(CorePose {
        timestamp: 0.0,
        seq: 0,
        frame_id: String::new(),
        pose: ros2_pose_to_isometry3(&pose),
    })
}

pub fn encode_goal_feedback_json(feedback: &GoalFeedback) -> Result<String> {
    serde_json::to_string(feedback).map_err(Into::into)
}

pub fn encode_goal_result_json(result: &GoalResult) -> Result<String> {
    serde_json::to_string(result).map_err(Into::into)
}
