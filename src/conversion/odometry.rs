use nalgebra::{Isometry3, Quaternion, Translation3, UnitQuaternion};

use crate::msg::geometry_msgs::Transform;
use crate::msg::nav_msgs::Odometry;

/// ROS 2 nav_msgs/Odometry -> nalgebra Isometry3<f64>
/// 只提取位姿部分（pose.pose），忽略 twist 和协方差
pub fn odometry_to_isometry3(odom: &Odometry) -> Isometry3<f64> {
    let t = &odom.pose.pose.position;
    let q = &odom.pose.pose.orientation;

    let translation = Translation3::new(t.x, t.y, t.z);
    let norm_sq = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    let rotation = if norm_sq.is_finite() && norm_sq >= 1e-12 {
        UnitQuaternion::from_quaternion(Quaternion::new(q.w, q.x, q.y, q.z))
    } else {
        UnitQuaternion::identity()
    };

    Isometry3::from_parts(translation, rotation)
}

/// ROS 2 geometry_msgs/Transform -> Option<Isometry3<f64>>
/// 四元数无效（非有限或接近零向量）时返回 None。
pub fn transform_to_isometry3(tf: &Transform) -> Option<Isometry3<f64>> {
    let q = &tf.rotation;
    let norm_sq = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    if !norm_sq.is_finite() || norm_sq < 1e-12 {
        return None;
    }

    let t = &tf.translation;
    Some(Isometry3::from_parts(
        Translation3::new(t.x, t.y, t.z),
        UnitQuaternion::from_quaternion(Quaternion::new(q.w, q.x, q.y, q.z)),
    ))
}
