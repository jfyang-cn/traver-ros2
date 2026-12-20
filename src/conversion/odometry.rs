use nalgebra::{Isometry3, Quaternion, Translation3, UnitQuaternion};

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
