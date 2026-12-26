use common::Twist as CoreTwist;
use nalgebra::Vector3 as CoreVector3;

use crate::msg::geometry_msgs::{Twist, Vector3};

/// common::Twist -> geometry_msgs/Twist
pub fn core_twist_to_ros2(cmd: &CoreTwist) -> Twist {
    Twist {
        linear: Vector3 {
            x: cmd.linear.x,
            y: cmd.linear.y,
            z: cmd.linear.z,
        },
        angular: Vector3 {
            x: cmd.angular.x,
            y: cmd.angular.y,
            z: cmd.angular.z,
        },
    }
}

/// geometry_msgs/Twist -> common::Twist
pub fn ros2_twist_to_core(msg: &Twist) -> CoreTwist {
    CoreTwist {
        linear: CoreVector3::new(msg.linear.x, msg.linear.y, msg.linear.z),
        angular: CoreVector3::new(msg.angular.x, msg.angular.y, msg.angular.z),
    }
}
