//! Navigation without GPS and without a radio link.
//!
//! `odom`: speed and position from joint angles, joint torques and the IMU.
//! `route`: follow points, remember the way, return along it, notice when the robot is stuck.
//! `dock`: the last half metre to a station with a marker.
//!
//! Frame: x forward and y left of the pose at the start, z up, metres.

pub mod dock;
pub mod odom;
pub mod plan;
pub mod route;

/// Angle in -pi..pi.
pub fn wrap(a: f32) -> f32 { a.sin().atan2(a.cos()) }
