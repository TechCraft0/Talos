//! Talos core framework: a ROS 2 style API on top of iceoryx2 shared memory.
//!
//! A [`Node`] owns subscribers and timers and drives them with an iceoryx2 `WaitSet` in
//! [`Node::spin`]. Publishers zero-copy loan shared memory via [`Publisher::loan_uninit`].

pub mod error;
pub mod imu;
pub mod node;
pub mod publisher;
pub mod qos;

pub use error::{Error, Result};
pub use node::{payload_type_name, shutdown_requested, Node};
pub use publisher::{Publisher, Sample, UninitSample};
pub use qos::Qos;
