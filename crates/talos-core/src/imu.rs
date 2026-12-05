//! Shared IMU frame conversion and quaternion integration helpers.

/// Coordinate frame in which `/sensor/imu` angular velocity and orientation are expressed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ImuFrame {
    /// ROS base/lidar convention: +X forward, +Y left, +Z up.
    Lidar,
    /// M2DGR `camera_imu_optical_frame`: +X right, +Y down, +Z forward.
    CameraOptical,
}

impl ImuFrame {
    pub fn parse(value: &str) -> Option<Self> {
        match value {
            "lidar" | "base" | "base_link" => Some(Self::Lidar),
            "optical" | "camera" | "camera_optical" | "camera_imu_optical" => {
                Some(Self::CameraOptical)
            }
            _ => None,
        }
    }

    /// Rotation from the IMU frame to the lidar frame.
    const fn is_optical(self) -> bool {
        matches!(self, Self::CameraOptical)
    }
}

/// Converts angular velocity into the lidar frame.
pub fn angular_velocity(frame: ImuFrame, gyro: [f32; 3]) -> [f32; 3] {
    if frame.is_optical() {
        // x_lidar = z_opt, y_lidar = -x_opt, z_lidar = -y_opt.
        [gyro[2], -gyro[0], -gyro[1]]
    } else {
        gyro
    }
}

/// Converts linear acceleration into the lidar frame.
pub fn linear_acceleration(frame: ImuFrame, accel: [f32; 3]) -> [f32; 3] {
    if frame.is_optical() {
        [accel[2], -accel[0], -accel[1]]
    } else {
        accel
    }
}

/// True only for finite quaternions with a plausible norm.
pub fn valid_quaternion(q: [f32; 4]) -> bool {
    if q.iter().any(|value| !value.is_finite()) {
        return false;
    }
    let norm_sq = q.iter().map(|value| value * value).sum::<f32>();
    (0.25..=4.0).contains(&norm_sq)
}

/// Converts an orientation quaternion `[x, y, z, w]` from the IMU frame to the lidar frame.
pub fn quat_to_lidar(frame: ImuFrame, q: [f32; 4]) -> [f32; 4] {
    if q.iter().any(|value| !value.is_finite()) {
        return [0.0, 0.0, 0.0, 1.0];
    }
    if !frame.is_optical() {
        return quat_normalize(q);
    }
    // q_R rotates optical vectors into lidar coordinates.
    const Q_OPTICAL_TO_LIDAR: [f32; 4] = [-0.5, 0.5, -0.5, 0.5];
    let rotated = quat_mul(
        quat_mul(Q_OPTICAL_TO_LIDAR, q),
        quat_conjugate(Q_OPTICAL_TO_LIDAR),
    );
    quat_normalize(rotated)
}

pub fn quat_normalize(q: [f32; 4]) -> [f32; 4] {
    let norm = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
    if !norm.is_finite() || norm <= 1.0e-6 {
        [0.0, 0.0, 0.0, 1.0]
    } else {
        [q[0] / norm, q[1] / norm, q[2] / norm, q[3] / norm]
    }
}

pub fn quat_conjugate([x, y, z, w]: [f32; 4]) -> [f32; 4] {
    [-x, -y, -z, w]
}

pub fn quat_mul(a: [f32; 4], b: [f32; 4]) -> [f32; 4] {
    [
        a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
        a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
        a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
        a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2],
    ]
}

/// Integrates a body-frame angular velocity with a **right** quaternion increment:
/// `q <- normalize(q * dq)`. Non-finite inputs leave the attitude unchanged.
pub fn integrate_right(q: [f32; 4], omega: [f32; 3], dt: f32) -> [f32; 4] {
    if omega.iter().any(|value| !value.is_finite()) || !dt.is_finite() || dt <= 0.0 {
        return quat_normalize(q);
    }
    let rate = (omega[0] * omega[0] + omega[1] * omega[1] + omega[2] * omega[2]).sqrt();
    if !rate.is_finite() || rate <= 1.0e-9 {
        return quat_normalize(q);
    }
    let half = 0.5 * rate * dt;
    let scale = half.sin() / rate;
    let delta = [
        omega[0] * scale,
        omega[1] * scale,
        omega[2] * scale,
        half.cos(),
    ];
    quat_normalize(quat_mul(quat_normalize(q), delta))
}

pub fn rotate_vector(q: [f32; 4], vector: [f32; 3]) -> [f32; 3] {
    let [x, y, z, w] = quat_normalize(q);
    let tx = 2.0 * (y * vector[2] - z * vector[1]);
    let ty = 2.0 * (z * vector[0] - x * vector[2]);
    let tz = 2.0 * (x * vector[1] - y * vector[0]);
    [
        vector[0] + w * tx + (y * tz - z * ty),
        vector[1] + w * ty + (z * tx - x * tz),
        vector[2] + w * tz + (x * ty - y * tx),
    ]
}

pub fn yaw(q: [f32; 4]) -> f32 {
    let [x, y, z, w] = quat_normalize(q);
    (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z))
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::f32::consts::FRAC_PI_2;

    fn assert_close(left: [f32; 3], right: [f32; 3]) {
        for (a, b) in left.iter().zip(right) {
            assert!((a - b).abs() < 1.0e-5, "{left:?} != {right:?}");
        }
    }

    #[test]
    fn left_turn_uses_right_multiplication() {
        let q = integrate_right([0.0, 0.0, 0.0, 1.0], [0.0, 0.0, FRAC_PI_2], 1.0);
        assert!((yaw(q) - FRAC_PI_2).abs() < 1.0e-5);
        assert_close(rotate_vector(q, [1.0, 0.0, 0.0]), [0.0, 1.0, 0.0]);
    }

    #[test]
    fn right_turn_moves_forward_to_negative_y() {
        let q = integrate_right([0.0, 0.0, 0.0, 1.0], [0.0, 0.0, -FRAC_PI_2], 1.0);
        assert!((yaw(q) + FRAC_PI_2).abs() < 1.0e-5);
        assert_close(rotate_vector(q, [1.0, 0.0, 0.0]), [0.0, -1.0, 0.0]);
    }

    #[test]
    fn compound_rotation_body_frame_order() {
        let q = integrate_right([0.0, 0.0, 0.0, 1.0], [0.0, 0.0, FRAC_PI_2], 1.0);
        let q = integrate_right(q, [FRAC_PI_2, 0.0, 0.0], 1.0);
        assert_close(rotate_vector(q, [1.0, 0.0, 0.0]), [0.0, 1.0, 0.0]);
        assert_close(rotate_vector(q, [0.0, 1.0, 0.0]), [0.0, 0.0, 1.0]);
    }

    #[test]
    fn invalid_quaternions_are_rejected() {
        assert!(!valid_quaternion([f32::INFINITY, 0.0, 0.0, 1.0]));
        assert!(!valid_quaternion([f32::NAN, 0.0, 0.0, 1.0]));
        assert!(!valid_quaternion([0.0, 0.0, 0.0, 0.0]));
        assert!(!valid_quaternion([0.0, 0.0, 0.0, 3.0]));
        assert!(valid_quaternion([0.0, 0.0, 0.0, 1.0]));
    }

    #[test]
    fn optical_yaw_rate_maps_to_negative_lidar_z() {
        let lidar = angular_velocity(ImuFrame::CameraOptical, [0.0, 1.0, 0.0]);
        assert_eq!(lidar, [0.0, 0.0, -1.0]);
        let lidar = angular_velocity(ImuFrame::CameraOptical, [1.0, 2.0, 3.0]);
        assert_eq!(lidar, [3.0, -1.0, -2.0]);
    }

    #[test]
    fn non_finite_gyro_is_rejected() {
        let start = [0.0, 0.0, 0.0, 1.0];
        let q = integrate_right(start, [f32::NAN, 0.0, 0.0], 1.0);
        assert_eq!(q, start);
        let q = integrate_right(start, [0.0, f32::INFINITY, 0.0], 1.0);
        assert_eq!(q, start);
    }
}
