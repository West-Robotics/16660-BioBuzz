//! Ray/plane projection for the downward-looking floor camera.

/// A floor-plane point in the robot frame: +forward, +left.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RobotGroundPoint {
    pub forward_cm: f64,
    pub left_cm: f64,
}

impl RobotGroundPoint {
    pub fn distance_cm(&self) -> f64 {
        self.forward_cm.hypot(self.left_cm)
    }

    pub fn bearing_deg(&self) -> f64 {
        (-self.left_cm).atan2(self.forward_cm).to_degrees()
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImagePixel {
    pub x: f64,
    pub y: f64,
}

/// Projects the down-looking camera onto a horizontal floor plane.
///
/// Positive tilt moves the optical axis from vertical toward robot-forward.
/// At zero roll, image top looks farther forward and image bottom looks nearer;
/// a 180-degree roll reverses both image axes.
#[derive(Debug, Clone)]
pub struct DownCameraGeometry {
    focal_length_px: f64,
    center_x_px: f64,
    center_y_px: f64,
    camera_height_cm: f64,
    camera_forward_cm: f64,
    camera_left_cm: f64,
    optical: [f64; 3],
    right: [f64; 3],
    down: [f64; 3],
}

impl DownCameraGeometry {
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        focal_length_px: f64,
        center_x_px: f64,
        center_y_px: f64,
        camera_height_cm: f64,
        camera_forward_cm: f64,
        camera_left_cm: f64,
        tilt_from_vertical_deg: f64,
        yaw_deg: f64,
        roll_deg: f64,
    ) -> Self {
        let tilt = tilt_from_vertical_deg.to_radians();
        let yaw = yaw_deg.to_radians();
        let roll = roll_deg.to_radians();
        let (st, ct) = tilt.sin_cos();
        let (sr, cr) = roll.sin_cos();

        let base_optical = [st, 0.0, -ct];
        let base_right = [0.0, -1.0, 0.0];
        let base_down = [-ct, 0.0, -st];
        let rolled_right = std::array::from_fn(|i| base_right[i] * cr + base_down[i] * sr);
        let rolled_down = std::array::from_fn(|i| -base_right[i] * sr + base_down[i] * cr);

        let (sy, cy) = yaw.sin_cos();
        let rotate_yaw = |v: [f64; 3]| [v[0] * cy - v[1] * sy, v[0] * sy + v[1] * cy, v[2]];
        Self {
            focal_length_px,
            center_x_px,
            center_y_px,
            camera_height_cm,
            camera_forward_cm,
            camera_left_cm,
            optical: rotate_yaw(base_optical),
            right: rotate_yaw(rolled_right),
            down: rotate_yaw(rolled_down),
        }
    }

    /// Constructs a camera with the original optional-argument defaults.
    pub fn floor_camera(
        focal_length_px: f64,
        center_x_px: f64,
        center_y_px: f64,
        camera_height_cm: f64,
    ) -> Self {
        Self::new(
            focal_length_px,
            center_x_px,
            center_y_px,
            camera_height_cm,
            0.0,
            0.0,
            25.0,
            0.0,
            0.0,
        )
    }

    pub fn ground_point(
        &self,
        pixel_x: f64,
        pixel_y: f64,
        target_height_cm: f64,
    ) -> Option<RobotGroundPoint> {
        if self.focal_length_px <= 0.0 || self.camera_height_cm <= target_height_cm {
            return None;
        }
        let dx = (pixel_x - self.center_x_px) / self.focal_length_px;
        let dy = (pixel_y - self.center_y_px) / self.focal_length_px;
        let direction: [f64; 3] =
            std::array::from_fn(|i| self.optical[i] + dx * self.right[i] + dy * self.down[i]);
        if direction[2] >= -1e-9 {
            return None;
        }
        let ray_length = (target_height_cm - self.camera_height_cm) / direction[2];
        if ray_length <= 0.0 || !ray_length.is_finite() {
            return None;
        }
        let forward = self.camera_forward_cm + ray_length * direction[0];
        let left = self.camera_left_cm + ray_length * direction[1];
        (forward.is_finite() && left.is_finite()).then_some(RobotGroundPoint {
            forward_cm: forward,
            left_cm: left,
        })
    }

    pub fn ground_point_on_floor(&self, pixel_x: f64, pixel_y: f64) -> Option<RobotGroundPoint> {
        self.ground_point(pixel_x, pixel_y, 0.0)
    }

    pub fn project(
        &self,
        forward_cm: f64,
        left_cm: f64,
        target_height_cm: f64,
    ) -> Option<ImagePixel> {
        if self.focal_length_px <= 0.0 || self.camera_height_cm <= target_height_cm {
            return None;
        }
        let vector = [
            forward_cm - self.camera_forward_cm,
            left_cm - self.camera_left_cm,
            target_height_cm - self.camera_height_cm,
        ];
        let optical_distance = dot(vector, self.optical);
        if optical_distance <= 1e-9 {
            return None;
        }
        let x =
            self.center_x_px + self.focal_length_px * dot(vector, self.right) / optical_distance;
        let y = self.center_y_px + self.focal_length_px * dot(vector, self.down) / optical_distance;
        (x.is_finite() && y.is_finite()).then_some(ImagePixel { x, y })
    }

    pub fn project_on_floor(&self, forward_cm: f64, left_cm: f64) -> Option<ImagePixel> {
        self.project(forward_cm, left_cm, 0.0)
    }

    pub fn near_blind_distance_cm(
        &self,
        image_height_pixels: i32,
        target_height_cm: f64,
    ) -> Option<f64> {
        if image_height_pixels <= 0 {
            return None;
        }
        [
            self.ground_point(self.center_x_px, 0.0, target_height_cm),
            self.ground_point(
                self.center_x_px,
                image_height_pixels as f64 - 1.0,
                target_height_cm,
            ),
        ]
        .into_iter()
        .flatten()
        .map(|p| p.distance_cm())
        .min_by(f64::total_cmp)
    }

    pub fn near_blind_distance_on_floor(&self, image_height_pixels: i32) -> Option<f64> {
        self.near_blind_distance_cm(image_height_pixels, 0.0)
    }
}

#[inline]
fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn geometry(
        tilt: f64,
        height: f64,
        forward: f64,
        left: f64,
        yaw: f64,
        roll: f64,
    ) -> DownCameraGeometry {
        DownCameraGeometry::new(543.0, 320.0, 240.0, height, forward, left, tilt, yaw, roll)
    }

    fn close(actual: f64, expected: f64, tolerance: f64) {
        assert!(
            (actual - expected).abs() <= tolerance,
            "expected {expected}, got {actual}"
        );
    }

    #[test]
    fn central_ray_uses_tilt_from_vertical_and_mount_offset() {
        let point = geometry(25.0, 30.0, 15.0, 2.0, 0.0, 0.0)
            .ground_point_on_floor(320.0, 240.0)
            .unwrap();
        close(
            point.forward_cm,
            15.0 + 30.0 * 25.0_f64.to_radians().tan(),
            1e-9,
        );
        close(point.left_cm, 2.0, 1e-9);
        close(point.bearing_deg(), -3.946647337570405, 1e-9);
    }

    #[test]
    fn image_right_is_robot_right_and_image_bottom_is_nearer() {
        let geometry = geometry(25.0, 30.0, 0.0, 0.0, 0.0, 0.0);
        let center = geometry.ground_point_on_floor(320.0, 240.0).unwrap();
        let right = geometry.ground_point_on_floor(400.0, 240.0).unwrap();
        let bottom = geometry.ground_point_on_floor(320.0, 400.0).unwrap();
        let top = geometry.ground_point_on_floor(320.0, 80.0).unwrap();
        assert!(right.left_cm < center.left_cm);
        assert!(right.bearing_deg() > 0.0);
        assert!(bottom.distance_cm() < center.distance_cm());
        assert!(top.distance_cm() > center.distance_cm());
    }

    #[test]
    fn projection_round_trips_pixels_with_yaw_and_roll() {
        let geometry = geometry(25.0, 30.0, 15.0, -3.0, 7.0, -4.0);
        for (x, y) in [(320.0, 240.0), (400.0, 300.0), (250.0, 180.0)] {
            let point = geometry.ground_point(x, y, 4.0).unwrap();
            let pixel = geometry
                .project(point.forward_cm, point.left_cm, 4.0)
                .unwrap();
            close(pixel.x, x, 1e-8);
            close(pixel.y, y, 1e-8);
        }
    }

    #[test]
    fn upside_down_mount_flips_both_image_axes() {
        let geometry = geometry(25.0, 30.0, 0.0, 0.0, 0.0, 180.0);
        let center = geometry.ground_point_on_floor(320.0, 240.0).unwrap();
        let pixel_right = geometry.ground_point_on_floor(400.0, 240.0).unwrap();
        let pixel_bottom = geometry.ground_point_on_floor(320.0, 400.0).unwrap();
        assert!(pixel_right.left_cm > center.left_cm);
        assert!(pixel_bottom.distance_cm() > center.distance_cm());
        let pixel = geometry
            .project_on_floor(pixel_bottom.forward_cm, pixel_bottom.left_cm)
            .unwrap();
        close(pixel.x, 320.0, 1e-9);
        close(pixel.y, 400.0, 1e-9);
        let expected = geometry
            .ground_point_on_floor(320.0, 0.0)
            .unwrap()
            .distance_cm();
        close(
            geometry.near_blind_distance_on_floor(480).unwrap(),
            expected,
            1e-9,
        );
    }

    #[test]
    fn near_blind_distance_uses_nearer_image_edge() {
        let geometry = geometry(25.0, 30.0, 15.0, 0.0, 0.0, 0.0);
        let expected = geometry
            .ground_point_on_floor(320.0, 479.0)
            .unwrap()
            .distance_cm();
        close(
            geometry.near_blind_distance_on_floor(480).unwrap(),
            expected,
            1e-9,
        );
    }

    #[test]
    fn upward_rays_and_impossible_target_heights_are_rejected() {
        assert!(
            geometry(25.0, 30.0, 0.0, 0.0, 0.0, 0.0)
                .ground_point_on_floor(320.0, -1000.0)
                .is_none()
        );
        assert!(
            geometry(25.0, 10.0, 0.0, 0.0, 0.0, 0.0)
                .ground_point(320.0, 240.0, 12.0)
                .is_none()
        );
        assert!(
            geometry(25.0, 30.0, 0.0, 0.0, 0.0, 0.0)
                .project(20.0, 0.0, 31.0)
                .is_none()
        );
    }
}
