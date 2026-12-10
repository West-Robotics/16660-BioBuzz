//! Pinhole-camera field-of-view calculations.

/// Namespace matching the Kotlin `CameraOptics` utility object.
#[derive(Debug, Clone, Copy, Default)]
pub struct CameraOptics;

impl CameraOptics {
    /// Nominal pinhole focal length from image diagonal and advertised diagonal FOV.
    ///
    /// Invalid dimensions or an angle outside `(0, 180)` panic, matching
    /// Kotlin's `require` contract.
    pub fn focal_length_from_diagonal_fov(
        image_width_px: i32,
        image_height_px: i32,
        diagonal_fov_deg: f64,
    ) -> f64 {
        focal_length_from_diagonal_fov(image_width_px, image_height_px, diagonal_fov_deg)
    }

    pub fn horizontal_fov_from_diagonal(diagonal_fov_deg: f64, aspect_ratio: f64) -> f64 {
        horizontal_fov_from_diagonal(diagonal_fov_deg, aspect_ratio)
    }
}

pub fn focal_length_from_diagonal_fov(
    image_width_px: i32,
    image_height_px: i32,
    diagonal_fov_deg: f64,
) -> f64 {
    assert!(
        image_width_px > 0
            && image_height_px > 0
            && diagonal_fov_deg > 0.0
            && diagonal_fov_deg < 180.0,
        "image dimensions must be positive and diagonal FOV must be in (0, 180)"
    );
    let diagonal_px = (image_width_px as f64).hypot(image_height_px as f64);
    diagonal_px / (2.0 * (diagonal_fov_deg.to_radians() / 2.0).tan())
}

pub fn horizontal_fov_from_diagonal(diagonal_fov_deg: f64, aspect_ratio: f64) -> f64 {
    assert!(
        aspect_ratio > 0.0 && diagonal_fov_deg > 0.0 && diagonal_fov_deg < 180.0,
        "aspect ratio must be positive and diagonal FOV must be in (0, 180)"
    );
    let half_horizontal = (diagonal_fov_deg.to_radians() / 2.0).tan() * aspect_ratio
        / (1.0 + aspect_ratio * aspect_ratio).sqrt();
    (2.0 * half_horizontal.atan()).to_degrees()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(actual: f64, expected: f64, tolerance: f64) {
        assert!(
            (actual - expected).abs() <= tolerance,
            "expected {expected}, got {actual}"
        );
    }

    #[test]
    fn official_diagonal_specification_derives_nominal_640x480_intrinsics() {
        let focal = focal_length_from_diagonal_fov(640, 480, 55.0);
        close(focal, 768.39, 0.01);
        close(horizontal_fov_from_diagonal(55.0, 4.0 / 3.0), 45.22, 0.01);
        let diagonal_from_focal = 2.0 * ((640.0_f64).hypot(480.0) / (2.0 * focal)).atan();
        close(diagonal_from_focal, 55.0_f64.to_radians(), 1e-9);
    }

    #[test]
    fn horizontal_field_of_view_matches_focal_length() {
        let focal = focal_length_from_diagonal_fov(640, 480, 55.0);
        let horizontal = horizontal_fov_from_diagonal(55.0, 4.0 / 3.0);
        close(
            horizontal,
            (2.0 * (320.0 / focal).atan()).to_degrees(),
            1e-9,
        );
        close(
            55.0,
            (2.0 * ((horizontal.to_radians() / 2.0).tan() * 5.0 / 4.0).atan()).to_degrees(),
            1e-9,
        );
    }

    #[test]
    #[should_panic]
    fn invalid_optics_are_rejected() {
        focal_length_from_diagonal_fov(0, 480, 55.0);
    }
}
