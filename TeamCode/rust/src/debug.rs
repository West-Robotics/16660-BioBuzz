//! Vision debugging utilities for HSV calibration and detection overlays.
//!
//! Provides VisionProcessor implementations for:
//! - MetadataOverlay: draws detection labels with distance/angle on camera streams
//! - CalibrationProcessor: real-time HSV range tweaking with contour detection
//! - CalibrationOverlay: displays live calibration HSV values
//!
//! All processors are only active when `DEBUG_MODE` is true.

use std::sync::{Arc, Mutex};

/// Global debug mode flag. Enables/disables all debug vision processors.
/// Should be configured at startup based on build type.
pub static DEBUG_MODE: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(true);

/// Sets the DEBUG_MODE flag. Should be called at startup.
pub fn set_debug_mode(enabled: bool) {
    DEBUG_MODE.store(enabled, std::sync::atomic::Ordering::SeqCst);
}

/// Checks if debug mode is enabled.
pub fn is_debug_mode() -> bool {
    DEBUG_MODE.load(std::sync::atomic::Ordering::SeqCst)
}

/// HSV color range for calibration tuning.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HsvRange {
    /// Minimum H value (0-179)
    pub h_min: f64,
    /// Maximum H value (0-179)
    pub h_max: f64,
    /// Minimum S value (0-255)
    pub s_min: f64,
    /// Maximum S value (0-255)
    pub s_max: f64,
    /// Minimum V value (0-255)
    pub v_min: f64,
    /// Maximum V value (0-255)
    pub v_max: f64,
}

impl HsvRange {
    pub fn new(h_range: (f64, f64), s_range: (f64, f64), v_range: (f64, f64)) -> Self {
        Self {
            h_min: h_range.0.min(h_range.1),
            h_max: h_range.0.max(h_range.1),
            s_min: s_range.0.min(s_range.1),
            s_max: s_range.0.max(s_range.1),
            v_min: v_range.0.min(v_range.1),
            v_max: v_range.0.max(v_range.1),
        }
    }

    pub fn default_range() -> Self {
        Self {
            h_min: 0.0,
            h_max: 180.0,
            s_min: 100.0,
            s_max: 255.0,
            v_min: 100.0,
            v_max: 255.0,
        }
    }
}

impl Default for HsvRange {
    fn default() -> Self {
        Self::default_range()
    }
}

/// Detection from vision processing.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Detection {
    /// Label describing what was detected (e.g., "Hive Cluster RED SCORING").
    pub label: String,
    /// Distance from camera to target in millimeters.
    pub distance_mm: f64,
    /// Angle relative to robot centerline in degrees (+ = right).
    pub angle_degrees: f64,
    /// X offset in millimeters.
    pub x_mm: f64,
    /// Y offset in millimeters.
    pub y_mm: f64,
    /// Z offset in millimeters.
    pub z_mm: f64,
    /// Additional metadata string.
    pub metadata: String,
    /// Screen X coordinate in pixels.
    pub screen_x: f32,
    /// Screen Y coordinate in pixels.
    pub screen_y: f32,
}

impl Detection {
    /// Creates a new detection with default values.
    pub fn new(label: impl Into<String>) -> Self {
        Self {
            label: label.into(),
            distance_mm: 0.0,
            angle_degrees: 0.0,
            x_mm: 0.0,
            y_mm: 0.0,
            z_mm: 0.0,
            metadata: String::new(),
            screen_x: 0.0,
            screen_y: 0.0,
        }
    }

    /// Formats detection info for display.
    pub fn formatted_info(&self) -> String {
        format!(
            "{}\nDist: {:.0}mm\nAngle: {:.0}°",
            self.label, self.distance_mm, self.angle_degrees
        )
    }
}

/// Output from processing a camera frame with HSV range.
#[derive(Debug, Clone, PartialEq)]
pub struct CalibrationResult {
    /// Bounding rectangles of detected contours.
    pub contours: Vec<Contour>,
    /// Number of frames processed.
    pub frames_processed: i64,
    /// Whether the calibration succeeded.
    pub success: bool,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Contour {
    /// X coordinate of top-left corner in pixels.
    pub x: f32,
    /// Y coordinate of top-left corner in pixels.
    pub y: f32,
    /// Width in pixels.
    pub width: f32,
    /// Height in pixels.
    pub height: f32,
}

impl Contour {
    pub fn new(x: f32, y: f32, w: f32, h: f32) -> Self {
        Self {
            x,
            y,
            width: w,
            height: h,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PixelFormat {
    Rgb,
    Rgba,
}

impl PixelFormat {
    fn channels(self) -> usize {
        match self {
            Self::Rgb => 3,
            Self::Rgba => 4,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CalibrationError {
    DimensionsOverflow,
    StrideTooSmall,
    BufferTooSmall,
}

impl std::fmt::Display for CalibrationError {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let message = match self {
            Self::DimensionsOverflow => "frame dimensions overflow addressable memory",
            Self::StrideTooSmall => "row stride is smaller than one packed pixel row",
            Self::BufferTooSmall => "pixel buffer is smaller than the described frame",
        };
        formatter.write_str(message)
    }
}

impl std::error::Error for CalibrationError {}

/// Vision processor that displays detection metadata overlay on camera stream.
#[derive(Debug, Clone)]
pub struct MetadataOverlay {
    /// Current detections to display.
    detections: Arc<Mutex<Vec<Detection>>>,
    /// Text size for overlay (in pixels at default scale).
    text_size: f32,
    /// Whether anti-aliasing is enabled.
    anti_alias: bool,
}

impl MetadataOverlay {
    /// Creates a new metadata overlay.
    pub fn new() -> Self {
        Self {
            detections: Arc::new(Mutex::new(Vec::new())),
            text_size: 25.0,
            anti_alias: true,
        }
    }

    /// Updates the detections to display.
    pub fn update_detections(&self, new_detections: Vec<Detection>) {
        let mut guard = self.detections.lock().unwrap();
        *guard = new_detections;
    }

    /// Returns a copy of the current detections.
    pub fn get_detections(&self) -> Vec<Detection> {
        self.detections.lock().unwrap().clone()
    }

    /// Returns the formatted text for a single detection.
    pub fn format_detection_text(detection: &Detection) -> Vec<String> {
        let text = detection.formatted_info();
        text.split('\n').map(|s| s.to_string()).collect()
    }

    pub fn text_size(&self) -> f32 {
        self.text_size
    }

    pub fn anti_alias(&self) -> bool {
        self.anti_alias
    }

    /// Checks if this processor should be active.
    pub fn is_active(&self) -> bool {
        is_debug_mode()
    }
}

impl Default for MetadataOverlay {
    fn default() -> Self {
        Self::new()
    }
}

/// Vision processor for real-time HSV calibration with contour detection.
#[derive(Debug, Clone)]
pub struct CalibrationProcessor {
    /// Current HSV minimum range.
    min: HsvRange,
    /// Current HSV maximum range.
    max: HsvRange,
    /// Number of contours detected in the current frame.
    contour_count: usize,
    /// Total frames processed.
    frames_processed: i64,
    /// Whether calibration is active.
    active: bool,
}

impl CalibrationProcessor {
    /// Creates a new calibration processor with default HSV range.
    pub fn new() -> Self {
        Self {
            min: HsvRange::new((0.0, 100.0), (100.0, 100.0), (100.0, 100.0)),
            max: HsvRange::new((180.0, 180.0), (255.0, 255.0), (255.0, 255.0)),
            contour_count: 0,
            frames_processed: 0,
            active: false,
        }
    }

    /// Sets the HSV minimum range.
    pub fn set_hsv_min(&mut self, min: HsvRange) {
        self.min = min;
    }

    /// Sets the HSV maximum range.
    pub fn set_hsv_max(&mut self, max: HsvRange) {
        self.max = max;
    }

    /// Returns the current HSV range.
    pub fn hsv_range(&self) -> (HsvRange, HsvRange) {
        (self.min, self.max)
    }

    /// Converts RGB/RGBA pixels to OpenCV-range HSV, thresholds them, and
    /// returns bounding boxes for all 8-connected external components.
    pub fn process_frame(
        &mut self,
        pixels: &[u8],
        width: usize,
        height: usize,
        stride: usize,
        format: PixelFormat,
    ) -> Result<CalibrationResult, CalibrationError> {
        if !is_debug_mode() {
            return Ok(CalibrationResult {
                contours: Vec::new(),
                frames_processed: self.frames_processed,
                success: false,
            });
        }

        let channels = format.channels();
        let row_bytes = width
            .checked_mul(channels)
            .ok_or(CalibrationError::DimensionsOverflow)?;
        let area = width
            .checked_mul(height)
            .ok_or(CalibrationError::DimensionsOverflow)?;
        let required_bytes = if height == 0 {
            0
        } else {
            stride
                .checked_mul(height - 1)
                .and_then(|offset| offset.checked_add(row_bytes))
                .ok_or(CalibrationError::DimensionsOverflow)?
        };
        if height > 0 && stride < row_bytes {
            return Err(CalibrationError::StrideTooSmall);
        }
        if pixels.len() < required_bytes {
            return Err(CalibrationError::BufferTooSmall);
        }

        let mut mask = vec![0_u8; area];
        for y in 0..height {
            for x in 0..width {
                let offset = y * stride + x * channels;
                let (h, s, v) = rgb_to_hsv(pixels[offset], pixels[offset + 1], pixels[offset + 2]);
                let matches = f64::from(h) >= self.min.h_min
                    && f64::from(h) <= self.max.h_max
                    && f64::from(s) >= self.min.s_min
                    && f64::from(s) <= self.max.s_max
                    && f64::from(v) >= self.min.v_min
                    && f64::from(v) <= self.max.v_max;
                mask[y * width + x] = u8::from(matches);
            }
        }

        let contours = external_bounding_boxes(&mask, width, height);
        self.contour_count = contours.len();
        self.frames_processed = self.frames_processed.saturating_add(1);
        Ok(CalibrationResult {
            contours,
            frames_processed: self.frames_processed,
            success: true,
        })
    }

    pub fn frames_processed(&self) -> i64 {
        self.frames_processed
    }

    /// Activates or deactivates calibration mode.
    pub fn set_active(&mut self, active: bool) {
        self.active = active;
    }

    /// Returns whether calibration is active.
    pub fn is_active(&self) -> bool {
        self.active
    }

    /// Updates the HSV thresholds for calibration.
    pub fn update_thresholds(&mut self, h: (f64, f64), s: (f64, f64), v: (f64, f64)) {
        self.min = HsvRange::new(
            (h.0.min(h.1), h.0.max(h.1)),
            (s.0.min(s.1), s.0.max(s.1)),
            (v.0.min(v.1), v.0.max(v.1)),
        );
        self.max = HsvRange::new(
            (h.0.min(h.1), h.0.max(h.1)),
            (s.0.min(s.1), s.0.max(s.1)),
            (v.0.min(v.1), v.0.max(v.1)),
        );
    }

    /// Returns the number of contours found in the last processed frame.
    pub fn contour_count(&self) -> usize {
        self.contour_count
    }
}

impl Default for CalibrationProcessor {
    fn default() -> Self {
        Self::new()
    }
}

fn rgb_to_hsv(r: u8, g: u8, b: u8) -> (u8, u8, u8) {
    let maximum = r.max(g).max(b);
    let minimum = r.min(g).min(b);
    let delta = maximum - minimum;
    if delta == 0 {
        return (0, 0, maximum);
    }

    let r = f64::from(r);
    let g = f64::from(g);
    let b = f64::from(b);
    let delta = f64::from(delta);
    let mut hue = if maximum == r as u8 {
        30.0 * ((g - b) / delta).rem_euclid(6.0)
    } else if maximum == g as u8 {
        30.0 * ((b - r) / delta + 2.0)
    } else {
        30.0 * ((r - g) / delta + 4.0)
    };
    if hue >= 180.0 {
        hue -= 180.0;
    }
    let saturation = if maximum == 0 {
        0.0
    } else {
        255.0 * delta / f64::from(maximum)
    };
    (
        hue.round().clamp(0.0, 179.0) as u8,
        saturation.round().clamp(0.0, 255.0) as u8,
        maximum,
    )
}

fn external_bounding_boxes(mask: &[u8], width: usize, height: usize) -> Vec<Contour> {
    if width == 0 || height == 0 {
        return Vec::new();
    }

    let mut visited = vec![false; width * height];
    let mut stack = Vec::new();
    let mut contours = Vec::new();
    for start_y in 0..height {
        for start_x in 0..width {
            let start = start_y * width + start_x;
            if visited[start] || mask[start] == 0 {
                continue;
            }
            visited[start] = true;
            stack.push(start);
            let (mut min_x, mut max_x) = (start_x, start_x);
            let (mut min_y, mut max_y) = (start_y, start_y);

            while let Some(index) = stack.pop() {
                let x = index % width;
                let y = index / width;
                min_x = min_x.min(x);
                max_x = max_x.max(x);
                min_y = min_y.min(y);
                max_y = max_y.max(y);

                for neighbor_y in y.saturating_sub(1)..=(y + 1).min(height - 1) {
                    for neighbor_x in x.saturating_sub(1)..=(x + 1).min(width - 1) {
                        let neighbor = neighbor_y * width + neighbor_x;
                        if !visited[neighbor] && mask[neighbor] != 0 {
                            visited[neighbor] = true;
                            stack.push(neighbor);
                        }
                    }
                }
            }

            contours.push(Contour::new(
                min_x as f32,
                min_y as f32,
                (max_x - min_x + 1) as f32,
                (max_y - min_y + 1) as f32,
            ));
        }
    }
    contours
}

/// Vision processor that displays live calibration HSV values on the camera preview.
/// Shows the numbers ON the Driver Station image in the top-left corner.
#[derive(Debug, Clone)]
pub struct CalibrationOverlay {
    /// Text to display in the overlay.
    text: Arc<Mutex<String>>,
    /// Text color: yellow or other.
    text_color: OverlayColor,
    /// Text size in pixels.
    text_size: f32,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum OverlayColor {
    Yellow,
    Cyan,
    White,
}

impl CalibrationOverlay {
    /// Creates a new calibration overlay.
    pub fn new() -> Self {
        Self {
            text: Arc::new(Mutex::new(String::new())),
            text_color: OverlayColor::Yellow,
            text_size: 28.0,
        }
    }

    /// Sets the text to display.
    pub fn set_text(&self, text: impl Into<String>) {
        let mut guard = self.text.lock().unwrap();
        *guard = text.into();
    }

    /// Returns the current text to display.
    pub fn get_text(&self) -> String {
        self.text.lock().unwrap().clone()
    }

    /// Sets the text color.
    pub fn set_text_color(&mut self, color: OverlayColor) {
        self.text_color = color;
    }

    /// Returns the current text color.
    pub fn text_color(&self) -> OverlayColor {
        self.text_color
    }

    pub fn text_size(&self) -> f32 {
        self.text_size
    }

    /// Checks if this processor should be active.
    pub fn is_active(&self) -> bool {
        is_debug_mode()
    }

    /// Creates a multi-line text display for the overlay.
    pub fn format_text(lines: &[&str]) -> String {
        lines.join("\n")
    }
}

impl Default for CalibrationOverlay {
    fn default() -> Self {
        Self::new()
    }
}

/// Creates a calibration overlay with the given HSV values.
pub fn create_hsv_overlay_text(
    h_min: f64,
    s_min: f64,
    v_min: f64,
    h_max: f64,
    s_max: f64,
    v_max: f64,
) -> String {
    format!(
        "HSV: [{:.0}-{:.0}, {:.0}-{:.0}, {:.0}-{:.0}]",
        h_min, h_max, s_min, s_max, v_min, v_max
    )
}

/// Creates detection overlay text for a single detection.
pub fn create_detection_overlay_text(
    label: &str,
    distance_mm: f64,
    angle_deg: f64,
    screen_x: f32,
    screen_y: f32,
) -> String {
    format!(
        "{}{}\nDist: {:.0}mm\nAngle: {:.0}°",
        label,
        screen_label_coords(screen_x, screen_y),
        distance_mm,
        angle_deg
    )
}

/// Formats screen coordinates for the overlay label.
fn screen_label_coords(x: f32, y: f32) -> String {
    format!(" ({:.0},{:.0})", x, y)
}

#[cfg(test)]
mod tests {
    use super::*;

    static DEBUG_MODE_TEST_LOCK: Mutex<()> = Mutex::new(());

    #[test]
    fn debug_mode_defaults_to_true() {
        let _guard = DEBUG_MODE_TEST_LOCK.lock().unwrap();
        assert!(is_debug_mode());
    }

    #[test]
    fn set_debug_mode_allows_toggle() {
        let _guard = DEBUG_MODE_TEST_LOCK.lock().unwrap();
        set_debug_mode(false);
        assert!(!is_debug_mode());

        set_debug_mode(true);
        assert!(is_debug_mode());
    }

    #[test]
    fn hsv_range_created_correctly() {
        let range = HsvRange::new((10.0, 100.0), (50.0, 200.0), (30.0, 150.0));
        assert_eq!(range.h_min, 10.0);
        assert_eq!(range.h_max, 100.0);
        assert_eq!(range.s_min, 50.0);
        assert_eq!(range.s_max, 200.0);
        assert_eq!(range.v_min, 30.0);
        assert_eq!(range.v_max, 150.0);
    }

    #[test]
    fn hsv_range_handles_reversed_values() {
        // Kotlin version swaps min/max if they're in wrong order
        let range = HsvRange::new((100.0, 10.0), (50.0, 30.0), (150.0, 30.0));
        assert_eq!(range.h_min, 10.0);
        assert_eq!(range.h_max, 100.0);
        assert_eq!(range.s_min, 30.0);
        assert_eq!(range.s_max, 50.0);
        assert_eq!(range.v_min, 30.0);
        assert_eq!(range.v_max, 150.0);
    }

    #[test]
    fn detection_formatted_info() {
        let det = Detection {
            label: "Hive Cluster RED SCORING".to_string(),
            distance_mm: 1524.0,
            angle_degrees: 5.5,
            ..Default::default()
        };
        let info = det.formatted_info();
        assert!(info.contains("Hive Cluster RED SCORING"));
        assert!(info.contains("1524mm"));
        assert!(info.contains("6°")); // Rounded from 5.5
    }

    #[test]
    fn detection_new_creates_defaults() {
        let det = Detection::new("TestObject");
        assert_eq!(det.label, "TestObject");
        assert_eq!(det.distance_mm, 0.0);
        assert_eq!(det.angle_degrees, 0.0);
    }

    #[test]
    fn metadata_overlay_stores_detections() {
        let overlay = MetadataOverlay::new();
        let detections = vec![Detection::new("Object1"), Detection::new("Object2")];
        overlay.update_detections(detections.clone());
        let retrieved = overlay.get_detections();
        assert_eq!(retrieved.len(), 2);
        assert_eq!(retrieved[0].label, "Object1");
    }

    #[test]
    fn calibration_processor_default_bounds() {
        let proc = CalibrationProcessor::new();
        let (min, _max) = proc.hsv_range();
        assert_eq!(min.h_min, 0.0);
        assert_eq!(_max.h_max, 180.0);
    }

    #[test]
    fn calibration_processor_updates_thresholds() {
        let mut proc = CalibrationProcessor::new();
        proc.update_thresholds((14.0, 100.0), (100.0, 255.0), (100.0, 255.0));
        let (min, max) = proc.hsv_range();
        // The update_thresholds method sets both min and max to the same range
        assert_eq!(min.h_min, 14.0);
        assert_eq!(max.h_max, 100.0);
    }

    #[test]
    fn calibration_overlay_sets_text() {
        let overlay = CalibrationOverlay::new();
        overlay.set_text("Test line 1\nTest line 2");
        let text = overlay.get_text();
        assert!(text.contains("Test line 1"));
        assert!(text.contains("Test line 2"));
    }

    #[test]
    fn create_hsv_overlay_text_formats_correctly() {
        let text = create_hsv_overlay_text(14.0, 100.0, 100.0, 35.0, 255.0, 255.0);
        assert!(text.contains("HSV:"));
        assert!(text.contains("14-35"));
        assert!(text.contains("100-255"));
        assert!(text.contains("100-255"));
    }

    #[test]
    fn create_detection_overlay_text_includes_all_info() {
        let text = create_detection_overlay_text("Bee", 1524.0, 5.5, 320.0, 240.0);
        assert!(text.contains("Bee"));
        assert!(text.contains("1524mm"));
        assert!(text.contains("6°")); // Rounded
        assert!(text.contains("320,240"));
    }

    #[test]
    fn overlay_color_variants() {
        let colors = [
            OverlayColor::Yellow,
            OverlayColor::Cyan,
            OverlayColor::White,
        ];
        for color in colors {
            assert!(matches!(
                color,
                OverlayColor::Yellow | OverlayColor::Cyan | OverlayColor::White
            ));
        }
    }

    #[test]
    fn calibration_result_structure() {
        let result = CalibrationResult {
            contours: vec![Contour::new(10.0, 20.0, 100.0, 50.0)],
            frames_processed: 42,
            success: true,
        };
        assert_eq!(result.contours.len(), 1);
        assert_eq!(result.frames_processed, 42);
        assert!(result.success);
    }

    #[test]
    fn contour_new_creates_values() {
        let contour = Contour::new(100.0, 200.0, 50.0, 75.0);
        assert_eq!(contour.x, 100.0);
        assert_eq!(contour.y, 200.0);
        assert_eq!(contour.width, 50.0);
        assert_eq!(contour.height, 75.0);
    }

    #[test]
    fn metadata_overlay_active_check() {
        let _guard = DEBUG_MODE_TEST_LOCK.lock().unwrap();
        set_debug_mode(true);
        let overlay = MetadataOverlay::new();
        assert!(overlay.is_active());

        set_debug_mode(false);
        assert!(!overlay.is_active());

        // Reset
        set_debug_mode(true);
    }

    #[test]
    fn calibration_overlay_format_text() {
        let lines = &["Line 1", "Line 2", "Line 3"];
        let text = CalibrationOverlay::format_text(lines);
        assert!(text.contains("Line 1\nLine 2\nLine 3"));
    }

    #[test]
    fn rgb_primary_colors_match_opencv_hsv_ranges() {
        assert_eq!(rgb_to_hsv(255, 0, 0), (0, 255, 255));
        assert_eq!(rgb_to_hsv(0, 255, 0), (60, 255, 255));
        assert_eq!(rgb_to_hsv(0, 0, 255), (120, 255, 255));
        assert_eq!(rgb_to_hsv(255, 255, 0), (30, 255, 255));
        assert_eq!(rgb_to_hsv(255, 255, 255), (0, 0, 255));
        assert_eq!(rgb_to_hsv(0, 0, 0), (0, 0, 0));
    }

    #[test]
    fn calibration_thresholds_pixels_and_finds_external_bounds() {
        let _guard = DEBUG_MODE_TEST_LOCK.lock().unwrap();
        set_debug_mode(true);
        let mut processor = CalibrationProcessor::new();
        processor.update_thresholds((60.0, 60.0), (100.0, 255.0), (100.0, 255.0));
        let width = 7;
        let height = 5;
        let mut pixels = vec![0_u8; width * height * 3];
        for (x, y) in [(1, 1), (2, 1), (1, 2), (5, 1), (5, 3), (6, 4)] {
            let offset = (y * width + x) * 3;
            pixels[offset + 1] = 255;
        }

        let result = processor
            .process_frame(&pixels, width, height, width * 3, PixelFormat::Rgb)
            .unwrap();
        assert!(result.success);
        assert_eq!(result.frames_processed, 1);
        assert_eq!(processor.contour_count(), 3);
        assert_eq!(result.contours[0], Contour::new(1.0, 1.0, 2.0, 2.0));
        assert_eq!(result.contours[1], Contour::new(5.0, 1.0, 1.0, 1.0));
        assert_eq!(result.contours[2], Contour::new(5.0, 3.0, 2.0, 2.0));
    }

    #[test]
    fn calibration_accepts_rgba_rows_with_padding() {
        let _guard = DEBUG_MODE_TEST_LOCK.lock().unwrap();
        set_debug_mode(true);
        let mut processor = CalibrationProcessor::new();
        processor.update_thresholds((0.0, 0.0), (100.0, 255.0), (100.0, 255.0));
        let pixels = [255, 0, 0, 255, 0, 0, 255, 255, 99, 99];
        let result = processor
            .process_frame(&pixels, 2, 1, 10, PixelFormat::Rgba)
            .unwrap();
        assert_eq!(result.contours, vec![Contour::new(0.0, 0.0, 1.0, 1.0)]);
    }

    #[test]
    fn calibration_rejects_inconsistent_buffers() {
        let _guard = DEBUG_MODE_TEST_LOCK.lock().unwrap();
        set_debug_mode(true);
        let mut processor = CalibrationProcessor::new();
        assert_eq!(
            processor.process_frame(&[0; 5], 2, 1, 6, PixelFormat::Rgb),
            Err(CalibrationError::BufferTooSmall)
        );
        assert_eq!(
            processor.process_frame(&[0; 12], 2, 2, 5, PixelFormat::Rgb),
            Err(CalibrationError::StrideTooSmall)
        );
    }
}
