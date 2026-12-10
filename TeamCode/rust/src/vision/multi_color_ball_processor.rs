use std::collections::HashSet;
use std::time::Instant;

use crate::globals::HsvBand;

use super::RgbImageView;

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct BlobBox {
    pub center_x: f64,
    pub center_y: f64,
    pub width: f64,
    pub height: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ColorBlob {
    pub label: String,
    pub width_mm: f64,
    pub is_ball: bool,
    pub is_robot: bool,
    pub contour_area: f64,
    pub box_: BlobBox,
    pub contour_pixels: Vec<f64>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ColorBlobSource {
    pub label: String,
    pub width_mm: f64,
    pub is_ball: bool,
    pub is_robot: bool,
    pub min_area_px: f64,
    pub bands: Vec<HsvBand>,
}

impl ColorBlobSource {
    pub fn new(
        label: impl Into<String>,
        width_mm: f64,
        is_ball: bool,
        is_robot: bool,
        min_area_px: f64,
        bands: Vec<HsvBand>,
    ) -> Self {
        Self {
            label: label.into(),
            width_mm,
            is_ball,
            is_robot,
            min_area_px,
            bands,
        }
    }
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct ColorBlobFrame {
    pub capture_time_nanos: i64,
    pub blobs: Vec<ColorBlob>,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct BlobProcessingBreakdown {
    pub hsv_conversion_ms: f64,
    pub source_ms: Vec<(String, f64)>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BlobOverlayColor {
    Yellow,
    Cyan,
    Red,
    Green,
}

impl ColorBlob {
    pub fn overlay_color(&self) -> Option<BlobOverlayColor> {
        if self.is_robot {
            return None;
        }
        Some(match self.label.as_str() {
            "Pollen" => BlobOverlayColor::Yellow,
            "Nectar Blue" => BlobOverlayColor::Cyan,
            "Nectar Red" => BlobOverlayColor::Red,
            _ => BlobOverlayColor::Green,
        })
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ProcessorClosed;

impl std::fmt::Display for ProcessorClosed {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter.write_str("color blob processor is closed")
    }
}

impl std::error::Error for ProcessorClosed {}

#[derive(Debug, Clone)]
pub struct MultiColorBallProcessor {
    sources: Vec<ColorBlobSource>,
    snapshot: ColorBlobFrame,
    processing_ms_ema: f64,
    capture_contours: bool,
    breakdown: BlobProcessingBreakdown,
    closed: bool,
}

impl MultiColorBallProcessor {
    pub fn new(sources: Vec<ColorBlobSource>) -> Self {
        Self {
            sources,
            snapshot: ColorBlobFrame::default(),
            processing_ms_ema: 0.0,
            capture_contours: true,
            breakdown: BlobProcessingBreakdown::default(),
            closed: false,
        }
    }

    pub fn snapshot(&self) -> &ColorBlobFrame {
        &self.snapshot
    }

    pub fn processing_ms(&self) -> f64 {
        self.processing_ms_ema
    }

    pub fn processing_breakdown(&self) -> &BlobProcessingBreakdown {
        &self.breakdown
    }

    pub fn set_contour_overlay_enabled(&mut self, enabled: bool) {
        self.capture_contours = enabled;
    }

    pub fn close(&mut self) {
        self.closed = true;
    }

    pub fn process_frame(
        &mut self,
        frame: RgbImageView<'_>,
        capture_time_nanos: i64,
    ) -> Result<(), ProcessorClosed> {
        if self.closed {
            return Err(ProcessorClosed);
        }
        let started = Instant::now();
        let mut hsv = vec![[0_u8; 3]; frame.width * frame.height];
        for y in 0..frame.height {
            for x in 0..frame.width {
                let offset = y * frame.stride + x * 3;
                hsv[y * frame.width + x] = rgb_to_hsv(
                    frame.data[offset],
                    frame.data[offset + 1],
                    frame.data[offset + 2],
                );
            }
        }
        let conversion_ms = started.elapsed().as_secs_f64() * 1_000.0;
        let mut output = Vec::new();
        let mut source_timings = Vec::with_capacity(self.sources.len());
        let mut mask = vec![0_u8; frame.width * frame.height];

        for source in &self.sources {
            let source_started = Instant::now();
            for (index, pixel) in hsv.iter().enumerate() {
                mask[index] = u8::from(source.bands.iter().any(|band| hsv_in_band(*pixel, *band)));
            }
            let mut source_output = Vec::new();
            for contour in external_contours(&mask, frame.width, frame.height) {
                let area = contour_area(&contour);
                if area < source.min_area_px {
                    continue;
                }
                let box_ = min_area_rect(&contour);
                let contour_pixels = if self.capture_contours {
                    let mut pixels = Vec::with_capacity(contour.len() * 2);
                    for point in contour {
                        pixels.push(point.x);
                        pixels.push(point.y);
                    }
                    pixels
                } else {
                    Vec::new()
                };
                source_output.push(ColorBlob {
                    label: source.label.clone(),
                    width_mm: source.width_mm,
                    is_ball: source.is_ball,
                    is_robot: source.is_robot,
                    contour_area: area,
                    box_,
                    contour_pixels,
                });
            }
            source_output.sort_by(|left, right| right.contour_area.total_cmp(&left.contour_area));
            output.extend(source_output);
            source_timings.push((
                source.label.clone(),
                source_started.elapsed().as_secs_f64() * 1_000.0,
            ));
        }

        self.snapshot = ColorBlobFrame {
            capture_time_nanos,
            blobs: output,
        };
        self.breakdown = BlobProcessingBreakdown {
            hsv_conversion_ms: conversion_ms,
            source_ms: source_timings,
        };
        let elapsed_ms = started.elapsed().as_secs_f64() * 1_000.0;
        self.processing_ms_ema = if self.processing_ms_ema == 0.0 {
            elapsed_ms
        } else {
            0.9 * self.processing_ms_ema + 0.1 * elapsed_ms
        };
        Ok(())
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
struct Point {
    x: f64,
    y: f64,
}

const NEIGHBORS: [(isize, isize); 8] = [
    (1, 0),
    (1, 1),
    (0, 1),
    (-1, 1),
    (-1, 0),
    (-1, -1),
    (0, -1),
    (1, -1),
];

fn external_contours(mask: &[u8], width: usize, height: usize) -> Vec<Vec<Point>> {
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
            while let Some(index) = stack.pop() {
                let x = index % width;
                let y = index / width;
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
            let contour = trace_contour(mask, width, height, start);
            contours.push(chain_approx_simple(&contour));
        }
    }
    contours
}

fn trace_contour(mask: &[u8], width: usize, height: usize, start: usize) -> Vec<Point> {
    let mut contour = vec![image_point(start, width)];
    let mut current = start;
    let mut back_direction = 4_usize;
    let mut first = None;
    let mut states = HashSet::new();

    loop {
        if !states.insert((current, back_direction)) {
            break;
        }
        let Some((next, next_direction)) =
            next_boundary_pixel(mask, width, height, current, back_direction)
        else {
            break;
        };
        if current == start && first == Some(next) {
            break;
        }
        first.get_or_insert(next);
        if next != start {
            contour.push(image_point(next, width));
        }
        current = next;
        back_direction = (next_direction + NEIGHBORS.len() - 1) % NEIGHBORS.len();
    }
    contour
}

fn next_boundary_pixel(
    mask: &[u8],
    width: usize,
    height: usize,
    current: usize,
    back_direction: usize,
) -> Option<(usize, usize)> {
    let x = current % width;
    let y = current / width;
    for step in 1..=NEIGHBORS.len() {
        let direction = (back_direction + step) % NEIGHBORS.len();
        let (dx, dy) = NEIGHBORS[direction];
        let Some(neighbor_x) = x.checked_add_signed(dx) else {
            continue;
        };
        let Some(neighbor_y) = y.checked_add_signed(dy) else {
            continue;
        };
        if neighbor_x >= width || neighbor_y >= height {
            continue;
        }
        let neighbor = neighbor_y * width + neighbor_x;
        if mask[neighbor] != 0 {
            return Some((neighbor, direction));
        }
    }
    None
}

fn image_point(index: usize, width: usize) -> Point {
    Point {
        x: (index % width) as f64,
        y: (index / width) as f64,
    }
}

fn chain_approx_simple(contour: &[Point]) -> Vec<Point> {
    if contour.len() <= 2 {
        return contour.to_vec();
    }
    let mut compressed = Vec::new();
    let mut incoming = direction(contour[contour.len() - 1], contour[0]);
    for index in 0..contour.len() {
        let outgoing = direction(contour[index], contour[(index + 1) % contour.len()]);
        if incoming != outgoing {
            compressed.push(contour[index]);
        }
        incoming = outgoing;
    }
    compressed
}

fn direction(from: Point, to: Point) -> (i8, i8) {
    (
        i8::from(to.x > from.x) - i8::from(to.x < from.x),
        i8::from(to.y > from.y) - i8::from(to.y < from.y),
    )
}

fn contour_area(contour: &[Point]) -> f64 {
    if contour.len() < 3 {
        return 0.0;
    }
    let mut twice_area = 0.0;
    for index in 0..contour.len() {
        let current = contour[index];
        let next = contour[(index + 1) % contour.len()];
        twice_area += current.x * next.y - next.x * current.y;
    }
    twice_area.abs() * 0.5
}

fn min_area_rect(contour: &[Point]) -> BlobBox {
    let hull = convex_hull(contour);
    match hull.len() {
        0 => return BlobBox::default(),
        1 => {
            return BlobBox {
                center_x: hull[0].x,
                center_y: hull[0].y,
                width: 0.0,
                height: 0.0,
            };
        }
        2 => {
            let dx = hull[1].x - hull[0].x;
            let dy = hull[1].y - hull[0].y;
            return BlobBox {
                center_x: (hull[0].x + hull[1].x) * 0.5,
                center_y: (hull[0].y + hull[1].y) * 0.5,
                width: dx.hypot(dy),
                height: 0.0,
            };
        }
        _ => {}
    }

    let mut best: Option<(f64, BlobBox)> = None;
    for index in 0..hull.len() {
        let from = hull[index];
        let to = hull[(index + 1) % hull.len()];
        let dx = to.x - from.x;
        let dy = to.y - from.y;
        let length = dx.hypot(dy);
        if length == 0.0 {
            continue;
        }
        let ux = dx / length;
        let uy = dy / length;
        let vx = -uy;
        let vy = ux;
        let mut min_u = f64::INFINITY;
        let mut max_u = f64::NEG_INFINITY;
        let mut min_v = f64::INFINITY;
        let mut max_v = f64::NEG_INFINITY;
        for point in &hull {
            let u = point.x * ux + point.y * uy;
            let v = point.x * vx + point.y * vy;
            min_u = min_u.min(u);
            max_u = max_u.max(u);
            min_v = min_v.min(v);
            max_v = max_v.max(v);
        }
        let width = max_u - min_u;
        let height = max_v - min_v;
        let area = width * height;
        let center_u = (min_u + max_u) * 0.5;
        let center_v = (min_v + max_v) * 0.5;
        let candidate = BlobBox {
            center_x: center_u * ux + center_v * vx,
            center_y: center_u * uy + center_v * vy,
            width,
            height,
        };
        if best.as_ref().is_none_or(|(best_area, _)| area < *best_area) {
            best = Some((area, candidate));
        }
    }
    best.map_or_else(BlobBox::default, |(_, rectangle)| rectangle)
}

fn convex_hull(points: &[Point]) -> Vec<Point> {
    let mut points = points.to_vec();
    points.sort_by(|left, right| {
        left.x
            .total_cmp(&right.x)
            .then_with(|| left.y.total_cmp(&right.y))
    });
    points.dedup_by(|left, right| left.x == right.x && left.y == right.y);
    if points.len() <= 2 {
        return points;
    }
    let mut lower = Vec::new();
    for point in &points {
        while lower.len() >= 2
            && cross(lower[lower.len() - 2], lower[lower.len() - 1], *point) <= 0.0
        {
            lower.pop();
        }
        lower.push(*point);
    }
    let mut upper = Vec::new();
    for point in points.iter().rev() {
        while upper.len() >= 2
            && cross(upper[upper.len() - 2], upper[upper.len() - 1], *point) <= 0.0
        {
            upper.pop();
        }
        upper.push(*point);
    }
    lower.pop();
    upper.pop();
    lower.extend(upper);
    lower
}

fn cross(origin: Point, left: Point, right: Point) -> f64 {
    (left.x - origin.x) * (right.y - origin.y) - (left.y - origin.y) * (right.x - origin.x)
}

fn rgb_to_hsv(r: u8, g: u8, b: u8) -> [u8; 3] {
    let maximum = r.max(g).max(b);
    let minimum = r.min(g).min(b);
    let delta = maximum - minimum;
    if delta == 0 {
        return [0, 0, maximum];
    }
    let rf = f64::from(r);
    let gf = f64::from(g);
    let bf = f64::from(b);
    let delta_f = f64::from(delta);
    let hue = if maximum == r {
        30.0 * ((gf - bf) / delta_f).rem_euclid(6.0)
    } else if maximum == g {
        30.0 * ((bf - rf) / delta_f + 2.0)
    } else {
        30.0 * ((rf - gf) / delta_f + 4.0)
    };
    [
        hue.round().clamp(0.0, 179.0) as u8,
        (255.0 * delta_f / f64::from(maximum))
            .round()
            .clamp(0.0, 255.0) as u8,
        maximum,
    ]
}

fn hsv_in_band(pixel: [u8; 3], band: HsvBand) -> bool {
    (0..3).all(|channel| {
        f64::from(pixel[channel]) >= band.min.0[channel]
            && f64::from(pixel[channel]) <= band.max.0[channel]
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::globals::Scalar;

    fn green_source(min_area_px: f64) -> ColorBlobSource {
        ColorBlobSource::new(
            "Flower",
            100.0,
            false,
            false,
            min_area_px,
            vec![HsvBand::new(
                Scalar::new(60.0, 255.0, 255.0),
                Scalar::new(60.0, 255.0, 255.0),
            )],
        )
    }

    #[test]
    fn external_contours_compress_rectangles_and_compute_geometry() {
        let width = 6;
        let height = 6;
        let mut mask = vec![0_u8; width * height];
        for y in 1..=3 {
            for x in 2..=4 {
                mask[y * width + x] = 1;
            }
        }
        let contours = external_contours(&mask, width, height);
        assert_eq!(contours.len(), 1);
        assert_eq!(contour_area(&contours[0]), 4.0);
        assert!(contours[0].len() <= 8);
        let rectangle = min_area_rect(&contours[0]);
        assert!((rectangle.center_x - 3.0).abs() < 1e-9);
        assert!((rectangle.center_y - 2.0).abs() < 1e-9);
        assert!((rectangle.width - 2.0).abs() < 1e-9);
        assert!((rectangle.height - 2.0).abs() < 1e-9);
    }

    #[test]
    fn singleton_and_diagonal_components_have_zero_polygon_area() {
        let mask = [1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
        let contours = external_contours(&mask, 4, 4);
        assert_eq!(contours.len(), 2);
        assert!(contours.iter().all(|contour| contour_area(contour) == 0.0));
        let diagonal = min_area_rect(&contours[1]);
        assert!((diagonal.width.max(diagonal.height) - 2_f64.sqrt()).abs() < 1e-9);
    }

    #[test]
    fn processor_filters_sorts_and_preserves_capture_time() {
        let mut processor = MultiColorBallProcessor::new(vec![green_source(0.5)]);
        let mut pixels = vec![0_u8; 7 * 5 * 3];
        for (x, y) in [(1, 1), (2, 1), (1, 2), (2, 2), (5, 4)] {
            let offset = (y * 7 + x) * 3;
            pixels[offset + 1] = 255;
        }
        let frame = RgbImageView::new(&pixels, 7, 5, 21).unwrap();
        processor.process_frame(frame, 123_456).unwrap();
        assert_eq!(processor.snapshot().capture_time_nanos, 123_456);
        assert_eq!(processor.snapshot().blobs.len(), 1);
        let blob = &processor.snapshot().blobs[0];
        assert_eq!(blob.label, "Flower");
        assert_eq!(blob.contour_area, 1.0);
        assert_eq!(blob.box_.width, 1.0);
        assert!(!blob.contour_pixels.is_empty());
        assert_eq!(blob.overlay_color(), Some(BlobOverlayColor::Green));
    }

    #[test]
    fn overlay_capture_can_be_disabled_and_close_is_terminal() {
        let mut processor = MultiColorBallProcessor::new(vec![green_source(0.0)]);
        processor.set_contour_overlay_enabled(false);
        let mut pixels = vec![0_u8; 3 * 3 * 3];
        pixels[(3 + 1) * 3 + 1] = 255;
        let frame = RgbImageView::new(&pixels, 3, 3, 9).unwrap();
        processor.process_frame(frame, 1).unwrap();
        assert!(processor.snapshot().blobs[0].contour_pixels.is_empty());
        processor.close();
        processor.close();
        assert_eq!(processor.process_frame(frame, 2), Err(ProcessorClosed));
    }

    #[test]
    fn primary_hsv_values_and_multiple_bands_match_opencv_conventions() {
        assert_eq!(rgb_to_hsv(255, 0, 0), [0, 255, 255]);
        assert_eq!(rgb_to_hsv(0, 255, 0), [60, 255, 255]);
        assert_eq!(rgb_to_hsv(0, 0, 255), [120, 255, 255]);
        let low = HsvBand::new(
            Scalar::new(0.0, 100.0, 100.0),
            Scalar::new(5.0, 255.0, 255.0),
        );
        let high = HsvBand::new(
            Scalar::new(175.0, 100.0, 100.0),
            Scalar::new(180.0, 255.0, 255.0),
        );
        assert!(hsv_in_band([0, 200, 200], low));
        assert!(hsv_in_band([179, 200, 200], high));
        assert!(!hsv_in_band([60, 200, 200], low));
    }
}
