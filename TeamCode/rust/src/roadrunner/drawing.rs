//! Hardware-independent dashboard drawing and telemetry values.

use std::collections::BTreeMap;

use super::geometry::Pose2d;

pub const ROBOT_RADIUS_IN: f64 = 9.0;

#[derive(Debug, Clone, PartialEq)]
pub enum CanvasCommand {
    SetStroke(String),
    SetStrokeWidth(f64),
    StrokePolyline {
        x_points: Vec<f64>,
        y_points: Vec<f64>,
    },
    StrokeCircle {
        x: f64,
        y: f64,
        radius: f64,
    },
    StrokeLine {
        x1: f64,
        y1: f64,
        x2: f64,
        y2: f64,
    },
    FillCircle {
        x: f64,
        y: f64,
        radius: f64,
    },
}

/// An ordered command list that a JNI adapter can replay on an FTC Dashboard
/// canvas. Keeping style commands preserves the original drawing semantics.
#[derive(Debug, Default, Clone, PartialEq)]
pub struct Canvas {
    pub commands: Vec<CanvasCommand>,
}

impl Canvas {
    pub fn set_stroke(&mut self, color: &str) {
        self.commands
            .push(CanvasCommand::SetStroke(color.to_owned()));
    }

    pub fn set_stroke_width(&mut self, width: f64) {
        self.commands.push(CanvasCommand::SetStrokeWidth(width));
    }

    pub fn stroke_polyline(&mut self, x_points: &[f64], y_points: &[f64]) {
        assert_eq!(
            x_points.len(),
            y_points.len(),
            "polyline coordinate count mismatch"
        );
        self.commands.push(CanvasCommand::StrokePolyline {
            x_points: x_points.to_vec(),
            y_points: y_points.to_vec(),
        });
    }

    pub fn stroke_circle(&mut self, x: f64, y: f64, radius: f64) {
        self.commands
            .push(CanvasCommand::StrokeCircle { x, y, radius });
    }

    pub fn stroke_line(&mut self, x1: f64, y1: f64, x2: f64, y2: f64) {
        self.commands
            .push(CanvasCommand::StrokeLine { x1, y1, x2, y2 });
    }

    pub fn fill_circle(&mut self, x: f64, y: f64, radius: f64) {
        self.commands
            .push(CanvasCommand::FillCircle { x, y, radius });
    }

    pub fn append(&mut self, other: &mut Self) {
        self.commands.append(&mut other.commands);
    }
}

/// Draws the same nine-inch robot circle and half-radius heading line as the
/// quickstart's `Drawing.drawRobot`.
pub fn draw_robot(canvas: &mut Canvas, pose: Pose2d) {
    canvas.set_stroke_width(1.0);
    canvas.stroke_circle(pose.position.x, pose.position.y, ROBOT_RADIUS_IN);

    let half_vector = pose.heading.vec() * (0.5 * ROBOT_RADIUS_IN);
    let p1 = pose.position + half_vector;
    let p2 = p1 + half_vector;
    canvas.stroke_line(p1.x, p1.y, p2.x, p2.y);
}

#[derive(Debug, Clone, PartialEq)]
pub enum TelemetryValue {
    Number(f64),
    Text(String),
    Boolean(bool),
}

#[derive(Debug, Default, Clone, PartialEq)]
pub struct TelemetryPacket {
    pub values: BTreeMap<String, TelemetryValue>,
    pub canvas: Canvas,
}

impl TelemetryPacket {
    pub fn put(&mut self, key: &str, value: f64) {
        self.values
            .insert(key.to_owned(), TelemetryValue::Number(value));
    }

    pub fn put_text(&mut self, key: &str, value: &str) {
        self.values
            .insert(key.to_owned(), TelemetryValue::Text(value.to_owned()));
    }

    pub fn put_bool(&mut self, key: &str, value: bool) {
        self.values
            .insert(key.to_owned(), TelemetryValue::Boolean(value));
    }

    pub fn append(&mut self, other: &mut Self) {
        self.values.append(&mut other.values);
        self.canvas.append(&mut other.canvas);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn robot_drawing_has_a_circle_and_a_half_to_full_radius_heading_line() {
        let mut canvas = Canvas::default();
        draw_robot(
            &mut canvas,
            Pose2d::new(10.0, 20.0, std::f64::consts::FRAC_PI_2),
        );
        assert_eq!(canvas.commands[0], CanvasCommand::SetStrokeWidth(1.0));
        assert_eq!(
            canvas.commands[1],
            CanvasCommand::StrokeCircle {
                x: 10.0,
                y: 20.0,
                radius: 9.0,
            }
        );
        let CanvasCommand::StrokeLine { x1, y1, x2, y2 } = canvas.commands[2] else {
            panic!("expected heading line");
        };
        assert!((x1 - 10.0).abs() < 1e-9);
        assert!((y1 - 24.5).abs() < 1e-9);
        assert!((x2 - 10.0).abs() < 1e-9);
        assert!((y2 - 29.0).abs() < 1e-9);
    }
}
