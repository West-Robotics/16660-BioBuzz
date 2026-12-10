use crate::globals::FLYWHEEL_MOTOR_MAX_RPM;

pub const WHEEL_TEST_POWER: f64 = 0.4;
pub const DIRECTION_CHECK_DISTANCE_CM: f64 = 50.0;
pub const DIRECTION_CHECK_POWER: f64 = 0.25;
pub const DIRECTION_CHECK_SETTLE_MS: u64 = 3_000;

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct DirectionButtons {
    pub a: bool,
    pub b: bool,
    pub x: bool,
    pub y: bool,
    pub dpad_up: bool,
    pub dpad_down: bool,
    pub back: bool,
}

pub fn wheel_direction_powers(buttons: DirectionButtons) -> [f64; 4] {
    if buttons.dpad_up {
        return [WHEEL_TEST_POWER; 4];
    }
    [
        if buttons.a { WHEEL_TEST_POWER } else { 0.0 },
        if buttons.b { WHEEL_TEST_POWER } else { 0.0 },
        if buttons.x { WHEEL_TEST_POWER } else { 0.0 },
        if buttons.y { WHEEL_TEST_POWER } else { 0.0 },
    ]
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlywheelTestMode {
    Left,
    Right,
    Both,
    Stop,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FlywheelTestOutput {
    pub mode: FlywheelTestMode,
    pub target_rpm: f64,
    pub reset_stall: bool,
}

#[derive(Debug, Clone)]
pub struct FlywheelDirectionTest {
    test_rpm: f64,
    last_stall_reset: bool,
}

impl FlywheelDirectionTest {
    pub fn new() -> Self {
        Self {
            test_rpm: 2_000.0,
            last_stall_reset: false,
        }
    }

    pub fn update(&mut self, buttons: DirectionButtons) -> FlywheelTestOutput {
        let reset_stall = buttons.back && !self.last_stall_reset;
        self.last_stall_reset = buttons.back;
        if buttons.dpad_up {
            self.test_rpm = FLYWHEEL_MOTOR_MAX_RPM;
        }
        if buttons.dpad_down {
            self.test_rpm = 2_000.0;
        }
        let target_rpm = if buttons.y { 0.0 } else { self.test_rpm };
        let mode = if buttons.a {
            FlywheelTestMode::Left
        } else if buttons.b {
            FlywheelTestMode::Right
        } else if buttons.x {
            FlywheelTestMode::Both
        } else {
            FlywheelTestMode::Stop
        };
        FlywheelTestOutput {
            mode,
            target_rpm,
            reset_stall,
        }
    }
}

impl Default for FlywheelDirectionTest {
    fn default() -> Self {
        Self::new()
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum DriveDirectionCommand {
    Forward {
        distance_cm: f64,
        power: f64,
        settle_ms: u64,
    },
    Backward {
        distance_cm: f64,
        power: f64,
        settle_ms: u64,
    },
}

#[derive(Debug, Clone, Default)]
pub struct DriveDirectionCheck {
    last_a: bool,
    last_b: bool,
}

impl DriveDirectionCheck {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn update(&mut self, buttons: DirectionButtons) -> Vec<DriveDirectionCommand> {
        let mut commands = Vec::with_capacity(2);
        if buttons.a && !self.last_a {
            commands.push(DriveDirectionCommand::Forward {
                distance_cm: DIRECTION_CHECK_DISTANCE_CM,
                power: DIRECTION_CHECK_POWER,
                settle_ms: DIRECTION_CHECK_SETTLE_MS,
            });
        }
        if buttons.b && !self.last_b {
            commands.push(DriveDirectionCommand::Backward {
                distance_cm: DIRECTION_CHECK_DISTANCE_CM,
                power: DIRECTION_CHECK_POWER,
                settle_ms: DIRECTION_CHECK_SETTLE_MS,
            });
        }
        self.last_a = buttons.a;
        self.last_b = buttons.b;
        commands
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wheel_buttons_map_to_fl_fr_bl_br_and_dpad_overrides() {
        assert_eq!(
            wheel_direction_powers(DirectionButtons {
                a: true,
                ..Default::default()
            }),
            [0.4, 0.0, 0.0, 0.0]
        );
        assert_eq!(
            wheel_direction_powers(DirectionButtons {
                b: true,
                ..Default::default()
            }),
            [0.0, 0.4, 0.0, 0.0]
        );
        assert_eq!(
            wheel_direction_powers(DirectionButtons {
                x: true,
                ..Default::default()
            }),
            [0.0, 0.0, 0.4, 0.0]
        );
        assert_eq!(
            wheel_direction_powers(DirectionButtons {
                y: true,
                ..Default::default()
            }),
            [0.0, 0.0, 0.0, 0.4]
        );
        assert_eq!(
            wheel_direction_powers(DirectionButtons {
                a: true,
                dpad_up: true,
                ..Default::default()
            }),
            [0.4; 4]
        );
    }

    #[test]
    fn flywheel_preserves_priority_rpm_selection_and_reset_edges() {
        let mut test = FlywheelDirectionTest::new();
        let output = test.update(DirectionButtons {
            a: true,
            b: true,
            x: true,
            back: true,
            dpad_up: true,
            ..Default::default()
        });
        assert_eq!(output.mode, FlywheelTestMode::Left);
        assert_eq!(output.target_rpm, FLYWHEEL_MOTOR_MAX_RPM);
        assert!(output.reset_stall);
        assert!(
            !test
                .update(DirectionButtons {
                    back: true,
                    ..Default::default()
                })
                .reset_stall
        );

        let output = test.update(DirectionButtons {
            x: true,
            y: true,
            dpad_down: true,
            ..Default::default()
        });
        assert_eq!(output.mode, FlywheelTestMode::Both);
        assert_eq!(output.target_rpm, 0.0);
        assert_eq!(test.test_rpm, 2_000.0);
    }

    #[test]
    fn drive_distance_commands_are_edge_triggered_in_a_then_b_order() {
        let mut check = DriveDirectionCheck::new();
        let buttons = DirectionButtons {
            a: true,
            b: true,
            ..Default::default()
        };
        let commands = check.update(buttons);
        assert_eq!(commands.len(), 2);
        assert!(matches!(
            commands[0],
            DriveDirectionCommand::Forward {
                distance_cm: 50.0,
                power: 0.25,
                settle_ms: 3_000
            }
        ));
        assert!(matches!(
            commands[1],
            DriveDirectionCommand::Backward { .. }
        ));
        assert!(check.update(buttons).is_empty());
        assert!(check.update(DirectionButtons::default()).is_empty());
        assert_eq!(check.update(buttons).len(), 2);
    }
}
