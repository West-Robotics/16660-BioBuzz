package org.firstinspires.ftc.teamcode

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorSimple
import kotlin.math.abs

/**
 * ============ DRIVE BACKUP — the OpMode you run when nothing else works ============
 *
 * Touches FOUR MOTORS AND ONE GAMEPAD. Nothing else. No camera, no IMU, no
 * odometry, no Road Runner, no flywheel, no intake, no loader, no native
 * library. If the vision stack, the localization stack, the robot config or
 * the Rust toolchain is broken, this still drives.
 *
 * It reuses [DriveConfig.mix] and the [DriveConfig] polarity flags — the same
 * proven table the main TeleOp and Road Runner both read — so the robot drives
 * the SAME WAY here as it does in "BioBuzz TeleOp". Do not inline a private
 * copy of the mixing matrix; that is exactly how the two paths drifted apart
 * before (see the DriveConfig docs).
 *
 * MISSING HARDWARE IS NOT AN ERROR. Every motor is looked up with tryGet, so a
 * misnamed or absent wheel leaves that corner dead and prints "MISSING" on the
 * Driver Station instead of throwing. A backup that crashes on a bad config is
 * not a backup.
 *
 * Controls:
 *   left stick    drive + strafe
 *   right stick X turn
 *   right bumper  slow mode (40% power)
 */
@TeleOp(name = "BioBuzz Drive Backup", group = "TeleOp")
class BioBuzzDriveBackup : LinearOpMode() {

    override fun runOpMode() {
        val names = listOf(
            DrivetrainFrontLeft, DrivetrainFrontRight, DrivetrainBackLeft, DrivetrainBackRight,
        )
        // mix() returns FL, FR, BL, BR in that order — keep these lists in step.
        val reversed = listOf(
            DriveConfig.FL_REVERSED, DriveConfig.FR_REVERSED, DriveConfig.BL_REVERSED, DriveConfig.BR_REVERSED,
        )
        val motors = names.indices.map { acquire(names[it], reversed[it]) }

        telemetry.addLine("BioBuzz Drive Backup")
        telemetry.addLine("${motors.count { it != null }}/4 drive motors found")
        names.indices.filter { motors[it] == null }.forEach {
            telemetry.addLine("MISSING: ${names[it]}")
        }
        telemetry.update()

        waitForStart()

        while (opModeIsActive()) {
            // Same sign conventions the main TeleOp uses: +forward, +strafe = right,
            // +turn = clockwise.
            val forward = deadzone(-gamepad1.left_stick_y.toDouble())
            val strafe = deadzone(gamepad1.left_stick_x.toDouble())
            val turn = deadzone(gamepad1.right_stick_x.toDouble())

            val scale = if (gamepad1.right_bumper) SLOW_SCALE else 1.0
            val wheels = DriveConfig.mix(forward, strafe, turn)

            motors.forEachIndexed { i, motor -> setPower(motor, wheels[i] * scale) }

            telemetry.addText("FL FR BL BR", wheels.joinToString(" ") { "%+.2f".fmt(it * scale) })
            telemetry.addText("speed", if (scale < 1.0) "SLOW" else "full")
            telemetry.update()
        }

        motors.forEach { setPower(it, 0.0) }
    }

    private fun acquire(name: String, reversed: Boolean): DcMotor? = try {
        hardwareMap.tryGet(DcMotor::class.java, name)?.apply {
            direction = if (reversed) DcMotorSimple.Direction.REVERSE else DcMotorSimple.Direction.FORWARD
            zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE
            mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
            power = 0.0
        }
    } catch (_: Exception) {
        null
    }

    private fun setPower(motor: DcMotor?, power: Double) {
        val m = motor ?: return
        try {
            m.power = power.coerceIn(-1.0, 1.0)
        } catch (_: Exception) {
            // A motor that fails mid-match must never take down the drivetrain.
        }
    }

    private fun deadzone(value: Double): Double =
        if (abs(value) < TELEOP_INPUT_DEADZONE) 0.0 else value

    private companion object {
        const val SLOW_SCALE = 0.4
    }
}
