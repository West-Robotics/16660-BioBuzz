package org.firstinspires.ftc.teamcode

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.CRServo

@TeleOp(name = "Servo Test")
class ServoTest : LinearOpMode() {
    override fun runOpMode() {
        val servo = hardwareMap.get("loader") as CRServo

        waitForStart()
        while (opModeIsActive()) {
            if (gamepad1.x) {
                servo.power = 1.0
            } else if (gamepad1.y) {
                servo.power = -1.0
            } else {
                servo.power = 0.0
            }
        }
    }
}