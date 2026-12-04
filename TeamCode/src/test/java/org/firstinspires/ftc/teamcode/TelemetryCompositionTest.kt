package org.firstinspires.ftc.teamcode

import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.robocol.TelemetryMessage
import org.firstinspires.ftc.robotcore.internal.opmode.TelemetryImpl
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.UnknownFormatConversionException

class TelemetryCompositionTest {
    private class ExposedTelemetry(opMode: OpMode) : TelemetryImpl(opMode) {
        fun composedLines(): List<String> {
            val message = TelemetryMessage()
            saveToTransmitter(true, message)
            return message.dataStrings.values.toList()
        }
    }

    private fun telemetry() = ExposedTelemetry(
        object : OpMode() {
            override fun init() {}
            override fun loop() {}
        },
    )

    @Test
    fun `raw String value reproduces the original second-format crash`() {
        val telemetry = telemetry()
        telemetry.addData("CPU / heap MB", "50% | J 12 N 7.0")
        assertThrows(UnknownFormatConversionException::class.java) {
            telemetry.composedLines()
        }
    }

    @Test
    fun `addText composes the same percent-formatted value without throwing`() {
        val telemetry = telemetry()
        val value = "50% | J 12 N 7.0"
        telemetry.addText("CPU / heap MB", value)
        val lines = telemetry.composedLines()
        assertTrue(lines.any { it.contains(value) })
    }

    @Test
    fun `addFormatted preserves intentional native formatting during composition`() {
        val telemetry = telemetry()
        telemetry.addFormatted("distance", "%.0f cm", 12.0)
        assertTrue(telemetry.composedLines().any { it.contains("12 cm") })
    }
}
