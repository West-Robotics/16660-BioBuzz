package org.firstinspires.ftc.teamcode

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.sin

class RollingDecelerationCalibratorTest {
    private fun roll(
        calibrator: RollingDecelerationCalibrator,
        deceleration: Double,
        curved: Boolean = false,
        durationSec: Double = 1.2,
    ): RollingDecelerationCalibrator.Result? {
        calibrator.start()
        val dt = 0.05
        var speed = 120.0
        var forward = 0.0
        val steps = (durationSec / dt).toInt()
        for (index in 0..steps) {
            val observation = RollingBallObservation(
                label = "Pollen",
                forwardCm = forward,
                leftCm = if (curved) 20.0 * sin(index * 0.8) else 0.0,
                captureTimeNanos = 1_000_000_000L + (index * dt * 1e9).toLong(),
            )
            calibrator.update(listOf(observation), observation.captureTimeNanos)
            val nextSpeed = (speed - deceleration * dt).coerceAtLeast(0.0)
            forward += (speed + nextSpeed) / 2.0 * dt
            speed = nextSpeed
        }
        return calibrator.stop()
    }

    @Test
    fun `constant deceleration is recovered from the complete path`() {
        val result = roll(RollingDecelerationCalibrator(), deceleration = 40.0)
        assertNotNull(result)
        assertEquals(40.0, result!!.decelerationCmPerSec2, 0.2)
        assertTrue(result.fitR2 > 0.999)
        assertTrue(result.distanceCm > 100.0)
    }

    @Test
    fun `curved contact path is rejected`() {
        assertNull(roll(RollingDecelerationCalibrator(), deceleration = 40.0, curved = true))
    }

    @Test
    fun `short observation is rejected`() {
        assertNull(roll(RollingDecelerationCalibrator(), deceleration = 100.0, durationSec = 0.1))
    }

    @Test
    fun `valid repeated runs report median deceleration`() {
        val calibrator = RollingDecelerationCalibrator()
        assertNotNull(roll(calibrator, deceleration = 30.0))
        assertNotNull(roll(calibrator, deceleration = 50.0))
        assertEquals(2, calibrator.validRunCount)
        assertEquals(40.0, calibrator.medianDeceleration()!!, 0.3)
    }
}
