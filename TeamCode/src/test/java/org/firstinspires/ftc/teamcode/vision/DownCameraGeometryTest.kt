package org.firstinspires.ftc.teamcode.vision

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.tan

class DownCameraGeometryTest {
    private fun geometry(
        tilt: Double = 25.0,
        height: Double = 30.0,
        forward: Double = 0.0,
        left: Double = 0.0,
        yaw: Double = 0.0,
        roll: Double = 0.0,
    ) = DownCameraGeometry(
        focalLengthPx = 543.0,
        centerXPx = 320.0,
        centerYPx = 240.0,
        cameraHeightCm = height,
        cameraForwardCm = forward,
        cameraLeftCm = left,
        tiltFromVerticalDeg = tilt,
        yawDeg = yaw,
        rollDeg = roll,
    )

    @Test
    fun `central ray uses tilt from vertical and mount offset`() {
        val point = geometry(forward = 15.0, left = 2.0).groundPoint(320.0, 240.0)!!
        assertEquals(15.0 + 30.0 * tan(Math.toRadians(25.0)), point.forwardCm, 1e-9)
        assertEquals(2.0, point.leftCm, 1e-9)
        assertEquals(-3.946647337570405, point.bearingDeg, 1e-9)
    }

    @Test
    fun `image right is robot right and image bottom is nearer`() {
        val geometry = geometry()
        val center = geometry.groundPoint(320.0, 240.0)!!
        val right = geometry.groundPoint(400.0, 240.0)!!
        val bottom = geometry.groundPoint(320.0, 400.0)!!
        val top = geometry.groundPoint(320.0, 80.0)!!
        assertTrue(right.leftCm < center.leftCm)
        assertTrue(right.bearingDeg > 0.0)
        assertTrue(bottom.distanceCm < center.distanceCm)
        assertTrue(top.distanceCm > center.distanceCm)
    }

    @Test
    fun `projection round trips pixels with yaw and roll`() {
        val geometry = geometry(forward = 15.0, left = -3.0, yaw = 7.0, roll = -4.0)
        for ((x, y) in listOf(320.0 to 240.0, 400.0 to 300.0, 250.0 to 180.0)) {
            val point = geometry.groundPoint(x, y, targetHeightCm = 4.0)
            assertNotNull(point)
            val pixel = geometry.project(point!!.forwardCm, point.leftCm, targetHeightCm = 4.0)!!
            assertEquals(x, pixel.x, 1e-8)
            assertEquals(y, pixel.y, 1e-8)
        }
    }

    @Test
    fun `upside down mount flips both image axes`() {
        val geometry = geometry(roll = 180.0)
        val center = geometry.groundPoint(320.0, 240.0)!!
        val pixelRight = geometry.groundPoint(400.0, 240.0)!!
        val pixelBottom = geometry.groundPoint(320.0, 400.0)!!
        assertTrue(pixelRight.leftCm > center.leftCm)
        assertTrue(pixelBottom.distanceCm > center.distanceCm)
        val pixel = geometry.project(pixelBottom.forwardCm, pixelBottom.leftCm)!!
        assertEquals(320.0, pixel.x, 1e-9)
        assertEquals(400.0, pixel.y, 1e-9)
        val expectedNear = geometry.groundPoint(320.0, 0.0)!!.distanceCm
        assertEquals(expectedNear, geometry.nearBlindDistanceCm(480)!!, 1e-9)
    }

    @Test
    fun `near blind distance uses nearer image edge`() {
        val geometry = geometry(forward = 15.0)
        val expected = geometry.groundPoint(320.0, 479.0)!!.distanceCm
        assertEquals(expected, geometry.nearBlindDistanceCm(480)!!, 1e-9)
    }

    @Test
    fun `upward rays and impossible target heights are rejected`() {
        assertNull(geometry().groundPoint(320.0, -1000.0))
        assertNull(geometry(height = 10.0).groundPoint(320.0, 240.0, targetHeightCm = 12.0))
        assertNull(geometry().project(20.0, 0.0, targetHeightCm = 31.0))
    }
}
