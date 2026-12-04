package org.firstinspires.ftc.teamcode.vision

import org.firstinspires.ftc.vision.VisionPortal
import org.junit.Assert.assertEquals
import org.junit.Test
import kotlin.math.atan
import kotlin.math.hypot
import kotlin.math.tan

class CameraOpticsTest {
    @Test
    fun `official diagonal specification derives nominal 640x480 intrinsics`() {
        val focal = CameraOptics.focalLengthFromDiagonalFov(640, 480, 55.0)
        assertEquals(768.39, focal, 0.01)
        assertEquals(45.22, CameraOptics.horizontalFovFromDiagonal(55.0, 4.0 / 3.0), 0.01)
        val diagonalFromFocal = 2.0 * atan(hypot(640.0, 480.0) / (2.0 * focal))
        assertEquals(Math.toRadians(55.0), diagonalFromFocal, 1e-9)
    }

    @Test
    fun `horizontal field of view matches focal length`() {
        val focal = CameraOptics.focalLengthFromDiagonalFov(640, 480, 55.0)
        val horizontal = CameraOptics.horizontalFovFromDiagonal(55.0, 4.0 / 3.0)
        assertEquals(horizontal, Math.toDegrees(2.0 * atan(320.0 / focal)), 1e-9)
        assertEquals(55.0, Math.toDegrees(2.0 * atan(tan(Math.toRadians(horizontal) / 2.0) * 5.0 / 4.0)), 1e-9)
    }

    @Test
    fun `camera transport explicitly avoids uncompressed default`() {
        assertEquals(VisionPortal.StreamFormat.MJPEG, VisionTuning.CAMERA_STREAM_FORMAT)
    }

    @Test
    fun `configured mounts match the physical robot`() {
        assertEquals(180.0, VisionConfig.FRONT_CAMERA.extrinsics.rollDeg, 0.0)
        assertEquals(-65.0, VisionConfig.FRONT_CAMERA.extrinsics.pitchDeg, 1e-9)
        assertEquals(0.0, VisionConfig.UP_CAMERA.extrinsics.pitchDeg, 0.0)
        assertEquals(0.0, VisionConfig.UP_CAMERA.extrinsics.rollDeg, 0.0)
        assertEquals(
            VisionConfig.FRONT_CAMERA.intrinsics.focalLengthPx * 800.0 / 640.0,
            VisionConfig.UP_CAMERA.intrinsics.focalLengthPx,
            1e-9,
        )
    }
}
