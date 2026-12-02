package org.firstinspires.ftc.teamcode.vision

import kotlin.math.atan
import kotlin.math.hypot
import kotlin.math.sqrt
import kotlin.math.tan

object CameraOptics {
    /** Nominal pinhole focal length from the image diagonal and advertised diagonal FOV. */
    fun focalLengthFromDiagonalFov(imageWidthPx: Int, imageHeightPx: Int, diagonalFovDeg: Double): Double {
        require(imageWidthPx > 0 && imageHeightPx > 0 && diagonalFovDeg > 0.0 && diagonalFovDeg < 180.0)
        val diagonalPx = hypot(imageWidthPx.toDouble(), imageHeightPx.toDouble())
        return diagonalPx / (2.0 * tan(Math.toRadians(diagonalFovDeg) / 2.0))
    }

    fun horizontalFovFromDiagonal(diagonalFovDeg: Double, aspectRatio: Double): Double {
        require(aspectRatio > 0.0 && diagonalFovDeg > 0.0 && diagonalFovDeg < 180.0)
        val halfHorizontal = tan(Math.toRadians(diagonalFovDeg) / 2.0) * aspectRatio / sqrt(1.0 + aspectRatio * aspectRatio)
        return Math.toDegrees(2.0 * atan(halfHorizontal))
    }
}
