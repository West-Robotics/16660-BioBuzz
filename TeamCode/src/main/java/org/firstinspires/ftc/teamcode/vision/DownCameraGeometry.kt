package org.firstinspires.ftc.teamcode.vision

import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin

/** A floor-plane point in the robot frame: +forward, +left. */
data class RobotGroundPoint(val forwardCm: Double, val leftCm: Double) {
    val distanceCm: Double get() = hypot(forwardCm, leftCm)
    val bearingDeg: Double get() = Math.toDegrees(atan2(-leftCm, forwardCm))
}

data class ImagePixel(val x: Double, val y: Double)

/**
 * Projects the down-looking camera onto a horizontal floor plane.
 *
 * Positive tilt moves the optical axis from vertical toward robot-forward.
 * At zero roll, image top looks farther forward and image bottom looks nearer;
 * a 180° roll (the physical down-camera mount) reverses both image axes.
 */
class DownCameraGeometry(
    private val focalLengthPx: Double,
    private val centerXPx: Double,
    private val centerYPx: Double,
    private val cameraHeightCm: Double,
    private val cameraForwardCm: Double = 0.0,
    private val cameraLeftCm: Double = 0.0,
    private val tiltFromVerticalDeg: Double = 25.0,
    private val yawDeg: Double = 0.0,
    private val rollDeg: Double = 0.0,
) {
    private val optical: DoubleArray
    private val right: DoubleArray
    private val down: DoubleArray

    init {
        val tilt = Math.toRadians(tiltFromVerticalDeg)
        val yaw = Math.toRadians(yawDeg)
        val roll = Math.toRadians(rollDeg)
        val st = sin(tilt)
        val ct = cos(tilt)
        val cr = cos(roll)
        val sr = sin(roll)

        val baseOptical = doubleArrayOf(st, 0.0, -ct)
        val baseRight = doubleArrayOf(0.0, -1.0, 0.0)
        val baseDown = doubleArrayOf(-ct, 0.0, -st)
        val rolledRight = DoubleArray(3) { i -> baseRight[i] * cr + baseDown[i] * sr }
        val rolledDown = DoubleArray(3) { i -> -baseRight[i] * sr + baseDown[i] * cr }

        val cy = cos(yaw)
        val sy = sin(yaw)
        fun rotateYaw(v: DoubleArray) = doubleArrayOf(v[0] * cy - v[1] * sy, v[0] * sy + v[1] * cy, v[2])
        optical = rotateYaw(baseOptical)
        right = rotateYaw(rolledRight)
        down = rotateYaw(rolledDown)
    }

    fun groundPoint(pixelX: Double, pixelY: Double, targetHeightCm: Double = 0.0): RobotGroundPoint? {
        if (focalLengthPx <= 0.0 || cameraHeightCm <= targetHeightCm) return null
        val dx = (pixelX - centerXPx) / focalLengthPx
        val dy = (pixelY - centerYPx) / focalLengthPx
        val directionX = optical[0] + dx * right[0] + dy * down[0]
        val directionY = optical[1] + dx * right[1] + dy * down[1]
        val directionZ = optical[2] + dx * right[2] + dy * down[2]
        if (directionZ >= -1e-9) return null
        val rayLength = (targetHeightCm - cameraHeightCm) / directionZ
        if (rayLength <= 0.0 || !rayLength.isFinite()) return null
        val forward = cameraForwardCm + rayLength * directionX
        val left = cameraLeftCm + rayLength * directionY
        return if (forward.isFinite() && left.isFinite()) RobotGroundPoint(forward, left) else null
    }

    fun project(forwardCm: Double, leftCm: Double, targetHeightCm: Double = 0.0): ImagePixel? {
        if (focalLengthPx <= 0.0 || cameraHeightCm <= targetHeightCm) return null
        val vectorX = forwardCm - cameraForwardCm
        val vectorY = leftCm - cameraLeftCm
        val vectorZ = targetHeightCm - cameraHeightCm
        val opticalDistance = vectorX * optical[0] + vectorY * optical[1] + vectorZ * optical[2]
        if (opticalDistance <= 1e-9) return null
        val x = centerXPx + focalLengthPx *
            (vectorX * right[0] + vectorY * right[1] + vectorZ * right[2]) / opticalDistance
        val y = centerYPx + focalLengthPx *
            (vectorX * down[0] + vectorY * down[1] + vectorZ * down[2]) / opticalDistance
        return if (x.isFinite() && y.isFinite()) ImagePixel(x, y) else null
    }

    fun nearBlindDistanceCm(imageHeightPixels: Int, targetHeightCm: Double = 0.0): Double? {
        if (imageHeightPixels <= 0) return null
        return listOfNotNull(
            groundPoint(centerXPx, 0.0, targetHeightCm)?.distanceCm,
            groundPoint(centerXPx, imageHeightPixels - 1.0, targetHeightCm)?.distanceCm,
        ).minOrNull()
    }
}
