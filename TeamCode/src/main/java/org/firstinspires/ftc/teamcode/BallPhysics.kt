package org.firstinspires.ftc.teamcode

import kotlin.math.hypot

/** Field-frame planar ball motion. */
data class BallMotionState(
    val xCm: Double,
    val yCm: Double,
    val velocityXCmPerSec: Double,
    val velocityYCmPerSec: Double,
) {
    val speedCmPerSec: Double get() = hypot(velocityXCmPerSec, velocityYCmPerSec)
}

object BallPhysics {
    /** Exact constant-deceleration rollout, including stopping before [dtSec] elapses. */
    fun roll(
        xCm: Double,
        yCm: Double,
        velocityXCmPerSec: Double,
        velocityYCmPerSec: Double,
        dtSec: Double,
        decelerationCmPerSec2: Double = BALL_ROLLING_DECELERATION_CM_PER_SEC2,
    ): BallMotionState {
        if (dtSec <= 0.0) return BallMotionState(xCm, yCm, velocityXCmPerSec, velocityYCmPerSec)
        val speed = hypot(velocityXCmPerSec, velocityYCmPerSec)
        if (speed < 1e-9) return BallMotionState(xCm, yCm, 0.0, 0.0)
        if (decelerationCmPerSec2 <= 0.0) {
            return BallMotionState(
                xCm + velocityXCmPerSec * dtSec,
                yCm + velocityYCmPerSec * dtSec,
                velocityXCmPerSec,
                velocityYCmPerSec,
            )
        }

        val stopAfterSec = speed / decelerationCmPerSec2
        val movingSec = minOf(dtSec, stopAfterSec)
        val finalSpeed = (speed - decelerationCmPerSec2 * dtSec).coerceAtLeast(0.0)
        val averageMovingSpeed = (speed + (speed - decelerationCmPerSec2 * movingSec)) / 2.0
        val distance = averageMovingSpeed * movingSec
        val ux = velocityXCmPerSec / speed
        val uy = velocityYCmPerSec / speed
        return BallMotionState(
            xCm + ux * distance,
            yCm + uy * distance,
            ux * finalSpeed,
            uy * finalSpeed,
        )
    }
}
