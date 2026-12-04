package org.firstinspires.ftc.teamcode

import kotlin.math.sqrt

/** Two-axis constant-velocity filter with a rolling-physics position prediction. */
internal class BallTrackFilter(
    xCm: Double,
    yCm: Double,
    velocityXCmPerSec: Double = 0.0,
    velocityYCmPerSec: Double = 0.0,
    initialPositionSigmaCm: Double = WM_MEASUREMENT_SIGMA_CM,
) {
    private class Axis(value: Double, velocity: Double, positionSigma: Double) {
        var value = value
            private set
        var velocity = velocity
            private set
        var positionVariance = positionSigma * positionSigma
            private set
        private var crossVariance = 0.0
        private var velocityVariance = WM_INITIAL_VELOCITY_SIGMA_CM_PER_SEC * WM_INITIAL_VELOCITY_SIGMA_CM_PER_SEC

        fun predict(newValue: Double, newVelocity: Double, dtSec: Double) {
            val dt2 = dtSec * dtSec
            val accelerationVariance = WM_FILTER_ACCEL_NOISE_CM_PER_SEC2 * WM_FILTER_ACCEL_NOISE_CM_PER_SEC2
            positionVariance += 2.0 * dtSec * crossVariance + dt2 * velocityVariance +
                0.25 * accelerationVariance * dt2 * dt2
            crossVariance += dtSec * velocityVariance + 0.5 * accelerationVariance * dt2 * dtSec
            velocityVariance += accelerationVariance * dt2
            value = newValue
            velocity = newVelocity
        }

        fun update(measurement: Double, measurementVariance: Double) {
            val oldPositionVariance = positionVariance
            val oldCrossVariance = crossVariance
            val innovationVariance = oldPositionVariance + measurementVariance
            val positionGain = oldPositionVariance / innovationVariance
            val velocityGain = oldCrossVariance / innovationVariance
            val innovation = measurement - value
            value += positionGain * innovation
            velocity += velocityGain * innovation
            positionVariance = ((1.0 - positionGain) * oldPositionVariance).coerceAtLeast(1e-6)
            crossVariance = (1.0 - positionGain) * oldCrossVariance
            velocityVariance = (velocityVariance - velocityGain * oldCrossVariance).coerceAtLeast(1e-6)
        }

        fun inflatePosition(additionalSigmaCm: Double) {
            positionVariance += additionalSigmaCm * additionalSigmaCm
        }
    }

    private var xAxis = Axis(xCm, velocityXCmPerSec, initialPositionSigmaCm)
    private var yAxis = Axis(yCm, velocityYCmPerSec, initialPositionSigmaCm)

    val xCm: Double get() = xAxis.value
    val yCm: Double get() = yAxis.value
    val velocityXCmPerSec: Double get() = xAxis.velocity
    val velocityYCmPerSec: Double get() = yAxis.velocity
    val xPositionVariance: Double get() = xAxis.positionVariance
    val yPositionVariance: Double get() = yAxis.positionVariance
    val positionSigmaCm: Double get() = sqrt((xPositionVariance + yPositionVariance) / 2.0)

    fun predict(dtSec: Double, rollingBall: Boolean) {
        if (dtSec <= 0.0) return
        val prediction = if (rollingBall) {
            BallPhysics.roll(xCm, yCm, velocityXCmPerSec, velocityYCmPerSec, dtSec)
        } else {
            BallMotionState(
                xCm + velocityXCmPerSec * dtSec,
                yCm + velocityYCmPerSec * dtSec,
                velocityXCmPerSec,
                velocityYCmPerSec,
            )
        }
        xAxis.predict(prediction.xCm, prediction.velocityXCmPerSec, dtSec)
        yAxis.predict(prediction.yCm, prediction.velocityYCmPerSec, dtSec)
    }

    fun update(xCm: Double, yCm: Double, measurementSigmaCm: Double) {
        val variance = measurementSigmaCm * measurementSigmaCm
        xAxis.update(xCm, variance)
        yAxis.update(yCm, variance)
    }

    fun inflatePosition(additionalSigmaCm: Double) {
        xAxis.inflatePosition(additionalSigmaCm)
        yAxis.inflatePosition(additionalSigmaCm)
    }
}
