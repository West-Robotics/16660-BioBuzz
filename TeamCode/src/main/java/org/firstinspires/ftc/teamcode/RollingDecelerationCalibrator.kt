package org.firstinspires.ftc.teamcode

import kotlin.math.hypot

internal data class RollingBallObservation(
    val label: String,
    val forwardCm: Double,
    val leftCm: Double,
    val captureTimeNanos: Long,
)

/** Fits v² = v0² - 2*a*distance across a free-rolling camera observation. */
internal class RollingDecelerationCalibrator {
    data class Result(
        val decelerationCmPerSec2: Double,
        val fitR2: Double,
        val distanceCm: Double,
        val durationSec: Double,
        val sampleCount: Int,
    )

    private data class Sample(val timeNanos: Long, val label: String, val forwardCm: Double, val leftCm: Double)
    private data class RegressionPoint(val distanceCm: Double, val speedSquared: Double)

    private val samples = mutableListOf<Sample>()
    private val completedResults = mutableListOf<Result>()

    var capturing = false
        private set
    var lastResult: Result? = null
        private set
    var status = "press B, then roll one ball straight through the down camera"
        private set

    val sampleCount: Int get() = samples.size
    val validRunCount: Int get() = completedResults.size

    fun start() {
        samples.clear()
        lastResult = null
        capturing = true
        status = "recording — keep the robot still and roll ONE ball straight"
    }

    fun stop(): Result? {
        capturing = false
        val result = estimate()
        lastResult = result
        if (result != null) {
            completedResults.add(result)
            status = "valid fit; repeat in another direction or press Y to clear"
        }
        samples.clear()
        return result
    }

    fun clearRuns() {
        if (capturing) return
        completedResults.clear()
        lastResult = null
        status = "press B, then roll one ball straight through the down camera"
    }

    fun update(observations: List<RollingBallObservation>, nowNanos: Long) {
        if (!capturing || observations.isEmpty()) return
        val previous = samples.lastOrNull()
        val observation = if (previous == null) {
            observations.minByOrNull { hypot(it.forwardCm, it.leftCm) }
        } else {
            observations.filter { it.label == previous.label }.minByOrNull {
                hypot(it.forwardCm - previous.forwardCm, it.leftCm - previous.leftCm)
            }
        } ?: return
        val timestamp = if (observation.captureTimeNanos > 0L) observation.captureTimeNanos else nowNanos
        if (previous != null && timestamp <= previous.timeNanos) return
        if (previous != null) {
            val jump = hypot(observation.forwardCm - previous.forwardCm, observation.leftCm - previous.leftCm)
            if (timestamp - previous.timeNanos > 250_000_000L || jump > 40.0) samples.clear()
        }
        samples.add(Sample(timestamp, observation.label, observation.forwardCm, observation.leftCm))
    }

    fun medianDeceleration(): Double? {
        if (completedResults.isEmpty()) return null
        val sorted = completedResults.map { it.decelerationCmPerSec2 }.sorted()
        val middle = sorted.size / 2
        return if (sorted.size % 2 == 0) (sorted[middle - 1] + sorted[middle]) / 2.0 else sorted[middle]
    }

    private fun estimate(): Result? {
        val durationSec = if (samples.size >= 2) (samples.last().timeNanos - samples.first().timeNanos) / 1e9 else 0.0
        if (samples.size < 6 || durationSec < 0.35) {
            status = "need at least 6 samples over 0.35 s; roll more slowly through the view"
            return null
        }

        val regression = mutableListOf<RegressionPoint>()
        var pathDistance = 0.0
        for (index in 1 until samples.size) {
            val before = samples[index - 1]
            val after = samples[index]
            val dt = (after.timeNanos - before.timeNanos) / 1e9
            if (dt < 0.008) continue
            val distance = hypot(after.forwardCm - before.forwardCm, after.leftCm - before.leftCm)
            val speed = distance / dt
            if (speed > 500.0) {
                status = "implausible speed jump; keep only the rolling ball in view"
                return null
            }
            pathDistance += distance
            regression.add(RegressionPoint(pathDistance - distance / 2.0, speed * speed))
        }
        val directDistance = hypot(
            samples.last().forwardCm - samples.first().forwardCm,
            samples.last().leftCm - samples.first().leftCm,
        )
        if (pathDistance < 30.0 || regression.size < 5) {
            status = "need at least 30 cm of continuous rolling travel"
            return null
        }
        if (directDistance / pathDistance < 0.85) {
            status = "path was not straight enough; roll without collisions or sideways turns"
            return null
        }

        val meanX = regression.sumOf { it.distanceCm } / regression.size
        val meanY = regression.sumOf { it.speedSquared } / regression.size
        val varianceX = regression.sumOf { (it.distanceCm - meanX) * (it.distanceCm - meanX) }
        if (varianceX < 1e-6) {
            status = "not enough distance variation for a fit"
            return null
        }
        val slope = regression.sumOf { (it.distanceCm - meanX) * (it.speedSquared - meanY) } / varianceX
        val intercept = meanY - slope * meanX
        val deceleration = -slope / 2.0
        val meanSquared = regression.sumOf { (it.speedSquared - meanY) * (it.speedSquared - meanY) }
        val residual = regression.sumOf {
            val error = it.speedSquared - (intercept + slope * it.distanceCm)
            error * error
        }
        val r2 = if (meanSquared > 1e-6) 1.0 - residual / meanSquared else 0.0
        if (deceleration !in 5.0..300.0 || r2 < 0.70 || intercept <= 0.0 || intercept + slope * pathDistance < 0.0) {
            status = "poor deceleration fit (R²=%.2f); use a smooth straight roll with no intake/robot contact".format(r2)
            return null
        }
        return Result(deceleration, r2, pathDistance, durationSec, samples.size)
    }
}
