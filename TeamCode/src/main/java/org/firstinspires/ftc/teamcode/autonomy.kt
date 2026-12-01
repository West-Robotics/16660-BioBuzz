package org.firstinspires.ftc.teamcode

/**
 * ============ AUTONOMY CORE — shared by master and the superhuman branch ============
 *
 * The shared decision substrate — IDENTICAL to master's autonomy.kt, plus
 * the superhuman-only additions:
 *  * [PhaseClock]        — the 30s autonomous time budget          (core)
 *  * [ShooterModel]      — the calibrated RPM-vs-distance curve   (core)
 *  * [WorldModel]        — persistent field memory (tracks + hive) (core)
 *  * [StrategicPlanner]  — lookahead + endgame value/cost brain   (superhuman)
 *
 * Pure Kotlin — no Android imports — so the JVM unit tests
 * (src/test/java) can exercise all of it directly.
 */

import java.util.Locale
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.exp
import kotlin.math.hypot
import kotlin.math.sin
import kotlin.math.sqrt

// ============================================================================
// SECTION 1: PhaseClock — the 30s autonomous budget manager
// ============================================================================


/**
 * The phase machine's own timeouts can sum to more than the autonomous
 * period (9s collect + 6s flower + 4s polish + 8s align + fire > 30s), which
 * historically meant the FMS could kill the OpMode mid-fire and un-parked.
 * Every phase now asks the clock for a deadline instead of trusting its own
 * timeout: budgets are clamped to what remains after the reserved work
 * (park, fire), and the score loop asks [fits] before starting a cycle that
 * cannot finish.
 */
class PhaseClock(
    private val periodSec: Double = AUTONOMY_PERIOD_SEC,
    private val nowNanos: () -> Long = System::nanoTime,
) {
    private val startNanos = nowNanos()

    fun elapsedSec(): Double = (nowNanos() - startNanos) / 1e9

    /** Seconds left in the autonomous period. */
    fun remainingSec(): Double = (periodSec - elapsedSec()).coerceAtLeast(0.0)

    /** True when at least [sec] seconds remain in the period. */
    fun fits(sec: Double): Boolean = remainingSec() >= sec

    /**
     * Deadline (nanos) for a phase with its own [phaseTimeoutMs] cap: never
     * more than the phase wants, never more than the period has left after
     * [reserveSec] is set aside for later work. Zero-length means "start
     * nothing" (the deadline is now).
     */
    fun deadlineNanos(phaseTimeoutMs: Double, reserveSec: Double = 0.0): Long {
        val availableMs = (remainingSec() - reserveSec) * 1e3
        if (availableMs <= 0.0) return nowNanos()
        return nowNanos() + (minOf(phaseTimeoutMs, availableMs) * 1e6).toLong()
    }
}

// ============================================================================
// SECTION 2: ShooterModel (was shooter.kt)
// ============================================================================

/**
 * ============ SHOOTER MODEL — flywheel RPM vs. landing distance ============
 *
 * The calibration curve lives in globals.kt: [SHOOTER_CALIBRATION_RPM] paired
 * with [SHOOTER_CALIBRATION_DISTANCE_CM] (measured with the "Flywheel
 * Calibration" OpMode + tools/flywheel_analyzer.py). This object interpolates
 * that curve so the robot can ask "what flywheel RPM lands the ball at X cm?"
 * for ANY distance — the hive AprilTag estimator ([HiveScoring]) supplies X
 * live during matches.
 *
 * UNTIL THE CURVE IS MEASURED, a physically reasonable ESTIMATE is used
 * instead of "always full speed". Firing flat out at every distance is a
 * real handicap: a 100 cm shot at 6000 RPM overshoots badly, and the robot
 * cannot score a close hive. The estimate comes from projectile physics —
 * a flywheel of radius r spinning at omega imparts a surface speed
 * v = omega * r, and the ball leaves at roughly that speed, so the launch
 * speed needed for range d at 45 degrees is v = sqrt(d * g), giving
 *
 *     omega = sqrt(d * g) / r      =>      RPM = omega * 60 / (2*pi)
 *
 * The estimate is deliberately slightly HIGH (a real flywheel transfers
 * less than 100% of its surface speed to the ball), so the robot
 * undershoots rather than overshoots — undershooting still scores at close
 * range, overshooting sails past the hive. Run the calibration OpMode once
 * there is time and paste the measured numbers over the estimate.
 */
object ShooterModel {

    private var cachedRpm = DoubleArray(0)
    private var cachedDistances = DoubleArray(0)
    private var cachedSamples: List<Pair<Double, Double>> = emptyList()

    /** Valid (rpm, distanceCm) samples, sorted by RPM ascending. */
    private fun samples(): List<Pair<Double, Double>> {
        if (!SHOOTER_CALIBRATION_RPM.contentEquals(cachedRpm) ||
            !SHOOTER_CALIBRATION_DISTANCE_CM.contentEquals(cachedDistances)
        ) {
            cachedRpm = SHOOTER_CALIBRATION_RPM.copyOf()
            cachedDistances = SHOOTER_CALIBRATION_DISTANCE_CM.copyOf()
            cachedSamples = cachedRpm.zip(cachedDistances)
                .filter { it.second > 0.0 }
                .sortedBy { it.first }
        }
        return cachedSamples
    }

    /** True once at least two real calibration points exist. */
    fun isCalibrated(): Boolean = samples().size >= 2

    /** Shortest distance the curve covers (closest useful shooting distance). */
    fun minRangeCm(): Double = samples().minOfOrNull { it.second } ?: 0.0

    /** Longest distance the curve covers (the flywheel's physical reach). */
    fun maxRangeCm(): Double = samples().maxOfOrNull { it.second } ?: 0.0

    /**
     * Farthest distance we can shoot: the calibrated curve's reach, or the
     * HiveScoringConfig fallback window when no calibration data exists yet.
     *
     * The fallback is a REALISTIC shooting window, not the physics estimate's
     * theoretical limit (which is ~17 m, because the estimate ignores launch
     * losses the real flywheel has). Until the curve is measured, the robot
     * should only claim it can hit a hive it plausibly can.
     */
    fun effectiveMaxRangeCm(): Double =
        if (isCalibrated()) maxRangeCm() else HiveScoringConfig.SHOOT_MAX_RANGE_CM

    /**
     * Farthest distance the physics ESTIMATE can address (the RPM needed
     * stays within the flywheel's speed range up to here).
     *
     * This is the ceiling of the estimate's usefulness — beyond it the
     * estimate would ask for more RPM than the motor can make. It is NOT a
     * claim about real-world reach (see [effectiveMaxRangeCm]).
     */
    fun estimatedMaxRangeCm(): Double {
        val g = 980.0 // cm/s^2
        val launchSpeed = FLYWHEEL_MOTOR_MAX_RPM * 2.0 * Math.PI / 60.0 *
            SHOOTER_FLYWHEEL_RADIUS_CM * SHOOTER_TRANSFER_EFFICIENCY
        return launchSpeed * launchSpeed / g
    }

    /**
     * Flywheel RPM needed to land the ball [distanceCm] away. Linear
     * interpolation between the nearest calibrated samples; distances outside
     * the calibrated range clamp to the nearest end (too close still uses the
     * slowest calibrated RPM, too far uses the fastest).
     *
     * With no measured curve yet, falls back to the physics estimate in
     * [estimatedRpmForDistance] instead of full speed.
     */
    fun rpmForDistance(distanceCm: Double): Double {
        val s = samples()
        return if (s.size < 2) estimatedRpmForDistance(distanceCm) else interpolateCalibrated(s, distanceCm)
    }

    internal fun interpolateCalibrated(s: List<Pair<Double, Double>>, distanceCm: Double): Double {
        require(s.size >= 2) { "at least two calibration samples are required" }
        var lo = s.first()
        var hi = s.last()
        for (i in 0 until s.size - 1) {
            if (distanceCm in s[i].second..s[i + 1].second) {
                lo = s[i]
                hi = s[i + 1]
                break
            }
        }
        if (distanceCm <= lo.second) return lo.first
        if (distanceCm >= hi.second) return hi.first

        val t = (distanceCm - lo.second) / (hi.second - lo.second)
        return lo.first + t * (hi.first - lo.first)
    }

    /**
     * Physics-based estimate of the RPM needed for [distanceCm], used until a
     * real calibration curve exists.
     *
     * A ball squeezed between two flywheels leaves at roughly the flywheel's
     * surface speed. Launched at 45 degrees, a projectile travels
     * d = v^2 / g, so the launch speed for range d is v = sqrt(d * g) and
     * the flywheel must spin at omega = v / r.
     *
     * [SHOOTER_FLYWHEEL_RADIUS_CM] is the radius of ONE flywheel (the ball
     * rides between them, so the effective rolling radius is a little less
     * than one wheel's radius — [SHOOTER_TRANSFER_EFFICIENCY] accounts for
     * that and for the slip between wheel and ball).
     */
    fun estimatedRpmForDistance(distanceCm: Double): Double {
        if (distanceCm <= 0.0) return FLYWHEEL_MIN_FIRING_RPM
        val g = 980.0 // cm/s^2
        val launchSpeedCmPerSec = sqrt(distanceCm * g)
        val omegaRadPerSec = launchSpeedCmPerSec / (SHOOTER_FLYWHEEL_RADIUS_CM * SHOOTER_TRANSFER_EFFICIENCY)
        val rpm = omegaRadPerSec * 60.0 / (2.0 * Math.PI)
        return rpm.coerceIn(FLYWHEEL_MIN_FIRING_RPM, FLYWHEEL_MOTOR_MAX_RPM)
    }

    /** Live summary for telemetry / the Driver Station. */
    fun summary(): String =
        if (isCalibrated()) {
            String.format(Locale.US, "calibrated %.0f-%.0fcm", minRangeCm(), maxRangeCm())
        } else {
            "UNCALIBRATED (physics estimate)"
        }
}

// ============================================================================
// SECTION 4: WorldModel (was WorldModel.kt)
// ============================================================================

data class Sighting(
    val label: String,
    /** Horizontal floor-plane distance from the robot, cm. */
    val distanceCm: Double,
    /** + = target is to the RIGHT of the robot centerline, degrees. */
    val bearingDeg: Double,
    val contourArea: Double,
    val isBall: Boolean,
    /** Camera capture time; zero means the current fusion time. */
    val captureTimeNanos: Long = 0L,
    val positionSigmaCm: Double = WM_MEASUREMENT_SIGMA_CM,
    val clipped: Boolean = false,
)

data class TrackedObject(
    val id: Int,
    val label: String,
    var fieldXcm: Double,
    var fieldYcm: Double,
    var confidence: Double,
    var lastSeenNanos: Long,
    var velXcmPerSec: Double,
    var velYcmPerSec: Double,
    val isBall: Boolean,
    var lastAreaPx: Double = 0.0,
    var positionSigmaCm: Double = WM_MEASUREMENT_SIGMA_CM,
    var lastPredictNanos: Long = lastSeenNanos,
    var observationCount: Int = 1,
    var contested: Boolean = false,
    var invalidationReason: String? = null,
) {
    internal val filter = BallTrackFilter(
        fieldXcm, fieldYcm, velXcmPerSec, velYcmPerSec, positionSigmaCm,
    )

    val value: Double
        get() = when {
            label.contains("Nectar") -> NECTAR_VALUE
            isBall -> POLLEN_VALUE
            else -> 0.0
        }

    fun distanceTo(xCm: Double, yCm: Double): Double = hypot(fieldXcm - xCm, fieldYcm - yCm)

    fun ageSec(nowNanos: Long): Double = (nowNanos - lastSeenNanos) / 1e9

    fun isChaseable(nowNanos: Long): Boolean =
        !contested && ageSec(nowNanos) <= DEAD_RECKON_MAX_AGE_SEC &&
            positionSigmaCm <= CHASE_MAX_SIGMA_CM && lastAreaPx >= CHASE_MIN_CONTOUR_AREA_PX

    fun relativeToRobot(robotXcm: Double, robotYcm: Double, headingRad: Double): Pair<Double, Double> {
        val dx = fieldXcm - robotXcm
        val dy = fieldYcm - robotYcm
        val bearing = wrapDeg(Math.toDegrees(headingRad) - Math.toDegrees(atan2(dy, dx)))
        return hypot(dx, dy) to bearing
    }

    internal fun syncFromFilter() {
        fieldXcm = filter.xCm
        fieldYcm = filter.yCm
        velXcmPerSec = filter.velocityXCmPerSec
        velYcmPerSec = filter.velocityYCmPerSec
        positionSigmaCm = filter.positionSigmaCm
    }
}

/** Wraps an angle in degrees into (-180, 180]. */
private fun wrapDeg(a: Double): Double = ((a + 180.0) % 360.0 + 360.0) % 360.0 - 180.0

class WorldModel {

    private data class PoseSample(val timeNanos: Long, val xCm: Double, val yCm: Double, val headingRad: Double)

    private val tracks = mutableListOf<TrackedObject>()
    private val poseHistory = java.util.ArrayDeque<PoseSample>()
    private var nextId = 1
    private var fieldFrameActive: Boolean? = null

    private var hiveXcm = 0.0
    private var hiveYcm = 0.0
    private var hiveConfidence = 0.0
    private var hiveSeenNanos = 0L
    private var lastUpdateNanos: Long? = null

    /** Fuses floor-plane sightings, rolling motion, capture-time pose and observation uncertainty. */
    fun update(
        sightings: List<Sighting>,
        poseXcm: Double?,
        poseYcm: Double?,
        headingRad: Double,
        nowNanos: Long,
    ) {
        val hasFieldPose = poseXcm != null && poseYcm != null &&
            poseXcm.isFinite() && poseYcm.isFinite() && headingRad.isFinite()
        if (fieldFrameActive != null && fieldFrameActive != hasFieldPose) {
            tracks.clear()
            poseHistory.clear()
            hiveConfidence = 0.0
            hiveSeenNanos = 0L
        }
        fieldFrameActive = hasFieldPose

        val previousUpdate = lastUpdateNanos
        val dtSec = if (previousUpdate == null) 0.0 else ((nowNanos - previousUpdate) / 1e9).coerceAtLeast(0.0)
        lastUpdateNanos = nowNanos
        if (hasFieldPose) recordPose(PoseSample(nowNanos, poseXcm!!, poseYcm!!, headingRad))
        val currentPose = if (hasFieldPose) PoseSample(nowNanos, poseXcm!!, poseYcm!!, headingRad) else null

        for (track in tracks) {
            val trackDt = ((nowNanos - track.lastPredictNanos) / 1e9).coerceAtLeast(0.0)
            if (trackDt > 0.0) {
                if (hasFieldPose) track.filter.predict(trackDt, rollingBall = track.isBall)
                track.confidence *= exp(-trackDt / WM_CONFIDENCE_TAU_SEC)
                track.lastPredictNanos = nowNanos
                track.syncFromFilter()
            }
        }

        val used = HashSet<Int>()
        for (sighting in sightings) {
            if (!sighting.distanceCm.isFinite() || sighting.distanceCm <= 0.0 || !sighting.bearingDeg.isFinite()) continue
            val captureNanos = if (sighting.captureTimeNanos > 0L) {
                sighting.captureTimeNanos.coerceAtMost(nowNanos)
            } else {
                nowNanos
            }
            val lagSec = ((nowNanos - captureNanos) / 1e9).coerceAtLeast(0.0)
            if (lagSec > 0.5) continue
            val observationPose = if (currentPose != null) poseAt(captureNanos, currentPose) else null
            if (currentPose != null && observationPose == null) continue

            val bearingRad = Math.toRadians(sighting.bearingDeg)
            val forwardCm = sighting.distanceCm * cos(bearingRad)
            val leftCm = -sighting.distanceCm * sin(bearingRad)
            val measuredX: Double
            val measuredY: Double
            if (observationPose != null) {
                measuredX = observationPose.xCm + forwardCm * cos(observationPose.headingRad) -
                    leftCm * sin(observationPose.headingRad)
                measuredY = observationPose.yCm + forwardCm * sin(observationPose.headingRad) +
                    leftCm * cos(observationPose.headingRad)
            } else {
                measuredX = forwardCm
                measuredY = leftCm
            }
            val measurementSigma = sighting.positionSigmaCm.coerceIn(1.0, 100.0) + lagSec * 10.0
            val measurementVariance = measurementSigma * measurementSigma

            var best: TrackedObject? = null
            var bestDistance = Double.POSITIVE_INFINITY
            for (track in tracks) {
                if (track.label != sighting.label || track.id in used) continue
                val dx = measuredX - track.fieldXcm
                val dy = measuredY - track.fieldYcm
                val distance = hypot(dx, dy)
                val normalizedDistance = sqrt(
                    dx * dx / (track.filter.xPositionVariance + measurementVariance) +
                        dy * dy / (track.filter.yPositionVariance + measurementVariance),
                )
                val gate = maxOf(
                    WM_TRACK_MATCH_CM,
                    WM_GATE_SIGMA * sqrt(track.filter.xPositionVariance + track.filter.yPositionVariance + 2.0 * measurementVariance),
                )
                if (normalizedDistance <= WM_GATE_SIGMA && distance <= gate && distance < bestDistance) {
                    best = track
                    bestDistance = distance
                }
            }

            val track = best
            if (track != null) {
                val compensated = if (currentPose != null && lagSec > 0.0) {
                    if (track.isBall) {
                        BallPhysics.roll(measuredX, measuredY, track.velXcmPerSec, track.velYcmPerSec, lagSec)
                    } else {
                        BallMotionState(
                            measuredX + track.velXcmPerSec * lagSec,
                            measuredY + track.velYcmPerSec * lagSec,
                            track.velXcmPerSec,
                            track.velYcmPerSec,
                        )
                    }
                } else {
                    BallMotionState(measuredX, measuredY, track.velXcmPerSec, track.velYcmPerSec)
                }
                track.filter.update(compensated.xCm, compensated.yCm, measurementSigma)
                track.syncFromFilter()
                track.confidence = (track.confidence * 0.35 + 0.85).coerceAtMost(1.0)
                track.lastSeenNanos = captureNanos
                track.lastPredictNanos = nowNanos
                track.lastAreaPx = sighting.contourArea
                track.observationCount++
                track.contested = false
                track.invalidationReason = null
                used.add(track.id)
            } else {
                val newTrack = TrackedObject(
                    id = nextId++, label = sighting.label,
                    fieldXcm = measuredX, fieldYcm = measuredY,
                    confidence = 0.65, lastSeenNanos = captureNanos,
                    velXcmPerSec = 0.0, velYcmPerSec = 0.0,
                    isBall = sighting.isBall,
                    lastAreaPx = sighting.contourArea,
                    positionSigmaCm = measurementSigma,
                    lastPredictNanos = nowNanos,
                )
                tracks.add(newTrack)
                used.add(newTrack.id)
            }
        }

        if (currentPose != null) invalidateContestedBalls(used)
        tracks.removeAll { track ->
            val maxAge = if (track.isBall) WM_BALL_MAX_AGE_SEC else WM_ROBOT_MAX_AGE_SEC
            track.ageSec(nowNanos) > maxAge || track.confidence < 0.05
        }
        if (hiveSeenNanos != 0L && dtSec > 0) hiveConfidence *= exp(-dtSec / WM_CONFIDENCE_TAU_SEC)
    }

    private fun recordPose(sample: PoseSample) {
        if (poseHistory.isNotEmpty() && sample.timeNanos <= poseHistory.last.timeNanos) {
            if (sample.timeNanos == poseHistory.last.timeNanos) poseHistory.removeLast() else return
        }
        poseHistory.addLast(sample)
        while (poseHistory.size > 240) poseHistory.removeFirst()
    }

    private fun poseAt(timeNanos: Long, current: PoseSample): PoseSample? {
        if (timeNanos >= current.timeNanos || poseHistory.isEmpty()) return current
        val oldest = poseHistory.first
        if (timeNanos <= oldest.timeNanos) {
            return if (oldest.timeNanos - timeNanos <= 250_000_000L) oldest else null
        }
        var before = oldest
        for (after in poseHistory) {
            if (after.timeNanos == timeNanos) return after
            if (after.timeNanos > timeNanos) {
                val fraction = (timeNanos - before.timeNanos).toDouble() / (after.timeNanos - before.timeNanos)
                val headingDelta = Math.toRadians(
                    wrapDeg(Math.toDegrees(after.headingRad - before.headingRad)),
                )
                return PoseSample(
                    timeNanos,
                    before.xCm + fraction * (after.xCm - before.xCm),
                    before.yCm + fraction * (after.yCm - before.yCm),
                    before.headingRad + fraction * headingDelta,
                )
            }
            before = after
        }
        return current
    }

    private fun invalidateContestedBalls(usedSightings: Set<Int>) {
        val activeOpponents = tracks.filter { !it.isBall && it.label != "Flower" && it.confidence > 0.1 }
        if (activeOpponents.isEmpty()) return
        for (ball in tracks) {
            if (!ball.isBall || ball.id in usedSightings || ball.contested) continue
            for (opponent in activeOpponents) {
                val travelX = opponent.velXcmPerSec * WM_CONTEST_LOOKAHEAD_SEC
                val travelY = opponent.velYcmPerSec * WM_CONTEST_LOOKAHEAD_SEC
                val distance = pointToSegmentDistance(
                    ball.fieldXcm, ball.fieldYcm,
                    opponent.fieldXcm - travelX, opponent.fieldYcm - travelY,
                    opponent.fieldXcm + travelX, opponent.fieldYcm + travelY,
                )
                if (distance <= WM_OPPONENT_CONTACT_RADIUS_CM) {
                    invalidateTrack(ball, "opponent ${opponent.id} crossing")
                    break
                }
            }
        }
    }

    private fun pointToSegmentDistance(
        px: Double, py: Double,
        ax: Double, ay: Double,
        bx: Double, by: Double,
    ): Double {
        val dx = bx - ax
        val dy = by - ay
        val lengthSquared = dx * dx + dy * dy
        val fraction = if (lengthSquared < 1e-9) 0.0 else {
            (((px - ax) * dx + (py - ay) * dy) / lengthSquared).coerceIn(0.0, 1.0)
        }
        return hypot(px - (ax + fraction * dx), py - (ay + fraction * dy))
    }

    private fun invalidateTrack(track: TrackedObject, reason: String) {
        if (track.contested) {
            track.invalidationReason = reason
            return
        }
        track.filter.inflatePosition(WM_CONTEST_POSITION_SIGMA_CM)
        track.contested = true
        track.invalidationReason = reason
        track.confidence *= 0.35
        track.syncFromFilter()
    }

    fun invalidateBall(id: Int, reason: String) {
        tracks.firstOrNull { it.id == id && it.isBall }?.let { invalidateTrack(it, reason) }
    }

    /** Fuses the AprilTag hive measurement (already the best-range estimate). */
    fun updateHive(hive: HiveTarget?, poseXcm: Double?, poseYcm: Double?, headingRad: Double, nowNanos: Long) {
        val t = hive ?: return
        val bRad = Math.toRadians(t.bearingDeg)
        val fCm = t.distanceCm * cos(bRad)
        val lCm = -t.distanceCm * sin(bRad)
        if (poseXcm != null && poseYcm != null) {
            hiveXcm = poseXcm + fCm * cos(headingRad) - lCm * sin(headingRad)
            hiveYcm = poseYcm + fCm * sin(headingRad) + lCm * cos(headingRad)
        }
        hiveConfidence = if (hiveConfidence > 0) (hiveConfidence * 0.5 + 0.8).coerceAtMost(1.0) else 0.8
        hiveSeenNanos = nowNanos
    }

    /** All remembered balls, including stale tracks that must not be pursued. */
    fun balls(): List<TrackedObject> = tracks.filter { it.isBall }.sortedByDescending { it.confidence }

    fun chaseableBalls(nowNanos: Long = lastUpdateNanos ?: 0L): List<TrackedObject> =
        balls().filter { it.isChaseable(nowNanos) }

    fun trackById(id: Int): TrackedObject? = tracks.firstOrNull { it.id == id }

    fun removeBall(id: Int) {
        tracks.removeAll { it.id == id && it.isBall }
    }

    fun flowers(): List<TrackedObject> = tracks.filter { !it.isBall && it.label == "Flower" }

    fun opponents(): List<TrackedObject> =
        tracks.filter { !it.isBall && it.label != "Flower" }.sortedByDescending { it.confidence }

    fun hive(): Pair<Double, Double>? =
        if (hiveConfidence > 0.1) hiveXcm to hiveYcm else null

    fun hiveConfidence(): Double = hiveConfidence

    fun clear() {
        tracks.clear()
        poseHistory.clear()
        fieldFrameActive = null
        hiveConfidence = 0.0
        hiveSeenNanos = 0L
        lastUpdateNanos = null
    }

    fun summary(): String {
        val now = lastUpdateNanos ?: 0L
        val allBalls = balls()
        val modeled = allBalls.count { it.ageSec(now) > WM_VISIBLE_FRESH_SEC }
        val contested = allBalls.count { it.contested }
        return "balls:%d (%d model, %d contested) flowers:%d opp:%d hive:%s".format(
            allBalls.size, modeled, contested, flowers().size, opponents().size,
            if (hive() != null) "yes(%.0f%%)".format(hiveConfidence * 100) else "no",
        )
    }

    fun logPayload(): Map<String, Any?> = mapOf(
        "balls" to balls().map {
            mapOf(
                "id" to it.id, "x" to it.fieldXcm, "y" to it.fieldYcm,
                "vx" to it.velXcmPerSec, "vy" to it.velYcmPerSec,
                "lbl" to it.label, "conf" to it.confidence,
                "sigmaCm" to it.positionSigmaCm, "contested" to it.contested,
                "invalidatedBy" to it.invalidationReason, "observations" to it.observationCount,
            )
        },
        "opp" to opponents().map {
            mapOf("id" to it.id, "x" to it.fieldXcm, "y" to it.fieldYcm,
                  "conf" to it.confidence, "vx" to it.velXcmPerSec, "vy" to it.velYcmPerSec)
        },
        "flowers" to flowers().map {
            mapOf("id" to it.id, "x" to it.fieldXcm, "y" to it.fieldYcm, "conf" to it.confidence)
        },
        "hiveX" to (if (hive() != null) hiveXcm else null),
        "hiveY" to (if (hive() != null) hiveYcm else null),
        "hiveConf" to hiveConfidence,
    )

    fun chaseUtilityOf(track: TrackedObject, robotXcm: Double, robotYcm: Double, nowNanos: Long): Double {
        val distCm = track.distanceTo(robotXcm, robotYcm)
        val visibility = if (track.ageSec(nowNanos) <= WM_VISIBLE_FRESH_SEC) 1.0 else 0.75
        val certainty = 1.0 / (1.0 + track.positionSigmaCm / 50.0)
        return track.value * track.confidence * PRIORITY_VALUE_WEIGHT * certainty *
            visibility / (1.0 + (distCm / 100.0) * PRIORITY_DISTANCE_WEIGHT)
    }

    fun bestBallToChase(robotXcm: Double, robotYcm: Double, remainingSlots: Int, nowNanos: Long): TrackedObject? {
        if (remainingSlots <= 0) return null
        val candidates = chaseableBalls(nowNanos)
        if (candidates.isEmpty()) return null
        return if (remainingSlots == 1 && LAST_SLOT_PREFER_HIGHEST_VALUE) {
            candidates.maxWithOrNull(
                compareBy<TrackedObject> { it.value }.thenBy { it.distanceTo(robotXcm, robotYcm) },
            )
        } else {
            candidates.maxByOrNull { chaseUtilityOf(it, robotXcm, robotYcm, nowNanos) }
        }
    }
}

// ============================================================================
// SECTION 5: StrategicPlanner (was StrategicPlanner.kt) — SUPERHUMAN-ONLY
// ============================================================================


/**
 * ============ STRATEGIC PLANNER — the lookahead brain ============
 *
 * Replaces the reactive "what do I see RIGHT NOW" strategy enum with a
 * value/cost search over the WorldModel's memory:
 *
 *  * every candidate action (collect ball i / go score / use flower / park)
 *    gets an expected value and an estimated time cost,
 *  * balls an opponent is closer to get discounted (they'll take them),
 *  * the ENDGAME is modeled: nothing starts that can't pay back before the
 *    clock runs out — full payloads force a score run, the last seconds
 *    force park.
 *
 * Deliberately small and deterministic (runs in microseconds) — the structure
 * is ready for a deeper search (MCTS) later, but this level already beats the
 * greedy controller because it remembers unseen balls and budgets time.
 *
 * It also powers SHADOW MODE: called during human teleop it logs what it
 * would do (without acting) — that log is how we'll prove it outplays the
 * human before ever letting it drive.
 */
enum class PlannerAction { COLLECT_BALL, GO_SCORE, USE_FLOWER, PARK, HOLD }

data class PlannerDecision(
    val action: PlannerAction,
    val targetId: Int,
    val targetLabel: String,
    val targetFieldXcm: Double,
    val targetFieldYcm: Double,
    val expectedValue: Double,
    val estCostSec: Double,
    val rationale: String,
)

class StrategicPlanner {

    /**
     * Picks the best action given the remembered world and our own state.
     *
     * @param world          persistent field memory (tracks + hive)
     * @param ballsHeld      balls currently in the robot
     * @param timeRemainingSec  seconds until the match ends — never start
     *                       anything that can't finish
     * @param robotXcm/Ycm   current robot position (field cm)
     */
    fun decide(
        world: WorldModel,
        ballsHeld: Int,
        timeRemainingSec: Double,
        robotXcm: Double,
        robotYcm: Double,
    ): PlannerDecision {
        val hive = world.hive()
        val distToHive =
            if (hive != null) hypot(hive.first - robotXcm, hive.second - robotYcm) else 150.0
        val scoreTime = distToHive / ROBOT_SPEED_CM_PER_SEC + PLANNER_SCORE_TOTAL_SEC

        // ---- 1. ENDGAME: the clock is the strongest constraint ----
        if (timeRemainingSec <= PLANNER_PARK_SEC + 2.0) {
            return PlannerDecision(
                PlannerAction.PARK, -1, "", 0.0, 0.0, 0.0, PLANNER_PARK_SEC,
                "PARK: %.0fs left".format(timeRemainingSec),
            )
        }
        if (ballsHeld > 0 && timeRemainingSec <= scoreTime + PLANNER_ENDGAME_MARGIN_SEC) {
            return PlannerDecision(
                PlannerAction.GO_SCORE, -1, "Hive", 0.0, 0.0,
                ballsHeld * POLLEN_VALUE, scoreTime,
                "ENDGAME score run: %.0fs left, need %.1fs".format(timeRemainingSec, scoreTime),
            )
        }

        // ---- 2. FULL: no point holding more than we can carry ----
        if (ballsHeld >= MAX_BALLS_HELD && hive != null) {
            return PlannerDecision(
                PlannerAction.GO_SCORE, -1, "Hive", hive.first, hive.second,
                ballsHeld * POLLEN_VALUE, scoreTime,
                "FULL (%d balls) -> score".format(ballsHeld),
            )
        }

        // ---- 3. Evaluate collect candidates (balls, then flowers) ----
        val opponents = world.opponents()
        var bestBall: TrackedObject? = null
        var bestDensity = 0.0
        var bestTime = 0.0
        var bestEffValue = 0.0
        for (b in world.chaseableBalls()) {
            val dist = b.distanceTo(robotXcm, robotYcm)
            val t = dist / ROBOT_SPEED_CM_PER_SEC + PLANNER_COLLECT_HANDLE_SEC
            var v = b.value * b.confidence
            // opponent closer to this ball than we are? they'll likely take it
            for (o in opponents) {
                if (o.distanceTo(b.fieldXcm, b.fieldYcm) < dist) {
                    v *= PLANNER_OPPONENT_DISCOUNT
                    break
                }
            }
            // can't collect AND still score it afterwards?
            if (timeRemainingSec < t + scoreTime + PLANNER_ENDGAME_MARGIN_SEC) continue
            val density = v / (1.0 + t)
            if (density > bestDensity) {
                bestDensity = density; bestBall = b; bestTime = t; bestEffValue = v
            }
        }

        var bestFlower: TrackedObject? = null
        var flowerDensity = 0.0
        var flowerTime = 0.0
        if (FLOWER_PULL_ENABLED && ballsHeld < MAX_BALLS_HELD) {
            for (fl in world.flowers()) {
                val dist = fl.distanceTo(robotXcm, robotYcm)
                val t = dist / ROBOT_SPEED_CM_PER_SEC + PLANNER_FLOWER_TOTAL_SEC
                val v = POLLEN_VALUE * fl.confidence
                if (timeRemainingSec < t + scoreTime + PLANNER_ENDGAME_MARGIN_SEC) continue
                val density = v / (1.0 + t)
                if (density > flowerDensity) {
                    flowerDensity = density; bestFlower = fl; flowerTime = t
                }
            }
        }

        // Scoring what we hold is always an option; compare value densities.
        val scoreDensity =
            if (ballsHeld > 0) (ballsHeld * POLLEN_VALUE) / (1.0 + scoreTime) else 0.0

        // ---- 4. Choose ----
        val flowerWins =
            bestFlower != null && flowerDensity > bestDensity && flowerDensity > scoreDensity
        val ballWins = bestBall != null && bestDensity > scoreDensity
        if (ballsHeld > 0 && !ballWins && !flowerWins && hive != null) {
            return PlannerDecision(
                PlannerAction.GO_SCORE, -1, "Hive", hive.first, hive.second,
                ballsHeld * POLLEN_VALUE, scoreTime,
                "score beats collecting (%.2f vs %.2f density)".format(scoreDensity, bestDensity),
            )
        }
        if (flowerWins) {
            return PlannerDecision(
                PlannerAction.USE_FLOWER, bestFlower!!.id, bestFlower.label,
                bestFlower.fieldXcm, bestFlower.fieldYcm, POLLEN_VALUE, flowerTime,
                "best density %.3f (flower)".format(flowerDensity),
            )
        }
        if (ballWins || (bestBall != null && ballsHeld == 0)) {
            return PlannerDecision(
                PlannerAction.COLLECT_BALL, bestBall!!.id, bestBall.label,
                bestBall.fieldXcm, bestBall.fieldYcm, bestEffValue, bestTime,
                "best density %.3f (val %.1f conf %.0f%%)".format(
                    bestDensity, bestBall.value, bestBall.confidence * 100,
                ),
            )
        }
        return PlannerDecision(
            PlannerAction.HOLD, -1, "", 0.0, 0.0, 0.0, 0.0,
            "nothing worth doing — hold & scan",
        )
    }

    /** Logs a decision to the Black Box with a source tag (real / shadow). */
    fun logDecision(d: PlannerDecision, source: String, ballsHeld: Int, timeRemainingSec: Double) {
        BlackBox.event(
            "planner_decision",
            "source" to source,
            "action" to d.action.name,
            "targetId" to d.targetId,
            "targetLabel" to d.targetLabel,
            "value" to d.expectedValue,
            "costSec" to d.estCostSec,
            "ballsHeld" to ballsHeld,
            "timeRemainingSec" to timeRemainingSec,
            "why" to d.rationale,
        )
    }
}
