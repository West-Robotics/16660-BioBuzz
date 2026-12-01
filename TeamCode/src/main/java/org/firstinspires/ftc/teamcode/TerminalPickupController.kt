package org.firstinspires.ftc.teamcode

internal enum class TerminalPickupPhase { APPROACH, BLIND, CONFIRMED, ABORTED }

internal data class TerminalPickupOutput(
    val phase: TerminalPickupPhase,
    val distanceCm: Double,
    val bearingDeg: Double,
    val allowMotion: Boolean,
    val pickupConfirmed: Boolean,
    val reason: String,
)

/** Bounded transition from visible pursuit to dead-reckoned intake contact. */
internal class TerminalPickupController(
    private val handoffDistanceCm: Double = TERMINAL_HANDOFF_CM,
    private val blindTimeoutNanos: Long = (TERMINAL_BLIND_TIMEOUT_MS * 1e6).toLong(),
    private val maximumBlindSigmaCm: Double = TERMINAL_MAX_SIGMA_CM,
    private val settleNanos: Long = (PICKUP_SETTLE_MS * 1e6).toLong(),
) {
    private val confirmedTargetIds = mutableSetOf<Int>()
    private var targetId: Int? = null
    private var phase = TerminalPickupPhase.APPROACH
    private var blindSinceNanos = 0L
    private var contactSinceNanos = 0L

    fun resetApproach() {
        targetId = null
        phase = TerminalPickupPhase.APPROACH
        blindSinceNanos = 0L
        contactSinceNanos = 0L
    }

    fun update(
        target: TrackedObject,
        robotXcm: Double,
        robotYcm: Double,
        headingRad: Double,
        currentBump: Boolean,
        nowNanos: Long,
        confirmationEnabled: Boolean = true,
    ): TerminalPickupOutput {
        if (targetId != target.id) {
            resetApproach()
            targetId = target.id
        }
        val (distanceCm, bearingDeg) = target.relativeToRobot(robotXcm, robotYcm, headingRad)
        if (target.id in confirmedTargetIds) {
            return output(distanceCm, bearingDeg, allowMotion = false, pickupConfirmed = false, reason = "already confirmed")
        }

        val fresh = target.ageSec(nowNanos) <= WM_VISIBLE_FRESH_SEC
        if (fresh && phase != TerminalPickupPhase.CONFIRMED) {
            phase = TerminalPickupPhase.APPROACH
            blindSinceNanos = 0L
        }
        if (phase == TerminalPickupPhase.APPROACH && !fresh && distanceCm <= handoffDistanceCm) {
            phase = TerminalPickupPhase.BLIND
            blindSinceNanos = nowNanos
        }

        val abortReason = when {
            target.contested -> target.invalidationReason ?: "ball contested"
            target.ageSec(nowNanos) > DEAD_RECKON_MAX_AGE_SEC -> "observation expired"
            phase == TerminalPickupPhase.BLIND && target.positionSigmaCm > maximumBlindSigmaCm -> "blind uncertainty too high"
            target.positionSigmaCm > CHASE_MAX_SIGMA_CM -> "position uncertainty too high"
            phase == TerminalPickupPhase.BLIND && nowNanos - blindSinceNanos >= blindTimeoutNanos -> "blind approach timed out"
            else -> null
        }
        if (abortReason != null) {
            phase = TerminalPickupPhase.ABORTED
            contactSinceNanos = 0L
            return output(distanceCm, bearingDeg, allowMotion = false, pickupConfirmed = false, reason = abortReason)
        }

        if (confirmationEnabled && currentBump && (distanceCm <= handoffDistanceCm || phase == TerminalPickupPhase.BLIND)) {
            return confirm(distanceCm, bearingDeg, "intake current bump")
        }

        if (confirmationEnabled && distanceCm <= PICKUP_CONFIRM_CM) {
            if (contactSinceNanos == 0L) contactSinceNanos = nowNanos
            if (nowNanos - contactSinceNanos >= settleNanos) {
                return confirm(distanceCm, bearingDeg, if (phase == TerminalPickupPhase.BLIND) "modeled contact dwell" else "visible contact dwell")
            }
        } else {
            contactSinceNanos = 0L
        }

        val reason = when (phase) {
            TerminalPickupPhase.BLIND -> "predicted blind approach"
            else -> if (fresh) "fresh vision" else "predicted approach"
        }
        return output(distanceCm, bearingDeg, allowMotion = true, pickupConfirmed = false, reason = reason)
    }

    private fun confirm(distanceCm: Double, bearingDeg: Double, reason: String): TerminalPickupOutput {
        phase = TerminalPickupPhase.CONFIRMED
        confirmedTargetIds.add(targetId!!)
        contactSinceNanos = 0L
        return output(distanceCm, bearingDeg, allowMotion = false, pickupConfirmed = true, reason = reason)
    }

    private fun output(
        distanceCm: Double,
        bearingDeg: Double,
        allowMotion: Boolean,
        pickupConfirmed: Boolean,
        reason: String,
    ) = TerminalPickupOutput(phase, distanceCm, bearingDeg, allowMotion, pickupConfirmed, reason)
}
