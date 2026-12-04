package org.firstinspires.ftc.teamcode

internal enum class FlowerPullEvent { NONE, START_REVERSE, COMPLETE }

/** Non-blocking SelfPlay flower pull; the deadman remains responsive between ticks. */
internal class SelfPlayFlowerPull(private val reverseDurationNanos: Long) {
    enum class Stage { IDLE, REVERSING, COMPLETE }

    var targetId: Int? = null
        private set
    var stage = Stage.IDLE
        private set
    private var reverseUntilNanos = 0L

    val reversing: Boolean get() = stage == Stage.REVERSING

    fun reset() {
        targetId = null
        stage = Stage.IDLE
        reverseUntilNanos = 0L
    }

    fun update(newTargetId: Int, inRange: Boolean, nowNanos: Long): FlowerPullEvent {
        if (targetId != newTargetId) {
            reset()
            targetId = newTargetId
        }
        return when (stage) {
            Stage.IDLE -> {
                if (!inRange) return FlowerPullEvent.NONE
                stage = Stage.REVERSING
                reverseUntilNanos = nowNanos + reverseDurationNanos
                FlowerPullEvent.START_REVERSE
            }
            Stage.REVERSING -> {
                if (nowNanos < reverseUntilNanos) return FlowerPullEvent.NONE
                stage = Stage.COMPLETE
                FlowerPullEvent.COMPLETE
            }
            Stage.COMPLETE -> FlowerPullEvent.NONE
        }
    }
}
