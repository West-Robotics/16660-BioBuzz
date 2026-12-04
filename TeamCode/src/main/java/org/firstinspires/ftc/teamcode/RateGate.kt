package org.firstinspires.ftc.teamcode

/** Capture-time rate gate that only advances when work is actually accepted. */
internal class RateGate(private val intervalNanos: Long) {
    private var lastAcceptedNanos: Long? = null

    @Synchronized
    fun isDue(nowNanos: Long): Boolean {
        val last = lastAcceptedNanos ?: return true
        return nowNanos >= last && nowNanos - last >= intervalNanos
    }

    @Synchronized
    fun markAccepted(nowNanos: Long) {
        lastAcceptedNanos = nowNanos
    }

    @Synchronized
    fun tryAcquire(nowNanos: Long): Boolean {
        if (!isDue(nowNanos)) return false
        markAccepted(nowNanos)
        return true
    }
}
