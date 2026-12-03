package org.firstinspires.ftc.teamcode.vision

import org.firstinspires.ftc.vision.VisionPortal

/** Closes portals before releasing processor-owned native resources. */
internal object VisionShutdown {
    private const val FOREGROUND_WAIT_MS = 10_000L
    private const val BACKGROUND_WAIT_MS = 60_000L

    fun close(portals: List<VisionPortal?>, closeProcessors: () -> Unit) {
        val activePortals = portals.filterNotNull()
        for (portal in activePortals) {
            try {
                portal.close()
            } catch (_: Exception) {
            }
        }
        if (waitForTerminal(activePortals, FOREGROUND_WAIT_MS)) {
            runCatching(closeProcessors)
            return
        }
        Thread({
            if (waitForTerminal(activePortals, BACKGROUND_WAIT_MS)) runCatching(closeProcessors)
        }, "Vision-processor-shutdown").apply {
            isDaemon = true
            start()
        }
    }

    private fun waitForTerminal(portals: List<VisionPortal>, timeoutMs: Long): Boolean {
        val deadline = System.nanoTime() + timeoutMs * 1_000_000L
        while (System.nanoTime() < deadline) {
            val waiting = portals.any {
                val state = try {
                    it.cameraState
                } catch (_: Exception) {
                    VisionPortal.CameraState.ERROR
                }
                state != VisionPortal.CameraState.CAMERA_DEVICE_CLOSED &&
                    state != VisionPortal.CameraState.ERROR
            }
            if (!waiting) return true
            try {
                Thread.sleep(10)
            } catch (_: InterruptedException) {
                Thread.currentThread().interrupt()
                return false
            }
        }
        return false
    }
}
