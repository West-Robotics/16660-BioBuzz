package org.firstinspires.ftc.teamcode

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class TerminalPickupControllerTest {
    private val start = 1_000_000_000L

    private fun target(
        xCm: Double = 45.0,
        lastSeenNanos: Long = start,
        sigmaCm: Double = 5.0,
        contested: Boolean = false,
        id: Int = 7,
    ) = TrackedObject(
        id = id,
        label = "Pollen",
        fieldXcm = xCm,
        fieldYcm = 0.0,
        confidence = 0.9,
        lastSeenNanos = lastSeenNanos,
        velXcmPerSec = 0.0,
        velYcmPerSec = 0.0,
        isBall = true,
        lastAreaPx = 500.0,
        positionSigmaCm = sigmaCm,
        contested = contested,
    )

    private fun update(
        controller: TerminalPickupController,
        target: TrackedObject,
        now: Long,
        bump: Boolean = false,
    ) = controller.update(target, 0.0, 0.0, 0.0, bump, now)

    @Test
    fun `close lost target enters bounded blind approach`() {
        val controller = TerminalPickupController(blindTimeoutNanos = 500_000_000L)
        val result = update(controller, target(lastSeenNanos = start - 400_000_000L), start)
        assertEquals(TerminalPickupPhase.BLIND, result.phase)
        assertTrue(result.allowMotion)
        assertEquals("predicted blind approach", result.reason)
    }

    @Test
    fun `blind approach times out instead of chasing forever`() {
        val controller = TerminalPickupController(blindTimeoutNanos = 500_000_000L)
        val stale = target(lastSeenNanos = start - 400_000_000L)
        update(controller, stale, start)
        val result = update(controller, stale, start + 500_000_000L)
        assertEquals(TerminalPickupPhase.ABORTED, result.phase)
        assertFalse(result.allowMotion)
    }

    @Test
    fun `fresh vision overrides blind prediction`() {
        val controller = TerminalPickupController()
        update(controller, target(lastSeenNanos = start - 400_000_000L), start)
        val result = update(controller, target(xCm = 80.0), start + 100_000_000L)
        assertEquals(TerminalPickupPhase.APPROACH, result.phase)
        assertEquals(80.0, result.distanceCm, 1e-9)
        assertEquals("fresh vision", result.reason)
    }

    @Test
    fun `current bump confirms exactly once`() {
        val controller = TerminalPickupController()
        val first = update(controller, target(), start, bump = true)
        val second = update(controller, target(), start + 100_000_000L, bump = true)
        assertTrue(first.pickupConfirmed)
        assertEquals(TerminalPickupPhase.CONFIRMED, first.phase)
        assertFalse(second.pickupConfirmed)
        assertFalse(second.allowMotion)
    }

    @Test
    fun `modeled contact requires a fresh dwell interval`() {
        val controller = TerminalPickupController(settleNanos = 400_000_000L)
        val close = target(xCm = 20.0, lastSeenNanos = start - 400_000_000L)
        assertFalse(update(controller, close, start).pickupConfirmed)
        assertFalse(update(controller, close, start + 399_000_000L).pickupConfirmed)
        assertTrue(update(controller, close, start + 400_000_000L).pickupConfirmed)
    }

    @Test
    fun `uncertain handoff is rejected before the first blind command`() {
        val controller = TerminalPickupController()
        val result = update(
            controller,
            target(lastSeenNanos = start - 400_000_000L, sigmaCm = TERMINAL_MAX_SIGMA_CM + 1.0),
            start,
        )
        assertEquals(TerminalPickupPhase.ABORTED, result.phase)
        assertFalse(result.allowMotion)
    }

    @Test
    fun `contested or uncertain predictions stop motion`() {
        val controller = TerminalPickupController()
        val contested = update(controller, target(contested = true), start)
        assertEquals(TerminalPickupPhase.ABORTED, contested.phase)
        assertFalse(contested.allowMotion)

        val uncertainController = TerminalPickupController()
        val uncertain = update(uncertainController, target(sigmaCm = 40.0), start)
        assertEquals(TerminalPickupPhase.ABORTED, uncertain.phase)
        assertFalse(uncertain.allowMotion)
    }
}
