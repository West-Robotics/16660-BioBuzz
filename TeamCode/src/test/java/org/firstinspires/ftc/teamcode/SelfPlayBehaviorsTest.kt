package org.firstinspires.ftc.teamcode

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class SelfPlayBehaviorsTest {
    @Test
    fun `flower pull advances without blocking and completes once`() {
        val pull = SelfPlayFlowerPull(reverseDurationNanos = 1_000_000_000L)
        assertEquals(FlowerPullEvent.NONE, pull.update(4, inRange = false, nowNanos = 0L))
        assertEquals(FlowerPullEvent.START_REVERSE, pull.update(4, inRange = true, nowNanos = 10L))
        assertTrue(pull.reversing)
        assertEquals(FlowerPullEvent.NONE, pull.update(4, inRange = false, nowNanos = 500_000_000L))
        assertEquals(FlowerPullEvent.COMPLETE, pull.update(4, inRange = false, nowNanos = 1_000_000_010L))
        assertEquals(FlowerPullEvent.NONE, pull.update(4, inRange = true, nowNanos = 2_000_000_000L))
    }

    @Test
    fun `deadman cancellation permits a fresh flower pull`() {
        val pull = SelfPlayFlowerPull(reverseDurationNanos = 1_000_000_000L)
        pull.update(4, inRange = true, nowNanos = 0L)
        pull.reset()
        assertFalse(pull.reversing)
        assertEquals(FlowerPullEvent.START_REVERSE, pull.update(4, inRange = true, nowNanos = 10L))
    }
}
