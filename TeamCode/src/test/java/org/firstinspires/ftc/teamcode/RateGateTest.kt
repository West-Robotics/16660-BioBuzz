package org.firstinspires.ftc.teamcode

import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class RateGateTest {
    @Test
    fun `first frame and exact interval are accepted`() {
        val gate = RateGate(100)
        assertTrue(gate.isDue(1_000))
        gate.markAccepted(1_000)
        assertFalse(gate.isDue(1_099))
        assertTrue(gate.isDue(1_100))
    }

    @Test
    fun `rejected work does not advance the gate`() {
        val gate = RateGate(100)
        gate.markAccepted(1_000)
        assertFalse(gate.tryAcquire(1_050))
        assertFalse(gate.isDue(1_099))
        assertTrue(gate.tryAcquire(1_100))
        assertFalse(gate.isDue(1_150))
    }

    @Test
    fun `older capture timestamps cannot move time backward`() {
        val gate = RateGate(100)
        gate.markAccepted(2_000)
        assertFalse(gate.isDue(1_000))
        assertTrue(gate.isDue(2_100))
    }
}
