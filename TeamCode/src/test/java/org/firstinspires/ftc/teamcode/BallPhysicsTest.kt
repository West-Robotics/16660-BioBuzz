package org.firstinspires.ftc.teamcode

import org.junit.Assert.assertEquals
import org.junit.Test

class BallPhysicsTest {
    @Test
    fun `rolling ball follows exact stopping distance`() {
        val speed = 100.0
        val deceleration = 40.0
        val state = BallPhysics.roll(10.0, 20.0, speed, 0.0, 10.0, deceleration)
        assertEquals(10.0 + speed * speed / (2.0 * deceleration), state.xCm, 1e-9)
        assertEquals(20.0, state.yCm, 1e-9)
        assertEquals(0.0, state.speedCmPerSec, 1e-9)
    }

    @Test
    fun `partial rollout preserves direction and reduces speed`() {
        val state = BallPhysics.roll(0.0, 0.0, 60.0, 80.0, 0.5, 40.0)
        assertEquals(27.0, state.xCm, 1e-9)
        assertEquals(36.0, state.yCm, 1e-9)
        assertEquals(48.0, state.velocityXCmPerSec, 1e-9)
        assertEquals(64.0, state.velocityYCmPerSec, 1e-9)
    }

    @Test
    fun `stationary ball and negative time do not move`() {
        val state = BallPhysics.roll(3.0, 4.0, 0.0, 0.0, 5.0)
        assertEquals(3.0, state.xCm, 1e-9)
        assertEquals(4.0, state.yCm, 1e-9)
        assertEquals(3.0, BallPhysics.roll(3.0, 4.0, 10.0, 0.0, -1.0).xCm, 1e-9)
    }
}
