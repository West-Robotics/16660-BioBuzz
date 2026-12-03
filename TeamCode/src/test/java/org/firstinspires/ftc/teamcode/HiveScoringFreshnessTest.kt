package org.firstinspires.ftc.teamcode

import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class HiveScoringFreshnessTest {
    @Test
    fun `pre-enable detections are rejected even when otherwise fresh`() {
        assertFalse(aprilTagCaptureIsFresh(900, 1_000, 1_050, 500))
        assertTrue(aprilTagCaptureIsFresh(1_000, 1_000, 1_050, 500))
        assertTrue(aprilTagCaptureIsFresh(1_025, 1_000, 1_050, 500))
    }

    @Test
    fun `age limit is inclusive and future frames are rejected`() {
        assertTrue(aprilTagCaptureIsFresh(1_000, 0, 1_500, 500))
        assertFalse(aprilTagCaptureIsFresh(999, 0, 1_500, 500))
        assertFalse(aprilTagCaptureIsFresh(1_501, 0, 1_500, 500))
    }
}
