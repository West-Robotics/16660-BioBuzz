package org.firstinspires.ftc.teamcode.vision

import org.junit.Assert.assertArrayEquals
import org.junit.Test

class PreviewIdsTest {
    @Test
    fun `null or incomplete IDs disable previews without array access failures`() {
        assertArrayEquals(IntArray(2) { 0 }, safePreviewIds(null))
        assertArrayEquals(IntArray(2) { 0 }, safePreviewIds(IntArray(0)))
        assertArrayEquals(IntArray(2) { 0 }, safePreviewIds(intArrayOf(7)))
    }

    @Test
    fun `zero or duplicate IDs are rejected`() {
        assertArrayEquals(IntArray(2) { 0 }, safePreviewIds(intArrayOf(0, 3)))
        assertArrayEquals(IntArray(2) { 0 }, safePreviewIds(intArrayOf(4, 0)))
        assertArrayEquals(IntArray(2) { 0 }, safePreviewIds(intArrayOf(4, 4)))
    }

    @Test
    fun `distinct nonzero IDs remain enabled`() {
        val ids = intArrayOf(3, 7)
        assertArrayEquals(ids, safePreviewIds(ids))
    }
}
