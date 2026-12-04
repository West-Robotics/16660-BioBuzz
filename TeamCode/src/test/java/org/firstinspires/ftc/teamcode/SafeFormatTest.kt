package org.firstinspires.ftc.teamcode

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.Locale

class SafeFormatTest {
    @Test
    fun `valid formatting is unchanged`() {
        assertEquals("50% | J 12 N 7.0", safeFormat("%s | J %.0f N %s", "50%", 12.0, 7.0))
        assertEquals("1.25", safeFormat(Locale.US, "%.2f", 1.25))
        assertEquals("50%", formatCpuPercent(50.0))
        assertEquals("50%", "%.0f%%".fmt(50.0))
    }

    @Test
    fun `illegal conversion returns the exact culprit instead of throwing`() {
        val result = safeFormat("bad %|", 42)
        assertTrue(result.contains("bad %|"))
        assertTrue(result.contains("42"))
        assertTrue(result.contains("UnknownFormatConversionException"))
        assertTrue(result.contains("Conversion = '|'"))
    }

    @Test
    fun `wrong argument type also falls back with diagnostic data`() {
        val result = safeFormat("value %.0f", "not a number")
        assertTrue(result.contains("value %.0f"))
        assertTrue(result.contains("not a number"))
        assertTrue(result.contains("IllegalFormatConversionException"))
    }
}
