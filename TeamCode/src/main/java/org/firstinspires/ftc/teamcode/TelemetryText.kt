package org.firstinspires.ftc.teamcode

import org.firstinspires.ftc.robotcore.external.Telemetry

/** Wrapper to force Object overload in telemetry, preventing String from being re-interpreted as format.
 *  Overrides equals() to be compatible with String comparison in tests. */
private class LiteralString(val content: String) {
    override fun toString() = content
    override fun equals(other: Any?): Boolean = when (other) {
        is String -> content == other
        is LiteralString -> content == other.content
        else -> false
    }
    override fun hashCode(): Int = content.hashCode()
}

/** Converts String to LiteralString wrapper to prevent telemetry format errors. */
private fun literal(s: String?) = s?.let { LiteralString(it) }

/** Displays a value literally instead of letting a String become a second format string.
 *  Wraps String values to force Object overload and prevent re-formatting by FTC SDK. */
internal fun Telemetry.addText(caption: String, value: Any?) {
    val safeValue = when (value) {
        null -> "null"
        is String -> LiteralString(value)
        else -> value
    }
    addData(caption, safeValue)
}

/** Deliberately uses native format behavior with argument substitution. */
internal fun Telemetry.addFormatted(caption: String, format: String, vararg args: Any?) {
    addData(caption, format, *args)
}
