package org.firstinspires.ftc.teamcode

import java.util.IllegalFormatException
import java.util.Locale

/** Formats telemetry without allowing one bad conversion to kill an OpMode. */
internal fun safeFormat(format: String, vararg args: Any?): String = safeFormat(null, format, *args)

internal fun safeFormat(locale: Locale?, format: String, vararg args: Any?): String {
    return try {
        String.format(locale ?: Locale.getDefault(), format, *args)
    } catch (error: IllegalFormatException) {
        val arguments = args.contentToString()
        runCatching {
            BlackBox.event(
                "format_error",
                "format" to format,
                "args" to arguments,
                "error" to error.toString(),
            )
        }
        "$format | args=$arguments | ${error.javaClass.simpleName}: ${error.message}"
    }
}

internal fun String.fmt(vararg args: Any?): String = safeFormat(null, this, *args)
