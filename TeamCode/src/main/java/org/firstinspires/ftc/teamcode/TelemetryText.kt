package org.firstinspires.ftc.teamcode

import org.firstinspires.ftc.robotcore.external.Telemetry

/** Displays a value literally instead of letting a String become a second format string. */
internal fun Telemetry.addText(caption: String, value: Any?) {
    addData(caption, value ?: "null")
}

internal fun Telemetry.addFormatted(caption: String, format: String, vararg args: Any?) {
    addData(caption, format, *args)
}
