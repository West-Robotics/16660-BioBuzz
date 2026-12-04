package org.firstinspires.ftc.teamcode

import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Test
import java.io.File
import java.util.IllegalFormatException
import java.util.Locale

/** Audits every production format literal with Java's actual Formatter. */
class FormatStringAuditTest {
    private data class Literal(val file: File, val line: Int, val format: String)

    private val callPatterns = listOf(
        Regex("\"((?:\\\\.|[^\"\\\\])*)\"\\s*\\.\\s*(?:fmt|format)\\s*\\("),
        Regex("(?:safeFormat|String\\.format)\\s*\\(\\s*(?:(?:Locale\\.[A-Za-z_]+|null)\\s*,\\s*)?\"((?:\\\\.|[^\"\\\\])*)\"")
    )
    private val conversionPattern = Regex("%(?:(\\d+)\\$)?([-#+ 0,(<]*)(\\d+)?(?:\\.(\\d+))?([tT]?[a-zA-Z%])")

    @Test
    fun `all production format literals are valid`() {
        val root = sourceRoot()
        val literals = mutableListOf<Literal>()
        root.walkTopDown().filter { it.isFile && it.extension == "kt" }.forEach { file ->
            file.readLines().forEachIndexed { index, line ->
                for (pattern in callPatterns) {
                    for (match in pattern.findAll(line)) {
                        literals.add(Literal(file, index + 1, unescape(match.groupValues[1])))
                    }
                }
            }
        }

        assertTrue("Expected to audit production format strings", literals.size >= 20)
        val failures = literals.mapNotNull { literal ->
            validateFormat(literal.format)?.let { error ->
                "${literal.file.relativeTo(root)}:${literal.line} `${literal.format}` -> $error"
            }
        }
        assertTrue(
            "Invalid production format strings:\n${failures.joinToString("\n")}",
            failures.isEmpty(),
        )
    }

    @Test
    fun `audit detects an illegal conversion`() {
        val error = validateFormat("bad %|")
        assertNotNull(error)
        assertTrue(error!!.contains("UnknownFormatConversionException"))
        assertTrue(error.contains("Conversion = '|'"))
    }

    @Test
    fun `production telemetry always uses literal-safe addText`() {
        val root = sourceRoot()
        val offenders = root.walkTopDown()
            .filter { it.isFile && it.extension == "kt" && it.name != "TelemetryText.kt" }
            .flatMap { file ->
                file.readLines().mapIndexedNotNull { index, line ->
                    if (line.contains(".addData(")) "${file.relativeTo(root)}:${index + 1}" else null
                }
            }.toList()
        assertTrue(
            "Direct addData calls can format a String twice:\n${offenders.joinToString("\n")}",
            offenders.isEmpty(),
        )
    }

    private fun sourceRoot(): File = listOf(File("TeamCode/src/main/java"), File("src/main/java"))
        .firstOrNull { it.isDirectory }
        ?: error("Could not locate TeamCode/src/main/java from ${File(".").absolutePath}")

    private fun validateFormat(format: String): String? {
        val args = mutableListOf<Any?>()
        var previous: Any? = null
        for (match in conversionPattern.findAll(format)) {
            val token = match.value
            val conversion = token.last()
            if (conversion == '%' || conversion == 'n') continue
            val isDate = token.length >= 2 && (token[token.length - 2] == 't' || token[token.length - 2] == 'T')
            val value: Any? = when {
                isDate || token[token.length - 2] == 't' || token[token.length - 2] == 'T' -> 0L
                conversion == 'd' || conversion == 'o' || conversion == 'x' || conversion == 'X' || conversion == 'c' || conversion == 'C' -> 1
                conversion == 'f' || conversion == 'e' || conversion == 'E' || conversion == 'g' || conversion == 'G' || conversion == 'a' || conversion == 'A' -> 1.0
                conversion == 'b' || conversion == 'B' -> true
                else -> "x"
            }
            val explicitIndex = match.groupValues[1].toIntOrNull()
            val reusesPrevious = match.groupValues[2].contains('<')
            if (reusesPrevious) {
                if (previous == null) return "No previous argument available for $token"
                args.add(previous)
            } else if (explicitIndex != null) {
                while (args.size < explicitIndex) args.add("x")
                args[explicitIndex - 1] = value
            } else {
                args.add(value)
            }
            previous = value
        }
        return try {
            String.format(Locale.US, format, *args.toTypedArray())
            null
        } catch (error: IllegalFormatException) {
            "${error.javaClass.simpleName}: ${error.message}"
        }
    }

    private fun unescape(raw: String): String = raw
        .replace("\\\"", "\"")
        .replace("\\n", "\n")
        .replace("\\r", "\r")
        .replace("\\t", "\t")
        .replace("\\\\", "\\")
}
