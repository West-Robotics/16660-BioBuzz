package org.firstinspires.ftc.teamcode

import org.firstinspires.ftc.robotcore.external.Telemetry
import org.junit.Assert.assertEquals
import org.junit.Test
import java.lang.reflect.Method
import java.lang.reflect.Proxy

class TelemetryTextTest {
    private data class Call(val method: Method, val args: Array<Any?>)

    private fun recordingTelemetry(): Pair<Telemetry, List<Call>> {
        val calls = mutableListOf<Call>()
        val telemetry = Proxy.newProxyInstance(
            Telemetry::class.java.classLoader,
            arrayOf(Telemetry::class.java),
        ) { _, method, args ->
            if (method.name == "addData") calls.add(Call(method, args))
            null
        } as Telemetry
        return telemetry to calls
    }

    @Test
    fun `formatted strings use object overload and stay literal`() {
        val (telemetry, calls) = recordingTelemetry()
        val value = "50% | J 12 N 7.0"
        telemetry.addText("CPU / heap MB", value)
        val call = calls.single()
        assertEquals(Any::class.java, call.method.parameterTypes[1])
        assertEquals(value, call.args[1])
    }

    @Test
    fun `intentional formatted calls preserve native format arguments`() {
        val (telemetry, calls) = recordingTelemetry()
        telemetry.addFormatted("distance", "%.0f cm", 12.0)
        val call = calls.single()
        assertEquals(String::class.java, call.method.parameterTypes[1])
        assertEquals("%.0f cm", call.args[1])
        assertEquals(12.0, (call.args[2] as Array<Any?>)[0])
    }

    @Test
    fun `numeric and null values also use object overload`() {
        val (telemetry, calls) = recordingTelemetry()
        telemetry.addText("answer", 42)
        telemetry.addText("missing", null)
        assertEquals(2, calls.size)
        calls.forEach { assertEquals(Any::class.java, it.method.parameterTypes[1]) }
        assertEquals(42, calls[0].args[1])
        assertEquals("null", calls[1].args[1])
    }
}
