package org.firstinspires.ftc.teamcode

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import org.junit.rules.TemporaryFolder
import java.io.File

class CpuProfilerTest {
    @get:Rule
    val temp = TemporaryFolder()

    private var now = 1_000_000_000L

    private fun writeStat(file: File, pid: Int, name: String, ticks: Long) {
        val fields = listOf("R") + List(10) { "0" } + listOf(ticks.toString(), "0", "0")
        file.writeText("$pid ($name) ${fields.joinToString(" ")}")
    }

    private fun installProcess(ticks: Long, mainTicks: Long, cameraTicks: Long, includeCamera: Boolean = true) {
        writeStat(File(temp.root, "stat"), 123, "robotcontroller", ticks)
        val task = File(temp.root, "task")
        File(task, "123").mkdirs()
        writeStat(File(task, "123/stat"), 123, "main", mainTicks)
        if (includeCamera) {
            File(task, "456").mkdirs()
            writeStat(File(task, "456/stat"), 456, "Vision Portal", cameraTicks)
        }
    }

    @Test
    fun `process and thread percentages come from procfs deltas`() {
        installProcess(1_000, 500, 300)
        val profiler = ProcfsCpuProfiler(temp.root, { now })
        val first = profiler.sample()!!
        assertFalse(first.hasBaseline)
        assertNull(first.processCpuPercent)
        assertTrue(first.threads.all { it.cpuPercent == null })

        now += 1_000_000_000L
        installProcess(1_100, 550, 350)
        val snapshot = profiler.sample()!!
        assertTrue(snapshot.hasBaseline)
        assertEquals(100.0, snapshot.processCpuPercent!!, 0.001)
        assertEquals(50.0, snapshot.threads[0].cpuPercent!!, 0.001)
        assertEquals(50.0, snapshot.threads[1].cpuPercent!!, 0.001)
        assertTrue(snapshot.threads.any { it.name == "Vision Portal" })
    }

    @Test
    fun `new threads warm up before reporting a percentage`() {
        installProcess(100, 50, 0, includeCamera = false)
        val profiler = ProcfsCpuProfiler(temp.root, { now })
        profiler.sample()

        now += 1_000_000_000L
        installProcess(150, 75, 25)
        val second = profiler.sample()!!
        assertEquals(50.0, second.processCpuPercent!!, 0.001)
        assertEquals(25.0, second.threads.first { it.name == "main" }.cpuPercent!!, 0.001)
        assertNull(second.threads.first { it.name == "Vision Portal" }.cpuPercent)

        now += 1_000_000_000L
        installProcess(200, 100, 75)
        val third = profiler.sample()!!
        assertEquals(50.0, third.threads.first { it.name == "Vision Portal" }.cpuPercent!!, 0.001)
    }

    @Test
    fun `missing or malformed procfs data fails without throwing`() {
        val profiler = ProcfsCpuProfiler(temp.root, { now })
        assertNull(profiler.sample())
        File(temp.root, "stat").writeText("not a stat file")
        assertNull(profiler.sample())
    }
}
