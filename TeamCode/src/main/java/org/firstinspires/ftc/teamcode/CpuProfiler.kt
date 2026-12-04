package org.firstinspires.ftc.teamcode

import java.io.File

internal data class ThreadCpuSnapshot(
    val threadId: Int,
    val name: String,
    val cpuPercent: Double?,
)

internal data class CpuSnapshot(
    val hasBaseline: Boolean,
    val processCpuPercent: Double?,
    val threads: List<ThreadCpuSnapshot>,
    val javaHeapMb: Double,
    val nativeHeapMb: Double?,
)

/** Low-overhead process/thread CPU deltas from the Control Hub's Linux procfs. */
internal class ProcfsCpuProfiler(
    private val procRoot: File = File("/proc/self"),
    private val nowNanos: () -> Long = System::nanoTime,
    private val nativeHeapBytes: () -> Long? = { null },
) {
    private data class Stat(val threadId: Int, val name: String, val ticks: Long)

    private var previousTimeNanos = 0L
    private var previousProcessTicks = 0L
    private var previousThreads = emptyMap<Int, Stat>()

    fun sample(): CpuSnapshot? {
        val process = readStat(File(procRoot, "stat")) ?: return null
        val taskDir = File(procRoot, "task")
        val currentThreads = taskDir.listFiles()?.mapNotNull { readStat(File(it, "stat")) }?.associateBy { it.threadId }
            ?: return null
        val now = nowNanos()
        val elapsed = now - previousTimeNanos
        val hasBaseline = previousTimeNanos != 0L && elapsed > 0L
        val processPercent = if (hasBaseline) {
            cpuPercent(process.ticks - previousProcessTicks, elapsed)
        } else {
            null
        }
        val threads = currentThreads.values.map { current ->
            val previousTicks = previousThreads[current.threadId]?.ticks
            ThreadCpuSnapshot(
                threadId = current.threadId,
                name = current.name,
                cpuPercent = if (hasBaseline && previousTicks != null) {
                    cpuPercent(current.ticks - previousTicks, elapsed)
                } else {
                    null
                },
            )
        }.sortedByDescending { it.cpuPercent ?: -1.0 }

        previousTimeNanos = now
        previousProcessTicks = process.ticks
        previousThreads = currentThreads
        val runtime = Runtime.getRuntime()
        val nativeMb = try {
            nativeHeapBytes()?.let { it / (1024.0 * 1024.0) }
        } catch (_: Exception) {
            null
        }
        return CpuSnapshot(
            hasBaseline = hasBaseline,
            processCpuPercent = processPercent,
            threads = threads,
            javaHeapMb = (runtime.totalMemory() - runtime.freeMemory()) / (1024.0 * 1024.0),
            nativeHeapMb = nativeMb,
        )
    }

    private fun cpuPercent(deltaTicks: Long, elapsedNanos: Long): Double =
        (deltaTicks.coerceAtLeast(0L) * 1e9 * 100.0 / (100.0 * elapsedNanos)).coerceAtLeast(0.0)

    private fun readStat(file: File): Stat? {
        return try {
            val text = file.readText().trim()
            val open = text.indexOf('(')
            val close = text.lastIndexOf(')')
            if (open < 0 || close <= open) return null
            val id = text.substringBefore(' ').toInt()
            val name = text.substring(open + 1, close)
            val fields = text.substring(close + 2).split(' ').filter { it.isNotEmpty() }
            val userTicks = fields.getOrNull(11)?.toLongOrNull() ?: return null
            val systemTicks = fields.getOrNull(12)?.toLongOrNull() ?: return null
            Stat(id, name, userTicks + systemTicks)
        } catch (_: Exception) {
            null
        }
    }
}

internal fun formatCpuPercent(percent: Double?): String = percent?.let { "%.0f%%".format(it) } ?: "warmup"
