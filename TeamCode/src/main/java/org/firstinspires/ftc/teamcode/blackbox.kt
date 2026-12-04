package org.firstinspires.ftc.teamcode

/**
 * ============ BLACK BOX — passive full-match recorder + frame capture ============
 *
 * One merged home for the recorder pair (was the blackbox/ package):
 *  * [BlackBox]           — JSON-lines state log on the Robot Controller
 *  * [FrameGrabProcessor] — subsampled JPEG frames from both cameras
 *
 * Legality posture: 100% passive, 100% onboard, no new hardware — see
 * docs/LEGALITY-REVIEW.md.
 */

import android.content.Context
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration
import org.firstinspires.ftc.vision.VisionProcessor
import org.json.JSONObject
import org.opencv.core.Mat
import org.opencv.imgcodecs.Imgcodecs
import org.opencv.imgproc.Imgproc
import java.io.BufferedWriter
import java.io.File
import java.io.FileWriter


/**
 * ============ BLACK BOX — passive full-match data recorder ============
 *
 * Writes one JSON-lines file (state.jsonl) plus JPEG frame folders per OpMode
 * run to the ROBOT CONTROLLER's own external storage. One line = one record:
 * pose, vision sightings, world-model tracks, planner decisions, flywheel
 * RPMs, motor currents, battery voltage, gamepad inputs, events. The
 * FrameGrabProcessor adds timestamped JPEG frames from BOTH robot cameras.
 *
 * LEGALITY POSTURE (see docs/LEGALITY-REVIEW.md):
 *  * 100% PASSIVE — reads state, never influences control.
 *  * 100% ONBOARD — writes only to the Robot Controller's storage; no
 *    streaming, no radio, no internet, nothing leaves the robot mid-match.
 *  * No new hardware — uses the two cameras that are already attached to the
 *    Robot Controller for the vision stack.
 * After the match, copy `blackbox/` off the phone over USB and run
 * tools/blackbox_builder.py on a computer.
 *
 * Files land in: /sdcard/Android/data/<rc-app>/files/blackbox/<label>_<ts>/
 */
object BlackBox {

    /** True while a recording session is active. Cheap to poll from anywhere. */
    @Volatile
    var active = false
        private set

    private data class LogLine(val text: String = "", val flush: Boolean = false, val stop: Boolean = false)
    private class LogSession(
        val writer: BufferedWriter,
        val queue: java.util.concurrent.ArrayBlockingQueue<LogLine>,
        @Volatile var accepting: Boolean = true,
    )

    private var logSession: LogSession? = null
    private var sessionDir: File? = null
    private val frameDirs = HashMap<String, File>()
    private var logThread: Thread? = null
    private var droppedLines = 0L

    /** Approximate bytes written by frame JPEGs this session (budget guard). */
    @Volatile
    var frameBytesSaved = 0L
        private set

    /**
     * Starts a new session. Call once at the top of runOpMode().
     * [label] names the folder, e.g. "teleop" / "auto" / "selfplay".
     * Returns false (and does nothing) when BLACKBOX_ENABLED is false or
     * storage is unavailable.
     */
    @Synchronized
    fun start(context: Context, label: String): Boolean {
        if (!BLACKBOX_ENABLED) return false
        stop()
        return try {
            val root = File(context.getExternalFilesDir(null) ?: context.filesDir, "blackbox")
            root.mkdirs()
            val dir = File(root, "${label}_${System.currentTimeMillis()}")
            dir.mkdirs()
            sessionDir = dir
            val session = LogSession(
                BufferedWriter(FileWriter(File(dir, "state.jsonl"))),
                java.util.concurrent.ArrayBlockingQueue(4096),
            )
            logSession = session
            logThread = Thread({ writeLogLoop(session) }, "BlackBox-state-writer").apply {
                isDaemon = true
                priority = Thread.NORM_PRIORITY - 1
                start()
            }
            active = true
            frameBytesSaved = 0
            event("session_start", "label" to label, "version" to 1)
            true
        } catch (_: Exception) {
            active = false
            try {
                logSession?.writer?.close()
            } catch (_: Exception) {
            }
            logSession = null
            false
        }
    }

    /**
     * Appends one state line. Values must be JSON-friendly primitives or
     * nested Maps/Lists. JSON is queued to one background writer so disk latency
     * never blocks the OpMode or camera threads. A full queue drops state lines
     * rather than stalling the robot; event flush ordering is preserved.
     */
    fun log(vararg fields: Pair<String, Any?>) {
        enqueue(flush = false, fields = fields)
    }

    /** A state line tagged with an event type — phase changes, shots, jams... */
    fun event(type: String, vararg fields: Pair<String, Any?>) {
        val eventFields = arrayOf("event" to type, *fields)
        enqueue(flush = true, fields = eventFields)
    }

    @Synchronized
    private fun enqueue(flush: Boolean, fields: Array<out Pair<String, Any?>>) {
        val session = logSession ?: return
        if (!active || !session.accepting) return
        try {
            val o = JSONObject()
            o.put("t", System.currentTimeMillis())
            o.put("tn", System.nanoTime())
            for ((k, v) in fields) o.put(k, v)
            if (!session.queue.offer(LogLine(o.toString() + "\n", flush))) droppedLines++
        } catch (_: Exception) {
            droppedLines++
        }
    }

    private fun writeLogLoop(session: LogSession) {
        val w = session.writer
        try {
            var linesSinceFlush = 0
            while (true) {
                val line = session.queue.take()
                if (line.stop) break
                try {
                    w.write(line.text)
                    if (line.flush || ++linesSinceFlush >= 20) {
                        w.flush()
                        linesSinceFlush = 0
                    }
                } catch (_: Exception) {
                    droppedLines++
                }
            }
        } catch (_: InterruptedException) {
            Thread.currentThread().interrupt()
        } finally {
            try {
                w.flush()
                w.close()
            } catch (_: Exception) {
            }
        }
    }

    /** Session folder for one camera's frames, or null when inactive. */
    @Synchronized
    fun framesDirFor(camera: String): File? {
        if (!active) return null
        val dir = sessionDir ?: return null
        return frameDirs.getOrPut(camera) {
            File(File(dir, "frames"), camera).apply { mkdirs() }
        }
    }

    /** False once the frame budget is exhausted (state lines keep logging). */
    fun frameBudgetAvailable(): Boolean =
        active && frameBytesSaved < BLACKBOX_MAX_SESSION_MB * 1024.0 * 1024.0

    /** Called by FrameGrabProcessor after a successful JPEG write. */
    @Synchronized
    fun noteFrame(camera: String, file: String, captureNanos: Long, bytes: Int) {
        frameBytesSaved += bytes
        log("frame" to camera, "file" to file, "captureNanos" to captureNanos)
    }

    /** Ends the session and flushes everything to disk. Call in finally {}. */
    @Synchronized
    fun stop() {
        val session = logSession
        if (!active && session == null) {
            sessionDir = null
            frameDirs.clear()
            return
        }
        active = false
        session?.accepting = false
        try {
            val stopQueued = session?.queue?.offer(
                LogLine(stop = true), 2, java.util.concurrent.TimeUnit.SECONDS,
            ) == true
            if (stopQueued) {
                logThread?.join(5000)
            } else {
                logThread?.interrupt()
            }
            if (logThread?.isAlive == true) logThread?.interrupt()
        } catch (_: InterruptedException) {
            Thread.currentThread().interrupt()
        }
        logThread = null
        logSession = null
        if (droppedLines > 0) {
            try {
                sessionDir?.let { File(it, "DROPPED_LINES.txt").writeText("$droppedLines\n") }
            } catch (_: Exception) {
            }
        }
        sessionDir = null
        frameDirs.clear()
        droppedLines = 0
    }
}


/**
 * Attaches to a VisionPortal alongside the normal vision processors and saves
 * subsampled JPEG frames from the raw camera stream to the Black Box session.
 * The frames are the EXACT images the vision stack saw — timestamps
 * (captureNanos) match the state.jsonl lines, so a computer can replay what
 * the robot "was thinking" frame by frame.
 *
 * Cost control: BLACKBOX_FRAME_CAPTURE_FPS per camera (default 5) and the session
 * MB budget in globals.kt. A bounded worker per camera owns JPEG encoding and
 * disk I/O; if it falls behind, capture frames are dropped instead of blocking
 * the vision thread.
 */
class FrameGrabProcessor(private val camera: String) : VisionProcessor, AutoCloseable {

    @Volatile
    var enabled = true

    private val rateGate = RateGate((1e9 / BLACKBOX_FRAME_CAPTURE_FPS).toLong())
    private var frameCount = 0
    private val queueLock = Object()
    private var pending: Capture? = null
    private var recycledFrame: Mat? = null
    private var bgrFrame: Mat? = null
    private var worker: Thread? = null
    private var bgrReleased = false

    @Volatile
    private var closed = false

    private data class Capture(
        val rgba: Mat,
        val dir: File,
        val name: String,
        val captureNanos: Long,
    )

    override fun init(width: Int, height: Int, calibration: CameraCalibration?) {
        if (worker == null) {
            worker = Thread({ writeLoop() }, "BlackBox-$camera-JPEG").apply {
                isDaemon = true
                priority = Thread.NORM_PRIORITY - 1
                start()
            }
        }
    }

    override fun processFrame(frame: Mat?, captureTimeNanos: Long): Any? {
        val f = frame ?: return null
        if (closed || !enabled || !BlackBox.active) return null
        if (!rateGate.isDue(captureTimeNanos)) return null
        synchronized(queueLock) {
            if (pending != null) return null
        }
        val dir = BlackBox.framesDirFor(camera) ?: return null
        if (!BlackBox.frameBudgetAvailable()) return null

        synchronized(queueLock) {
            if (closed || pending != null) return null
            val copy = recycledFrame?.also { recycledFrame = null } ?: Mat()
            try {
                f.copyTo(copy)
            } catch (_: Exception) {
                copy.release()
                return null
            }
            pending = Capture(copy, dir, "frame_%06d.jpg".format(++frameCount), captureTimeNanos)
            rateGate.markAccepted(captureTimeNanos)
            queueLock.notifyAll()
        }
        return null
    }

    private fun writeLoop() {
        try {
            while (true) {
            val capture = synchronized(queueLock) {
                while (pending == null && !closed) queueLock.wait()
                if (closed) return@synchronized null
                pending.also { pending = null }
            } ?: break

            try {
                val bgr = bgrFrame ?: Mat().also { bgrFrame = it }
                Imgproc.cvtColor(capture.rgba, bgr, Imgproc.COLOR_RGBA2BGR)
                val out = File(capture.dir, capture.name)
                if (Imgcodecs.imwrite(out.absolutePath, bgr) && !closed) {
                    BlackBox.noteFrame(camera, capture.name, capture.captureNanos, out.length().toInt())
                }
            } catch (_: Exception) {
            } finally {
                recycle(capture.rgba)
            }
            }
        } finally {
            releaseBgr()
        }
    }

    private fun releaseBgr() {
        synchronized(queueLock) {
            if (bgrReleased) return
            bgrReleased = true
        }
        bgrFrame?.release()
        bgrFrame = null
    }

    private fun recycle(frame: Mat) {
        synchronized(queueLock) {
            if (!closed && recycledFrame == null) {
                recycledFrame = frame
                return
            }
        }
        frame.release()
    }

    override fun close() {
        val thread = synchronized(queueLock) {
            if (!closed) {
                closed = true
                pending?.rgba?.release()
                pending = null
                recycledFrame?.release()
                recycledFrame = null
                queueLock.notifyAll()
            }
            worker
        }
        if (thread == null) {
            releaseBgr()
            return
        }
        thread.join(2000)
        if (!thread.isAlive) worker = null
    }

    override fun onDrawFrame(
        canvas: android.graphics.Canvas?,
        onscreenWidth: Int,
        onscreenHeight: Int,
        scaleBmpPxToCanvasPx: Float,
        scaleCanvasDensity: Float,
        userContext: Any?,
    ) {
    }
}
/**
 * SUPERHUMAN-ONLY: dumps the core [WorldModel]'s snapshot to the Black Box
 * (~10 Hz). The core class stays Black-Box-free (identical to master); the
 * branch adds the logging as an extension so every call site is unchanged.
 */
private val worldModelLogGate = RateGate((1e9 / BLACKBOX_STATE_LOG_HZ).toLong())

fun WorldModel.logToBlackBox() {
    if (!BlackBox.active || !worldModelLogGate.tryAcquire(System.nanoTime())) return
    BlackBox.log(*(listOf("record" to "wm") + logPayload().map { (k, v) -> k to v }).toTypedArray())
}
