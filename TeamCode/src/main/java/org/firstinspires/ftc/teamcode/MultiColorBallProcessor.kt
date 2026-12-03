package org.firstinspires.ftc.teamcode

import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration
import org.firstinspires.ftc.vision.VisionProcessor
import org.firstinspires.ftc.vision.opencv.ColorRange
import org.firstinspires.ftc.vision.opencv.ColorSpace
import org.opencv.core.Core
import org.opencv.core.CvType
import org.opencv.core.Mat
import org.opencv.core.MatOfPoint
import org.opencv.core.MatOfPoint2f
import org.opencv.core.Scalar
import org.opencv.imgproc.Imgproc

/** Shared scalar bounds used by both the legacy ColorRange API and the consolidated processor. */
data class HsvBand(val min: Scalar, val max: Scalar) {
    fun toColorRange(): ColorRange = ColorRange(ColorSpace.HSV, min, max)
}

data class BlobBox(
    val centerX: Double,
    val centerY: Double,
    val width: Double,
    val height: Double,
)

data class ColorBlob(
    val label: String,
    val widthMm: Double,
    val isBall: Boolean,
    val isRobot: Boolean,
    val contourArea: Double,
    val box: BlobBox,
    val contourPixels: DoubleArray,
)

data class ColorBlobSource(
    val label: String,
    val widthMm: Double,
    val isBall: Boolean,
    val isRobot: Boolean,
    val minAreaPx: Double,
    val bands: List<HsvBand>,
)

data class ColorBlobFrame(val captureTimeNanos: Long, val blobs: List<ColorBlob>)

data class BlobProcessingBreakdown(
    val hsvConversionMs: Double,
    val sourceMs: Map<String, Double>,
)

/** One HSV conversion, shared masks, identical contour geometry, and explicit native cleanup. */
class MultiColorBallProcessor(private val sources: List<ColorBlobSource>) : VisionProcessor, AutoCloseable {
    @Volatile
    private var snapshot = ColorBlobFrame(0L, emptyList())

    private val hsv = Mat()
    private val mask = Mat()
    private val secondaryMask = Mat()
    private val hierarchy = Mat()
    private var processingMsEma = 0.0
    private var paint: Paint? = null
    private var closed = false

    @Volatile
    private var captureContours = true

    @Volatile
    private var breakdown = BlobProcessingBreakdown(0.0, emptyMap())

    fun snapshot(): ColorBlobFrame = snapshot

    fun processingMs(): Double = processingMsEma

    fun processingBreakdown(): BlobProcessingBreakdown = breakdown

    fun setContourOverlayEnabled(enabled: Boolean) {
        captureContours = enabled
    }

    override fun init(width: Int, height: Int, calibration: CameraCalibration?) {}

    override fun processFrame(frame: Mat?, captureTimeNanos: Long): Any? {
        val input = frame ?: return null
        val startedNanos = System.nanoTime()
        Imgproc.cvtColor(input, hsv, Imgproc.COLOR_RGB2HSV)
        val conversionMs = (System.nanoTime() - startedNanos) / 1e6
        val sourceTimings = LinkedHashMap<String, Double>()
        val output = ArrayList<ColorBlob>()
        val contours = ArrayList<MatOfPoint>()

        for (source in sources) {
            val sourceStartedNanos = System.nanoTime()
            val sourceOutput = ArrayList<ColorBlob>()
            for ((index, band) in source.bands.withIndex()) {
                val destination = if (index == 0) mask else secondaryMask
                Core.inRange(hsv, band.min, band.max, destination)
                if (index > 0) Core.bitwise_or(mask, secondaryMask, mask)
            }
            try {
                Imgproc.findContours(mask, contours, hierarchy, Imgproc.RETR_EXTERNAL, Imgproc.CHAIN_APPROX_SIMPLE)
                for (contour in contours) {
                    val area = Imgproc.contourArea(contour)
                    if (area >= source.minAreaPx) {
                        val floatContour = MatOfPoint2f()
                        contour.convertTo(floatContour, CvType.CV_32F)
                        val pixels = if (captureContours) {
                            val points = floatContour.toArray()
                            DoubleArray(points.size * 2).also { pixels ->
                                for ((index, point) in points.withIndex()) {
                                    pixels[index * 2] = point.x
                                    pixels[index * 2 + 1] = point.y
                                }
                            }
                        } else {
                            EMPTY_PIXELS
                        }
                        try {
                            val box = Imgproc.minAreaRect(floatContour)
                            sourceOutput.add(
                                ColorBlob(
                                    label = source.label,
                                    widthMm = source.widthMm,
                                    isBall = source.isBall,
                                    isRobot = source.isRobot,
                                    contourArea = area,
                                    box = BlobBox(
                                        centerX = box.center.x,
                                        centerY = box.center.y,
                                        width = box.size.width,
                                        height = box.size.height,
                                    ),
                                    contourPixels = pixels,
                                ),
                            )
                        } finally {
                            floatContour.release()
                        }
                    }
                }
            } finally {
                for (contour in contours) contour.release()
                contours.clear()
            }
            sourceOutput.sortByDescending { it.contourArea }
            output.addAll(sourceOutput)
            sourceTimings[source.label] = (System.nanoTime() - sourceStartedNanos) / 1e6
        }
        snapshot = ColorBlobFrame(captureTimeNanos, output)
        breakdown = BlobProcessingBreakdown(conversionMs, sourceTimings)
        val elapsedMs = (System.nanoTime() - startedNanos) / 1e6
        processingMsEma = if (processingMsEma == 0.0) elapsedMs else 0.9 * processingMsEma + 0.1 * elapsedMs
        return null
    }

    override fun close() {
        if (closed) return
        closed = true
        hsv.release()
        mask.release()
        secondaryMask.release()
        hierarchy.release()
    }

    override fun onDrawFrame(
        canvas: Canvas?,
        onscreenWidth: Int,
        onscreenHeight: Int,
        scaleBmpPxToCanvasPx: Float,
        scaleCanvasDensity: Float,
        userContext: Any?,
    ) {
        if (!captureContours) return
        val c = canvas ?: return
        val p = paint ?: Paint().apply {
            style = Paint.Style.STROKE
            strokeWidth = 3f
            isAntiAlias = true
        }.also { paint = it }
        for (blob in snapshot.blobs) {
            if (blob.isRobot) continue
            p.color = when (blob.label) {
                "Pollen" -> Color.YELLOW
                "Nectar Blue" -> Color.CYAN
                "Nectar Red" -> Color.RED
                else -> Color.GREEN
            }
            val points = blob.contourPixels
            for (index in 0 until points.size - 2 step 2) {
                c.drawLine(
                    (points[index] * scaleBmpPxToCanvasPx).toFloat(),
                    (points[index + 1] * scaleBmpPxToCanvasPx).toFloat(),
                    (points[index + 2] * scaleBmpPxToCanvasPx).toFloat(),
                    (points[index + 3] * scaleBmpPxToCanvasPx).toFloat(),
                    p,
                )
            }
            if (points.size >= 6) {
                val last = points.size - 2
                c.drawLine(
                    (points[last] * scaleBmpPxToCanvasPx).toFloat(),
                    (points[last + 1] * scaleBmpPxToCanvasPx).toFloat(),
                    (points[0] * scaleBmpPxToCanvasPx).toFloat(),
                    (points[1] * scaleBmpPxToCanvasPx).toFloat(),
                    p,
                )
            }
        }
    }

    companion object {
        private val EMPTY_PIXELS = DoubleArray(0)
    }
}
