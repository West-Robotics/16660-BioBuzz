package org.firstinspires.ftc.teamcode.nativeapi;

import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import java.io.File;
import java.io.FileInputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.FloatBuffer;
import java.nio.MappedByteBuffer;
import java.nio.channels.FileChannel;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;
import java.util.Objects;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.atomic.AtomicInteger;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.core.Mat;
import org.opencv.core.Size;
import org.opencv.imgproc.Imgproc;
import org.tensorflow.lite.DataType;
import org.tensorflow.lite.Interpreter;
import org.tensorflow.lite.Tensor;

/**
 * TFLite execution boundary for the existing front-camera ball detector.
 *
 * <p>The camera thread only resizes and hands off RGBA pixels. One bounded worker executes the
 * same float-I/O model and decode as the legacy detector. Fusion, targeting, and all other
 * decisions remain native-side. The latest successful immutable snapshot is republished on every
 * input batch with its original camera capture timestamp.
 */
public final class NativeNeural implements VisionProcessor, AutoCloseable {
    public static final String MODEL_FILE = "nn/ball_detector.tflite";

    private static final String[] LABELS = {"Pollen", "Nectar Blue", "Nectar Red", "Flower"};
    private static final long INFERENCE_INTERVAL_NANOS = 333_333_333L; // 3 Hz
    private static final long FRESH_WINDOW_NANOS = 600_000_000L;
    private static final double DETECT_CONFIDENCE = 0.45;
    private static final double DETECT_IOU = 0.45;
    private static final int MAX_DETECTIONS = 12;
    private static final int MAX_INPUT_ERRORS = 32;
    private static final char FIELD_SEPARATOR = '\u001f';

    private static final Comparator<double[]> DESCENDING_CONFIDENCE =
            new Comparator<double[]>() {
                @Override
                public int compare(double[] left, double[] right) {
                    return Double.compare(right[4], left[4]);
                }
            };

    private final Object queueLock = new Object();
    private final Object frameLock = new Object();
    private final ArrayDeque<byte[]> bufferPool = new ArrayDeque<>();
    private final ArrayBlockingQueue<String> inputErrors =
            new ArrayBlockingQueue<>(MAX_INPUT_ERRORS);
    private final AtomicInteger droppedFrames = new AtomicInteger();
    private final Paint boxPaint = new Paint();
    private final Paint textPaint = new Paint();

    private volatile Interpreter interpreter;
    private volatile boolean closed;
    private volatile double inferenceMsEma;
    private volatile Snapshot latestSnapshot;

    private int inputWidth;
    private int inputHeight;
    private ByteBuffer inputBuffer;
    private FloatBuffer inputFloatBuffer;
    private float[] floatPixels;
    private float[][][] output;

    // resized is accessed only while holding frameLock, including during close().
    private Mat resized;

    // All remaining mutable execution/queue state is accessed under queueLock unless noted.
    private PendingFrame pending;
    private Thread worker;
    private boolean resourcesReleased;
    private boolean hasAcceptedFrame;
    private long lastAcceptedNanos;

    // These two deduplication markers are each confined to one producer thread.
    private String lastFrameError;
    private String lastInferenceError;

    public NativeNeural(Context context) {
        Objects.requireNonNull(context, "context");
        boxPaint.setColor(Color.rgb(0, 200, 255));
        boxPaint.setAntiAlias(true);
        boxPaint.setStyle(Paint.Style.STROKE);
        boxPaint.setStrokeWidth(3.0f);
        boxPaint.setTextSize(24.0f);
        textPaint.setColor(Color.rgb(0, 200, 255));
        textPaint.setTextSize(22.0f);
        textPaint.setStyle(Paint.Style.FILL);

        final File modelFile;
        try {
            File external = context.getExternalFilesDir(null);
            File base = external != null ? external : context.getFilesDir();
            modelFile = new File(base, MODEL_FILE);
            if (!modelFile.isFile()) {
                reportAdapterError("neural model: no model file: " + modelFile.getAbsolutePath());
                return;
            }
        } catch (RuntimeException error) {
            reportAdapterError("neural model storage", error);
            return;
        }

        Interpreter candidate = null;
        try (FileInputStream stream = new FileInputStream(modelFile);
                FileChannel channel = stream.getChannel()) {
            MappedByteBuffer model =
                    channel.map(FileChannel.MapMode.READ_ONLY, 0L, modelFile.length());
            Interpreter.Options options = new Interpreter.Options();
            options.setNumThreads(1);
            candidate = new Interpreter(model, options);
            initializeTensors(candidate);
            synchronized (queueLock) {
                int rgbaBytes = Math.multiplyExact(Math.multiplyExact(inputWidth, inputHeight), 4);
                bufferPool.addLast(new byte[rgbaBytes]);
                bufferPool.addLast(new byte[rgbaBytes]);
            }
            synchronized (frameLock) {
                resized = new Mat();
            }
            interpreter = candidate;
            candidate = null;
        } catch (Exception error) {
            reportAdapterError("neural model " + modelFile.getAbsolutePath(), error);
            clearTensorState();
        } finally {
            if (candidate != null) {
                try {
                    candidate.close();
                } catch (RuntimeException error) {
                    reportAdapterError("close incompatible neural model", error);
                }
            }
        }
    }

    /** Returns whether a compatible model is loaded and has not been released. */
    public boolean isLoaded() {
        return interpreter != null && !closed;
    }

    /** Legacy-style telemetry: exponential moving average of successful inference time. */
    public double inferenceMs() {
        return inferenceMsEma;
    }

    /** Legacy-style telemetry: frames dropped because inference or both pixel buffers were busy. */
    public int droppedFrames() {
        return droppedFrames.get();
    }

    /**
     * Returns the latest successful inference, or {@code null} if inference has never succeeded.
     * The returned object and its detections are immutable and safe to retain across threads.
     */
    public Snapshot latestSnapshot() {
        return latestSnapshot;
    }

    @Override
    public void init(int width, int height, CameraCalibration calibration) {
        synchronized (queueLock) {
            if (closed || worker != null || interpreter == null) {
                return;
            }
            Thread thread = new Thread(this::inferenceLoop, "BallDetector-TFLite");
            thread.setDaemon(true);
            thread.setPriority(Thread.NORM_PRIORITY - 1);
            worker = thread;
            try {
                thread.start();
            } catch (RuntimeException error) {
                worker = null;
                reportAdapterError("start neural worker", error);
            }
        }
    }

    @Override
    public Object processFrame(Mat frame, long captureTimeNanos) {
        if (closed || interpreter == null || frame == null || frame.empty()) {
            return null;
        }

        final byte[] bytes;
        synchronized (queueLock) {
            if (closed || interpreter == null) {
                return null;
            }
            if (!isRateDue(captureTimeNanos)) {
                return null;
            }
            if (pending != null || bufferPool.isEmpty()) {
                droppedFrames.incrementAndGet();
                return null;
            }
            bytes = bufferPool.removeFirst();
        }

        boolean handedOff = false;
        try {
            synchronized (frameLock) {
                if (closed || resized == null) {
                    return null;
                }
                if (frame.channels() != 4) {
                    throw new IllegalArgumentException(
                            "expected RGBA camera frame, got " + frame.channels() + " channels");
                }
                Imgproc.resize(
                        frame,
                        resized,
                        new Size((double) inputWidth, (double) inputHeight));
                int copied = resized.get(0, 0, bytes);
                if (copied != bytes.length) {
                    throw new IllegalArgumentException(
                            "short resized RGBA frame: expected " + bytes.length + ", got " + copied);
                }
            }

            synchronized (queueLock) {
                if (closed) {
                    return null;
                }
                pending = new PendingFrame(
                        bytes, captureTimeNanos, frame.cols(), frame.rows());
                lastAcceptedNanos = captureTimeNanos;
                hasAcceptedFrame = true;
                handedOff = true;
                queueLock.notifyAll();
                lastFrameError = null;
            }
            return null;
        } catch (RuntimeException error) {
            String signature = errorSignature(error);
            if (!signature.equals(lastFrameError)) {
                lastFrameError = signature;
                reportAdapterError("neural frame: " + signature);
            }
            return null;
        } finally {
            if (!handedOff) {
                recycle(bytes);
            }
        }
    }

    private boolean isRateDue(long captureTimeNanos) {
        return !hasAcceptedFrame
                || (captureTimeNanos >= lastAcceptedNanos
                        && captureTimeNanos - lastAcceptedNanos >= INFERENCE_INTERVAL_NANOS);
    }

    private void inferenceLoop() {
        try {
            while (true) {
                final PendingFrame job;
                synchronized (queueLock) {
                    while (pending == null && !closed) {
                        try {
                            queueLock.wait();
                        } catch (InterruptedException interrupted) {
                            Thread.currentThread().interrupt();
                            return;
                        }
                    }
                    if (closed) {
                        return;
                    }
                    job = pending;
                    pending = null;
                }

                try {
                    runInference(job);
                    lastInferenceError = null;
                } catch (RuntimeException error) {
                    String signature = errorSignature(error);
                    if (!signature.equals(lastInferenceError)) {
                        lastInferenceError = signature;
                        reportAdapterError("neural inference: " + signature);
                    }
                } finally {
                    recycle(job.bytes);
                }
            }
        } finally {
            releaseInterpreterAndBuffers();
        }
    }

    private void runInference(PendingFrame job) {
        Interpreter current = interpreter;
        if (current == null) {
            throw new IllegalStateException("interpreter is unavailable");
        }

        int byteIndex = 0;
        int floatIndex = 0;
        while (byteIndex < job.bytes.length) {
            floatPixels[floatIndex] = (job.bytes[byteIndex] & 0xff) / 255.0f;
            floatPixels[floatIndex + 1] = (job.bytes[byteIndex + 1] & 0xff) / 255.0f;
            floatPixels[floatIndex + 2] = (job.bytes[byteIndex + 2] & 0xff) / 255.0f;
            byteIndex += 4;
            floatIndex += 3;
        }
        inputFloatBuffer.clear();
        inputFloatBuffer.put(floatPixels);
        inputBuffer.clear();

        long startedNanos = System.nanoTime();
        current.run(inputBuffer, output);
        double elapsedMs = (System.nanoTime() - startedNanos) / 1_000_000.0;
        if (!Double.isFinite(elapsedMs)) {
            throw new IllegalStateException("non-finite inference duration");
        }
        inferenceMsEma = inferenceMsEma == 0.0
                ? elapsedMs
                : 0.9 * inferenceMsEma + 0.1 * elapsedMs;

        List<Detection> detections = decode(job.frameWidth, job.frameHeight);
        Snapshot result = new Snapshot(
                job.captureTimeNanos,
                elapsedMs,
                inputWidth,
                inputHeight,
                detections);
        synchronized (queueLock) {
            if (!closed && !resourcesReleased) {
                latestSnapshot = result;
            }
        }
    }

    /** Decodes [1][4 + classCount][N], then applies legacy class-agnostic greedy NMS. */
    private List<Detection> decode(int frameWidth, int frameHeight) {
        int channels = output[0].length;
        int detectionCount = output[0][0].length;
        int classCount = channels - 4;
        double scaleX = (double) frameWidth / inputWidth;
        double scaleY = (double) frameHeight / inputHeight;
        List<double[]> raw = new ArrayList<>();

        for (int index = 0; index < detectionCount; index++) {
            double bestScore = 0.0;
            int bestClass = -1;
            for (int classIndex = 0; classIndex < classCount; classIndex++) {
                double score = output[0][4 + classIndex][index];
                if (score > bestScore) {
                    bestScore = score;
                    bestClass = classIndex;
                }
            }
            if (bestScore < DETECT_CONFIDENCE) {
                continue;
            }

            double centerX = output[0][0][index] * scaleX;
            double centerY = output[0][1][index] * scaleY;
            double width = output[0][2][index] * scaleX;
            double height = output[0][3][index] * scaleY;
            if (!Double.isFinite(centerX)
                    || !Double.isFinite(centerY)
                    || !Double.isFinite(width)
                    || !Double.isFinite(height)
                    || !Double.isFinite(bestScore)
                    || width <= 0.0
                    || height <= 0.0) {
                throw new IllegalArgumentException(
                        "invalid detector box at output index " + index);
            }
            raw.add(new double[] {
                    centerX, centerY, width, height, bestScore, bestClass
            });
        }
        Collections.sort(raw, DESCENDING_CONFIDENCE);

        List<double[]> keptBoxes = new ArrayList<>();
        for (double[] candidate : raw) {
            boolean suppressed = false;
            for (double[] other : keptBoxes) {
                double left = Math.max(
                        candidate[0] - candidate[2] / 2.0,
                        other[0] - other[2] / 2.0);
                double top = Math.max(
                        candidate[1] - candidate[3] / 2.0,
                        other[1] - other[3] / 2.0);
                double right = Math.min(
                        candidate[0] + candidate[2] / 2.0,
                        other[0] + other[2] / 2.0);
                double bottom = Math.min(
                        candidate[1] + candidate[3] / 2.0,
                        other[1] + other[3] / 2.0);
                double intersection = Math.max(0.0, right - left) * Math.max(0.0, bottom - top);
                double union = candidate[2] * candidate[3]
                        + other[2] * other[3]
                        - intersection;
                if (intersection / union > DETECT_IOU) {
                    suppressed = true;
                    break;
                }
            }
            if (!suppressed) {
                keptBoxes.add(candidate);
                if (keptBoxes.size() == MAX_DETECTIONS) {
                    break;
                }
            }
        }

        List<Detection> detections = new ArrayList<>(keptBoxes.size());
        for (double[] box : keptBoxes) {
            detections.add(toDetection(box));
        }
        return detections;
    }

    private static Detection toDetection(double[] box) {
        int labelId = (int) box[5];
        return new Detection(
                labelId,
                labelId >= 0 && labelId < LABELS.length ? LABELS[labelId] : "?",
                box[4],
                box[0] - box[2] / 2.0,
                box[1] - box[3] / 2.0,
                box[2],
                box[3]);
    }

    private void initializeTensors(Interpreter current) {
        if (current.getInputTensorCount() != 1 || current.getOutputTensorCount() != 1) {
            throw new IllegalArgumentException("detector must have exactly one input and output");
        }
        Tensor input = current.getInputTensor(0);
        int[] inputShape = input.shape();
        if (input.dataType() != DataType.FLOAT32
                || inputShape.length != 4
                || inputShape[0] != 1
                || inputShape[1] <= 0
                || inputShape[2] != inputShape[1]
                || inputShape[3] != 3) {
            throw new IllegalArgumentException(
                    "expected float32 [1,S,S,3] input, got " + shapeString(inputShape));
        }
        inputHeight = inputShape[1];
        inputWidth = inputShape[2];
        int pixelCount = Math.multiplyExact(inputWidth, inputHeight);
        inputBuffer = ByteBuffer.allocateDirect(Math.multiplyExact(pixelCount, 3 * 4))
                .order(ByteOrder.nativeOrder());
        inputFloatBuffer = inputBuffer.asFloatBuffer();
        floatPixels = new float[Math.multiplyExact(pixelCount, 3)];

        Tensor outputTensor = current.getOutputTensor(0);
        int[] outputShape = outputTensor.shape();
        if (outputTensor.dataType() != DataType.FLOAT32
                || outputShape.length != 3
                || outputShape[0] != 1
                || outputShape[1] <= 4
                || outputShape[2] <= 0) {
            throw new IllegalArgumentException(
                    "expected float32 [1,4+classes,N] output, got "
                            + shapeString(outputShape));
        }
        output = new float[outputShape[0]][outputShape[1]][outputShape[2]];
    }

    private void clearTensorState() {
        inputBuffer = null;
        inputFloatBuffer = null;
        floatPixels = null;
        output = null;
        inputWidth = 0;
        inputHeight = 0;
    }

    private static String shapeString(int[] shape) {
        StringBuilder text = new StringBuilder("[");
        for (int index = 0; index < shape.length; index++) {
            if (index > 0) {
                text.append(',');
            }
            text.append(shape[index]);
        }
        return text.append(']').toString();
    }

    /** Adds the latest measurements and drains bounded asynchronous adapter failures. */
    public void addInput(NativeBatch.Builder input) {
        Objects.requireNonNull(input, "input");
        synchronized (queueLock) {
            if (!closed) {
                Snapshot snapshot = latestSnapshot;
                if (snapshot != null) {
                    for (Detection detection : snapshot.detections) {
                        input.add("nnDetection", detectionRecord(detection, snapshot.captureTimeNanos));
                    }
                    input.add("nnTiming", timingRecord(snapshot));
                }
            }
        }
        String error;
        while ((error = inputErrors.poll()) != null) {
            input.add("adapterError", error);
        }
    }

    private static String detectionRecord(Detection detection, long captureTimeNanos) {
        StringBuilder record = new StringBuilder(96);
        appendField(record, detection.label);
        appendField(record, Double.toString(detection.confidence));
        appendField(record, Double.toString(detection.leftPx));
        appendField(record, Double.toString(detection.topPx));
        appendField(record, Double.toString(detection.widthPx));
        appendField(record, Double.toString(detection.heightPx));
        record.append(captureTimeNanos);
        return record.toString();
    }

    private static String timingRecord(Snapshot snapshot) {
        StringBuilder record = new StringBuilder(64);
        appendField(record, Long.toString(snapshot.captureTimeNanos));
        appendField(record, Double.toString(snapshot.inferenceMs));
        appendField(record, Integer.toString(snapshot.inputWidth));
        record.append(snapshot.inputHeight);
        return record.toString();
    }

    private static void appendField(StringBuilder record, String value) {
        if (record.length() > 0) {
            record.append(FIELD_SEPARATOR);
        }
        record.append(value);
    }

    @Override
    public void onDrawFrame(
            Canvas canvas,
            int onscreenWidth,
            int onscreenHeight,
            float scaleBmpPxToCanvasPx,
            float scaleCanvasDensity,
            Object userContext) {
        Snapshot snapshot = latestSnapshot;
        if (canvas == null || snapshot == null) {
            return;
        }
        long age = System.nanoTime() - snapshot.captureTimeNanos;
        if (age < 0L || age >= FRESH_WINDOW_NANOS) {
            return;
        }
        for (Detection detection : snapshot.detections) {
            canvas.drawRect(
                    (float) (detection.leftPx * scaleBmpPxToCanvasPx),
                    (float) (detection.topPx * scaleBmpPxToCanvasPx),
                    (float) ((detection.leftPx + detection.widthPx) * scaleBmpPxToCanvasPx),
                    (float) ((detection.topPx + detection.heightPx) * scaleBmpPxToCanvasPx),
                    boxPaint);
            canvas.drawText(
                    String.format(
                            Locale.US,
                            "NN %s %.0f%%",
                            detection.label,
                            detection.confidence * 100.0),
                    (float) (detection.leftPx * scaleBmpPxToCanvasPx) + 4.0f,
                    (float) (detection.topPx * scaleBmpPxToCanvasPx) - 6.0f,
                    textPaint);
        }
    }

    private void recycle(byte[] bytes) {
        synchronized (queueLock) {
            if (!resourcesReleased) {
                bufferPool.addLast(bytes);
            }
        }
    }

    private void releaseInterpreterAndBuffers() {
        final Interpreter toClose;
        synchronized (queueLock) {
            if (resourcesReleased) {
                return;
            }
            resourcesReleased = true;
            pending = null;
            bufferPool.clear();
            toClose = interpreter;
            interpreter = null;
        }
        clearTensorState();
        if (toClose != null) {
            try {
                toClose.close();
            } catch (RuntimeException error) {
                reportAdapterError("close neural interpreter", error);
            }
        }
    }

    @Override
    public void close() {
        final Thread thread;
        synchronized (queueLock) {
            closed = true;
            latestSnapshot = null;
            pending = null;
            queueLock.notifyAll();
            thread = worker;
        }

        synchronized (frameLock) {
            if (resized != null) {
                resized.release();
                resized = null;
            }
        }

        if (thread == null) {
            releaseInterpreterAndBuffers();
            return;
        }

        boolean interrupted = false;
        try {
            thread.join(4000L);
        } catch (InterruptedException error) {
            interrupted = true;
        }
        if (thread.isAlive()) {
            reportAdapterError("neural close: worker still finishing; cleanup deferred");
        } else {
            synchronized (queueLock) {
                if (worker == thread) {
                    worker = null;
                }
            }
        }
        if (interrupted) {
            Thread.currentThread().interrupt();
        }
    }

    private void reportAdapterError(String source, Exception error) {
        reportAdapterError(source + ": " + errorSignature(error));
    }

    private void reportAdapterError(String message) {
        // ArrayBlockingQueue.offer is non-blocking and enforces the bound across all producers.
        inputErrors.offer(message);
    }

    private static String errorSignature(Exception error) {
        String message = error.getMessage();
        return error.getClass().getSimpleName()
                + (message == null || message.isEmpty() ? "" : ": " + message);
    }

    private static final class PendingFrame {
        private final byte[] bytes;
        private final long captureTimeNanos;
        private final int frameWidth;
        private final int frameHeight;

        private PendingFrame(
                byte[] bytes, long captureTimeNanos, int frameWidth, int frameHeight) {
            this.bytes = bytes;
            this.captureTimeNanos = captureTimeNanos;
            this.frameWidth = frameWidth;
            this.frameHeight = frameHeight;
        }
    }

    /** One immutable detection in full-frame pixel coordinates. */
    public static final class Detection {
        private final int labelId;
        private final String label;
        private final double confidence;
        private final double leftPx;
        private final double topPx;
        private final double widthPx;
        private final double heightPx;

        private Detection(
                int labelId,
                String label,
                double confidence,
                double leftPx,
                double topPx,
                double widthPx,
                double heightPx) {
            this.labelId = labelId;
            this.label = label;
            this.confidence = confidence;
            this.leftPx = leftPx;
            this.topPx = topPx;
            this.widthPx = widthPx;
            this.heightPx = heightPx;
        }

        public int getLabelId() {
            return labelId;
        }

        public String getLabel() {
            return label;
        }

        public double getConfidence() {
            return confidence;
        }

        public double getLeftPx() {
            return leftPx;
        }

        public double getTopPx() {
            return topPx;
        }

        public double getWidthPx() {
            return widthPx;
        }

        public double getHeightPx() {
            return heightPx;
        }

        public double getCenterXPx() {
            return leftPx + widthPx / 2.0;
        }

        public double getCenterYPx() {
            return topPx + heightPx / 2.0;
        }
    }

    /** Immutable result of one successful inference, including zero-detection results. */
    public static final class Snapshot {
        private final long captureTimeNanos;
        private final double inferenceMs;
        private final int inputWidth;
        private final int inputHeight;
        private final List<Detection> detections;

        private Snapshot(
                long captureTimeNanos,
                double inferenceMs,
                int inputWidth,
                int inputHeight,
                List<Detection> detections) {
            this.captureTimeNanos = captureTimeNanos;
            this.inferenceMs = inferenceMs;
            this.inputWidth = inputWidth;
            this.inputHeight = inputHeight;
            this.detections = Collections.unmodifiableList(new ArrayList<>(detections));
        }

        public long getCaptureTimeNanos() {
            return captureTimeNanos;
        }

        public double getInferenceMs() {
            return inferenceMs;
        }

        public int getInputWidth() {
            return inputWidth;
        }

        public int getInputHeight() {
            return inputHeight;
        }

        public List<Detection> getDetections() {
            return detections;
        }
    }
}
