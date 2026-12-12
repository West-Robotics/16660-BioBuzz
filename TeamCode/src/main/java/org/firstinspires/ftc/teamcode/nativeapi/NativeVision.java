package org.firstinspires.ftc.teamcode.nativeapi;

import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.util.Size;
import com.qualcomm.robotcore.hardware.HardwareMap;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.ConcurrentLinkedQueue;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.core.Mat;
import org.opencv.imgproc.Imgproc;

/**
 * Narrow camera boundary: owns FTC camera objects and forwards RGBA frames to Rust.
 * Detection, localization, and guidance remain native-side concerns.
 */
public final class NativeVision implements AutoCloseable {
    private static final String UP_CAMERA_NAME = "Webcam High";
    private static final String FRONT_CAMERA_NAME = "Webcam Ground";
    private static final int UP_WIDTH = 800;
    private static final int UP_HEIGHT = 448;
    private static final int FRONT_WIDTH = 640;
    private static final int FRONT_HEIGHT = 480;

    private final long nativeHandle;
    private final boolean hasUpCamera;
    private final boolean hasFrontCamera;
    private final FrameProcessor upProcessor;
    private final FrameProcessor frontProcessor;
    private final NativeAprilTags aprilTags;
    private final NativeNeural neural;
    private final VisionPortal upPortal;
    private final VisionPortal frontPortal;
    private final boolean previewAvailable;
    private final ConcurrentLinkedQueue<String> inputErrors = new ConcurrentLinkedQueue<>();
    private final ConcurrentLinkedQueue<String> uiErrors = new ConcurrentLinkedQueue<>();

    private volatile boolean closed;
    private volatile boolean previewEnabled;
    private volatile boolean aprilTagsEnabled;
    private volatile String overlayText;

    public NativeVision(HardwareMap hardwareMap, long nativeHandle, boolean streamFrames) {
        this.nativeHandle = nativeHandle;
        WebcamName upWebcam = webcam(hardwareMap, UP_CAMERA_NAME);
        WebcamName frontWebcam = webcam(hardwareMap, FRONT_CAMERA_NAME);
        hasUpCamera = upWebcam != null;
        hasFrontCamera = frontWebcam != null;
        upProcessor = streamFrames && hasUpCamera ? new FrameProcessor("up") : null;
        frontProcessor = streamFrames && hasFrontCamera ? new FrameProcessor("front") : null;
        aprilTags = streamFrames ? new NativeAprilTags() : null;
        neural = streamFrames && hasFrontCamera
                ? new NativeNeural(hardwareMap.appContext) : null;

        int cameraCount = streamFrames ? (hasUpCamera ? 1 : 0) + (hasFrontCamera ? 1 : 0) : 0;
        int[] viewIds = new int[] {0, 0};
        boolean idsAvailable = false;
        if (cameraCount > 0) {
            try {
                int[] allocated = VisionPortal.makeMultiPortalView(
                        cameraCount, VisionPortal.MultiPortalLayout.VERTICAL);
                if (allocated.length == cameraCount) {
                    idsAvailable = true;
                    int next = 0;
                    if (hasUpCamera) {
                        viewIds[0] = allocated[next++];
                    }
                    if (hasFrontCamera) {
                        viewIds[1] = allocated[next];
                    }
                }
            } catch (RuntimeException error) {
                reportAdapterError("vision preview allocation", error);
            }
        }
        previewAvailable = idsAvailable;

        upPortal = streamFrames && hasUpCamera
                ? portal(upWebcam, UP_WIDTH, UP_HEIGHT, viewIds[0], upProcessor,
                        aprilTags.getUpProcessor(), null) : null;
        frontPortal = streamFrames && hasFrontCamera
                ? portal(frontWebcam, FRONT_WIDTH, FRONT_HEIGHT, viewIds[1], frontProcessor,
                        aprilTags.getFrontProcessor(), neural) : null;
        if (aprilTags != null) {
            aprilTags.attachPortals(upPortal, frontPortal);
        }
    }

    /** Adds camera presence and any asynchronous camera errors to this tick's input. */
    public void addInput(NativeBatch.Builder input) {
        input.add("hw.upCamera", hasUpCamera);
        input.add("hw.frontCamera", hasFrontCamera);
        if (aprilTags != null) {
            aprilTags.addInput(input);
        }
        if (neural != null) {
            neural.addInput(input);
        }
        String error;
        while ((error = inputErrors.poll()) != null) {
            input.add("adapterError", error);
        }
    }

    /** Applies camera-only output records without making any vision policy decisions. */
    public void applyOutput(NativeBatch output) {
        final boolean requestedPreview;
        final boolean requestedAprilTags;
        final boolean closeVision;
        final String requestedOverlay;
        try {
            requestedPreview = output.getBoolean("preview.enabled", previewEnabled);
            requestedAprilTags = output.getBoolean("apriltags.enabled", aprilTagsEnabled);
            closeVision = output.getBoolean("closeVision", false);
            requestedOverlay = output.get("overlay");
        } catch (RuntimeException error) {
            reportAdapterError("vision output decode", error);
            return;
        }

        aprilTagsEnabled = requestedAprilTags;
        if (aprilTags != null) {
            aprilTags.setEnabled(requestedAprilTags);
        }
        overlayText = requestedOverlay;
        setPreviewEnabled(requestedPreview);
        if (closeVision) {
            close();
        }
    }

    List<String> drainUiErrors() {
        List<String> drained = new ArrayList<>();
        String error;
        while ((error = uiErrors.poll()) != null) {
            drained.add(error);
        }
        return drained;
    }

    private WebcamName webcam(HardwareMap hardwareMap, String name) {
        try {
            return hardwareMap.tryGet(WebcamName.class, name);
        } catch (RuntimeException error) {
            reportAdapterError("hardware " + name, error);
            return null;
        }
    }

    private VisionPortal portal(
            WebcamName webcam,
            int width,
            int height,
            int viewId,
            FrameProcessor processor,
            VisionProcessor aprilTagProcessor,
            VisionProcessor neuralProcessor) {
        try {
            VisionPortal.Builder builder = new VisionPortal.Builder()
                    .setCamera(webcam)
                    .setCameraResolution(new Size(width, height))
                    .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                    .setLiveViewContainerId(viewId)
                    .setShowStatsOverlay(false)
                    .enableLiveView(false);
            if (neuralProcessor == null) {
                builder.addProcessors(aprilTagProcessor, processor);
            } else {
                builder.addProcessors(aprilTagProcessor, processor, neuralProcessor);
            }
            return builder.build();
        } catch (RuntimeException error) {
            reportAdapterError("camera " + processor.camera, error);
            return null;
        }
    }

    private void setPreviewEnabled(boolean enabled) {
        if (enabled && !previewAvailable) {
            if (!previewEnabled) {
                reportAdapterError("preview.enabled: camera preview is unavailable");
            }
            previewEnabled = false;
            return;
        }
        previewEnabled = enabled;
        setLiveView(upPortal, enabled, "up");
        setLiveView(frontPortal, enabled, "front");
    }

    private void setLiveView(VisionPortal portal, boolean enabled, String camera) {
        if (portal == null || closed) {
            return;
        }
        try {
            if (enabled) {
                portal.resumeLiveView();
            } else {
                portal.stopLiveView();
            }
        } catch (RuntimeException error) {
            reportAdapterError("preview " + camera, error);
        }
    }

    private void reportAdapterError(String source, RuntimeException error) {
        String message = error.getMessage();
        reportAdapterError(source + ": " + error.getClass().getSimpleName()
                + (message == null || message.isEmpty() ? "" : ": " + message));
    }

    private void reportAdapterError(String message) {
        inputErrors.offer(message);
        uiErrors.offer(message);
    }

    @Override
    public void close() {
        if (closed) {
            return;
        }
        closed = true;
        previewEnabled = false;
        if (aprilTags != null) {
            try {
                aprilTags.close();
            } catch (RuntimeException error) {
                reportAdapterError("close AprilTags", error);
            }
        }
        if (neural != null) {
            try {
                neural.close();
            } catch (RuntimeException error) {
                reportAdapterError("close neural", error);
            }
        }
        closePortal(upPortal, "up");
        closePortal(frontPortal, "front");
        if (upProcessor != null) {
            upProcessor.release();
        }
        if (frontProcessor != null) {
            frontProcessor.release();
        }
    }

    private void closePortal(VisionPortal portal, String camera) {
        if (portal == null) {
            return;
        }
        try {
            portal.close();
        } catch (RuntimeException error) {
            reportAdapterError("close camera " + camera, error);
        }
    }

    private final class FrameProcessor implements VisionProcessor {
        private final String camera;
        private Mat rgba;
        private byte[] rgbaBytes;
        private byte[] rowBytes;
        private Paint paint;
        private String lastFrameError;

        private FrameProcessor(String camera) {
            this.camera = camera;
        }

        @Override
        public void init(int width, int height, CameraCalibration calibration) {
            rgba = new Mat();
            paint = new Paint();
            paint.setColor(Color.WHITE);
            paint.setTextSize(22.0f);
            paint.setAntiAlias(true);
            paint.setShadowLayer(2.0f, 0.0f, 0.0f, Color.BLACK);
        }

        @Override
        public Object processFrame(Mat frame, long captureTimeNanos) {
            if (closed || frame == null || frame.empty()) {
                return null;
            }
            if (aprilTags != null) {
                aprilTags.onCameraFrame(camera, captureTimeNanos);
            }
            try {
                if (rgba == null) {
                    rgba = new Mat();
                }
                if (frame.channels() == 4) {
                    frame.copyTo(rgba);
                } else if (frame.channels() == 3) {
                    Imgproc.cvtColor(frame, rgba, Imgproc.COLOR_RGB2RGBA);
                } else if (frame.channels() == 1) {
                    Imgproc.cvtColor(frame, rgba, Imgproc.COLOR_GRAY2RGBA);
                } else {
                    throw new IllegalArgumentException(
                            "unsupported camera channel count " + frame.channels());
                }

                int width = rgba.cols();
                int height = rgba.rows();
                int rowStride = width * 4;
                int byteCount = Math.multiplyExact(rowStride, height);
                if (rgbaBytes == null || rgbaBytes.length != byteCount) {
                    rgbaBytes = new byte[byteCount];
                }
                if (rowBytes == null || rowBytes.length != rowStride) {
                    rowBytes = new byte[rowStride];
                }
                for (int row = 0; row < height; row++) {
                    int copied = rgba.get(row, 0, rowBytes);
                    if (copied != rowStride) {
                        throw new IllegalArgumentException(
                                "short RGBA row: expected " + rowStride + " bytes, got " + copied);
                    }
                    System.arraycopy(rowBytes, 0, rgbaBytes, row * rowStride, rowStride);
                }

                BioBuzzNative.frame(
                        nativeHandle, camera, width, height, rowStride, captureTimeNanos, rgbaBytes);
                lastFrameError = null;
            } catch (RuntimeException error) {
                String message = error.getClass().getSimpleName() + ": " + error.getMessage();
                if (!message.equals(lastFrameError)) {
                    lastFrameError = message;
                    reportAdapterError("frame " + camera + ": " + message);
                }
            }
            return null;
        }

        @Override
        public void onDrawFrame(
                Canvas canvas,
                int onscreenWidth,
                int onscreenHeight,
                float scaleBmpPxToCanvasPx,
                float scaleCanvasDensity,
                Object userContext) {
            String text = overlayText;
            if (closed || canvas == null || paint == null || text == null || text.isEmpty()) {
                return;
            }
            float textSize = 22.0f * scaleCanvasDensity;
            paint.setTextSize(textSize);
            float y = textSize + 8.0f * scaleCanvasDensity;
            for (String line : text.split("\\n", -1)) {
                canvas.drawText(line, 8.0f * scaleCanvasDensity, y, paint);
                y += textSize * 1.2f;
            }
        }

        private void release() {
            if (rgba != null) {
                rgba.release();
                rgba = null;
            }
            rgbaBytes = null;
            rowBytes = null;
        }
    }
}
