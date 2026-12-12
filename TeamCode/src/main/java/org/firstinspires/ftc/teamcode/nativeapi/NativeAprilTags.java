package org.firstinspires.ftc.teamcode.nativeapi;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Objects;
import java.util.concurrent.ArrayBlockingQueue;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagPoseFtc;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;
import org.opencv.core.Point;

/**
 * Transports FTC SDK AprilTag measurements without making targeting decisions.
 *
 * <p>The caller owns the {@link VisionPortal}s and must add each processor before the frame
 * processor which calls {@link #onCameraFrame(String, long)}. Detection lists are read once on
 * that camera callback, never from the control loop. This class never closes a portal.
 */
public final class NativeAprilTags implements AutoCloseable {
    public static final String UP = "up";
    public static final String FRONT = "front";

    private static final String UNIT_SEPARATOR = "\u001f";
    private static final int FIELD_COUNT = 18;
    private static final double CM_PER_INCH = 2.54;
    private static final int MAX_PENDING_FRAMES = 16;
    private static final int MAX_PENDING_ERRORS = 32;
    private static final int MAX_ERROR_CHARS = 512;

    private final AprilTagProcessor upProcessor = newProcessor();
    private final AprilTagProcessor frontProcessor = newProcessor();
    private final Object lifecycleLock = new Object();
    private final Object upFrameLock = new Object();
    private final Object frontFrameLock = new Object();
    private final ArrayBlockingQueue<FrameSnapshot> pendingFrames =
            new ArrayBlockingQueue<>(MAX_PENDING_FRAMES);
    private final ArrayBlockingQueue<String> adapterErrors =
            new ArrayBlockingQueue<>(MAX_PENDING_ERRORS);

    private volatile VisionPortal upPortal;
    private volatile VisionPortal frontPortal;
    private volatile boolean enabled;
    private volatile boolean closed;

    // Guarded by their corresponding frame locks.
    private long lastUpCaptureTimeNanos = Long.MIN_VALUE;
    private long lastFrontCaptureTimeNanos = Long.MIN_VALUE;
    private String lastUpFrameError;
    private String lastFrontFrameError;

    // Guarded by lifecycleLock. Republished with their original capture timestamps.
    private FrameSnapshot latestUpFrame;
    private FrameSnapshot latestFrontFrame;

    private static AprilTagProcessor newProcessor() {
        // The default SDK 12 library contains the BioBuzz clusters and sample single tags.
        // Explicit units document the transport conversion below; portal calibration supplies
        // camera intrinsics during processor initialization, as in the legacy calibration OpMode.
        return new AprilTagProcessor.Builder()
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .setDrawTagOutline(true)
                .setDrawAxes(true)
                .setDrawCubeProjection(false)
                .build();
    }

    /** Processor to add to the UP portal before its NativeVision frame processor. */
    public AprilTagProcessor getUpProcessor() {
        return upProcessor;
    }

    /** Processor to add to the FRONT portal before its NativeVision frame processor. */
    public AprilTagProcessor getFrontProcessor() {
        return frontProcessor;
    }

    /**
     * Supplies already-created portals used only for processor enablement. Null portals are
     * allowed for absent cameras and standalone construction. Portal lifetime remains external.
     */
    public void attachPortals(VisionPortal up, VisionPortal front) {
        synchronized (lifecycleLock) {
            upPortal = up;
            frontPortal = front;
            applyEnabled(up, upProcessor, enabled && !closed, UP);
            applyEnabled(front, frontProcessor, enabled && !closed, FRONT);
        }
    }

    /** Enables or disables both AprilTag processors when their portals are available. */
    public void setEnabled(boolean requestedEnabled) {
        synchronized (lifecycleLock) {
            if (closed || enabled == requestedEnabled) {
                return;
            }
            enabled = requestedEnabled;
            if (!requestedEnabled) {
                pendingFrames.clear();
                latestUpFrame = null;
                latestFrontFrame = null;
            }
            applyEnabled(upPortal, upProcessor, requestedEnabled, UP);
            applyEnabled(frontPortal, frontProcessor, requestedEnabled, FRONT);
        }
    }

    private void applyEnabled(
            VisionPortal portal,
            AprilTagProcessor processor,
            boolean processorEnabled,
            String camera) {
        if (portal == null) {
            return;
        }
        try {
            portal.setProcessorEnabled(processor, processorEnabled);
        } catch (RuntimeException error) {
            reportAdapterError("setProcessorEnabled " + camera, error);
        }
    }

    /**
     * Snapshots one camera's current SDK detections for one capture.
     *
     * <p>NativeVision must call this after the corresponding AprilTag processor has run. A
     * duplicate callback for the same camera/capture is ignored. SDK entries from a different
     * acquisition are discarded rather than being stamped with this capture's time.
     */
    public void onCameraFrame(String camera, long captureTimeNanos) {
        if (!enabled || closed) {
            return;
        }
        if (UP.equals(camera)) {
            synchronized (upFrameLock) {
                if (!enabled || closed || captureTimeNanos <= lastUpCaptureTimeNanos) {
                    return;
                }
                lastUpCaptureTimeNanos = captureTimeNanos;
                lastUpFrameError = snapshotCamera(
                        UP, captureTimeNanos, upProcessor, lastUpFrameError);
            }
        } else if (FRONT.equals(camera)) {
            synchronized (frontFrameLock) {
                if (!enabled || closed || captureTimeNanos <= lastFrontCaptureTimeNanos) {
                    return;
                }
                lastFrontCaptureTimeNanos = captureTimeNanos;
                lastFrontFrameError = snapshotCamera(
                        FRONT, captureTimeNanos, frontProcessor, lastFrontFrameError);
            }
        } else {
            reportAdapterError("snapshot: unknown AprilTag camera " + String.valueOf(camera));
        }
    }

    private String snapshotCamera(
            String camera,
            long captureTimeNanos,
            AprilTagProcessor processor,
            String previousError) {
        try {
            // getDetections() is called exactly once. Copy immediately because the SDK owns the
            // returned list and replaces it from its vision thread on subsequent frames.
            List<AprilTagDetection> detections =
                    new ArrayList<>(processor.getDetections());
            List<String> records = new ArrayList<>(detections.size());
            for (AprilTagDetection detection : detections) {
                if (detection == null
                        || detection.frameAcquisitionNanoTime != captureTimeNanos) {
                    continue;
                }
                String record = encodeDetection(camera, captureTimeNanos, detection);
                if (record != null) {
                    records.add(record);
                }
            }
            if (enabled && !closed) {
                offerFrame(new FrameSnapshot(camera, captureTimeNanos, records));
            }
            return null;
        } catch (RuntimeException error) {
            String message = errorMessage("snapshot " + camera, error);
            if (!message.equals(previousError)) {
                offerError(message);
            }
            return message;
        }
    }

    private static String encodeDetection(
            String camera, long captureTimeNanos, AprilTagDetection detection) {
        String[] fields = new String[FIELD_COUNT];
        Arrays.fill(fields, "");
        fields[0] = camera;
        fields[3] = Long.toString(captureTimeNanos);

        if (detection instanceof AprilTagSingleDetection) {
            AprilTagSingleDetection single = (AprilTagSingleDetection) detection;
            fields[1] = Integer.toString(single.id);
            fields[2] = "single";
            if (single.center != null) {
                fields[4] = Double.toString(single.center.x);
                fields[5] = Double.toString(single.center.y);
            }
            fields[6] = encodeCorners(single.corners);
            // AprilTagMetadata has name, but no shortName; leave field 16 empty for singles.
        } else if (detection instanceof AprilTagClusterDetection) {
            AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
            // Clusters have no SDK ID, center, or corners. -1 matches legacy HiveTarget.tagId.
            fields[1] = "-1";
            fields[2] = "cluster";
            if (cluster.metadata != null && cluster.metadata.shortName != null) {
                fields[16] = sanitizeField(cluster.metadata.shortName);
            }
            fields[17] = Integer.toString(cluster.percentClusterFound);
        } else {
            return null;
        }

        AprilTagPoseFtc pose = detection.ftcPose;
        fields[7] = Boolean.toString(pose != null);
        if (pose != null) {
            fields[8] = Double.toString(pose.range * CM_PER_INCH);
            // SDK bearing is +left; every legacy robot targeting consumer uses +right.
            fields[9] = Double.toString(-pose.bearing);
            fields[10] = Double.toString(pose.yaw);
            fields[11] = Double.toString(pose.pitch);
            fields[12] = Double.toString(pose.roll);
            // Keep the SDK camera axes; convert only inches to centimetres.
            fields[13] = Double.toString(pose.x * CM_PER_INCH);
            fields[14] = Double.toString(pose.y * CM_PER_INCH);
            fields[15] = Double.toString(pose.z * CM_PER_INCH);
        }
        return String.join(UNIT_SEPARATOR, fields);
    }

    private static String encodeCorners(Point[] corners) {
        if (corners == null) {
            return "";
        }
        StringBuilder encoded = new StringBuilder();
        for (Point corner : corners) {
            if (corner == null) {
                continue;
            }
            if (encoded.length() > 0) {
                encoded.append(';');
            }
            encoded.append(Double.toString(corner.x))
                    .append(',')
                    .append(Double.toString(corner.y));
        }
        return encoded.toString();
    }

    private static String sanitizeField(String value) {
        // NativeBatch escapes its own delimiters, but unit separators delimit aprilTag fields.
        return value.replace('\u001f', ' ');
    }

    private void offerFrame(FrameSnapshot frame) {
        // Drop the oldest capture under backpressure instead of growing without bound or
        // replaying a backlog of stale measurements when the control loop catches up.
        if (!pendingFrames.offer(frame)) {
            pendingFrames.poll();
            pendingFrames.offer(frame);
        }
    }

    /**
     * Keeps only the newest capture per camera, then republishes it with its original timestamp.
     * Empty captures replace older positive snapshots so disappeared tags clear immediately.
     */
    public void addInput(NativeBatch.Builder input) {
        Objects.requireNonNull(input, "input");
        synchronized (lifecycleLock) {
            FrameSnapshot frame;
            while ((frame = pendingFrames.poll()) != null) {
                if (UP.equals(frame.camera)) {
                    if (latestUpFrame == null
                            || frame.captureTimeNanos > latestUpFrame.captureTimeNanos) {
                        latestUpFrame = frame;
                    }
                } else if (FRONT.equals(frame.camera)) {
                    if (latestFrontFrame == null
                            || frame.captureTimeNanos > latestFrontFrame.captureTimeNanos) {
                        latestFrontFrame = frame;
                    }
                }
            }
            if (enabled && !closed) {
                addFrameRecords(input, latestUpFrame);
                addFrameRecords(input, latestFrontFrame);
            }
        }
        String error;
        while ((error = adapterErrors.poll()) != null) {
            input.add("adapterError", error);
        }
    }

    private static void addFrameRecords(NativeBatch.Builder input, FrameSnapshot frame) {
        if (frame == null) {
            return;
        }
        for (String record : frame.records) {
            input.add("aprilTag", record);
        }
    }

    private void reportAdapterError(String operation, RuntimeException error) {
        offerError(errorMessage(operation, error));
    }

    private void reportAdapterError(String message) {
        offerError(boundedText(message));
    }

    private static String errorMessage(String operation, RuntimeException error) {
        String detail = error.getMessage();
        return boundedText("AprilTags " + operation + ": " + error.getClass().getSimpleName()
                + (detail == null || detail.isEmpty() ? "" : ": " + detail));
    }

    private static String boundedText(String message) {
        if (message.length() <= MAX_ERROR_CHARS) {
            return message;
        }
        int end = MAX_ERROR_CHARS;
        if (Character.isHighSurrogate(message.charAt(end - 1))) {
            end--;
        }
        return message.substring(0, end);
    }

    private void offerError(String message) {
        if (!adapterErrors.offer(message)) {
            adapterErrors.poll();
            adapterErrors.offer(message);
        }
    }

    /** Disables both processors once, discards pending measurements, and leaves portals open. */
    @Override
    public void close() {
        synchronized (lifecycleLock) {
            if (closed) {
                return;
            }
            closed = true;
            enabled = false;
            pendingFrames.clear();
            latestUpFrame = null;
            latestFrontFrame = null;
            applyEnabled(upPortal, upProcessor, false, UP);
            applyEnabled(frontPortal, frontProcessor, false, FRONT);
        }
    }

    private static final class FrameSnapshot {
        private final String camera;
        private final long captureTimeNanos;
        private final List<String> records;

        private FrameSnapshot(String camera, long captureTimeNanos, List<String> records) {
            this.camera = camera;
            this.captureTimeNanos = captureTimeNanos;
            this.records = records;
        }
    }
}
