package org.firstinspires.ftc.teamcode.nativeapi;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import java.util.LinkedHashSet;
import java.util.Objects;
import java.util.Set;

/** LinearOpMode lifecycle boundary for one exact legacy native OpMode name. */
public class RustLinearOpMode extends LinearOpMode {
    private static final long ERROR_RETRY_SLEEP_MS = 50L;
    private final String opModeDisplayName;
    private long lastNativeNanos;
    private long lastApplyNanos;
    private long lastVisionOutputNanos;
    private long lastTelemetryNanos;
    private long lastLoopNanos;

    public RustLinearOpMode(String opModeDisplayName) {
        this.opModeDisplayName = Objects.requireNonNull(opModeDisplayName, "opModeDisplayName");
    }

    @Override
    public final void runOpMode() throws InterruptedException {
        long handle = 0L;
        NativeRobot robot = null;
        NativeVision vision = null;
        try {
            handle = BioBuzzNative.create(opModeDisplayName);
            if (handle == 0L) {
                throw new IllegalStateException("Native engine returned handle zero");
            }
            robot = new NativeRobot(hardwareMap, gamepad1, opModeDisplayName);
            vision = new NativeVision(hardwareMap, handle, usesVision(opModeDisplayName));

            boolean done = false;
            while (!done && !isStopRequested()) {
                TickResult tick = exchange(robot, vision, handle, isStarted(), opModeIsActive(), false);
                done = tick.done;
                if (!done && !isStopRequested()) {
                    if (tick.sleepMs > 0L) {
                        Thread.sleep(tick.sleepMs);
                    } else {
                        idle();
                    }
                }
            }
        } finally {
            if (robot != null) {
                if (handle != 0L && vision != null) {
                    exchange(robot, vision, handle, isStarted(), false, true);
                }
                robot.zeroOutputs();
            }
            if (vision != null) {
                vision.close();
            }
            if (handle != 0L) {
                try {
                    BioBuzzNative.destroy(handle);
                } catch (RuntimeException error) {
                    telemetry.addLine("adapterError: native destroy: " + describe(error));
                }
            }
            showRemainingErrors(robot, vision);
            telemetry.update();
        }
    }

    private TickResult exchange(
            NativeRobot robot,
            NativeVision vision,
            long handle,
            boolean started,
            boolean active,
            boolean stop) {
        final NativeBatch output;
        final boolean done;
        final long sleepMs;
        long loopStarted = System.nanoTime();
        try {
            NativeBatch.Builder input = robot.batch(
                    System.nanoTime(), started, active, stop || isStopRequested());
            long visionStarted = System.nanoTime();
            input.add("timing.batchNanos", visionStarted - loopStarted);
            vision.addInput(input);
            long nativeStarted = System.nanoTime();
            input.add("timing.visionInputNanos", nativeStarted - visionStarted);
            input.add("timing.nativeNanos", lastNativeNanos);
            input.add("timing.applyNanos", lastApplyNanos);
            input.add("timing.visionOutputNanos", lastVisionOutputNanos);
            input.add("timing.telemetryNanos", lastTelemetryNanos);
            input.add("timing.loopNanos", lastLoopNanos);
            byte[] encodedOutput = BioBuzzNative.update(handle, input.encode());
            if (encodedOutput == null) {
                throw new IllegalArgumentException("Native update returned null");
            }
            output = NativeBatch.parse(encodedOutput);
            done = output.getBoolean("done", false);
            sleepMs = Math.max(0L, output.getLong("sleepMs", 0L));
            lastNativeNanos = System.nanoTime() - nativeStarted;
        } catch (RuntimeException error) {
            robot.reportAdapterError("native update", error);
            robot.zeroOutputs();
            showTelemetry(null, robot, vision);
            lastLoopNanos = System.nanoTime() - loopStarted;
            return new TickResult(false, ERROR_RETRY_SLEEP_MS);
        }

        long applyStarted = System.nanoTime();
        robot.applyOutput(output, stop || isStopRequested());
        long visionOutputStarted = System.nanoTime();
        lastApplyNanos = visionOutputStarted - applyStarted;
        vision.applyOutput(output);
        long telemetryStarted = System.nanoTime();
        lastVisionOutputNanos = telemetryStarted - visionOutputStarted;
        showTelemetry(output, robot, vision);
        lastTelemetryNanos = System.nanoTime() - telemetryStarted;
        lastLoopNanos = System.nanoTime() - loopStarted;
        return new TickResult(done, sleepMs);
    }

    private void showTelemetry(NativeBatch output, NativeRobot robot, NativeVision vision) {
        telemetry.clear();
        Set<String> errors = new LinkedHashSet<>();
        if (output != null) {
            for (String record : output.getAll("telemetry")) {
                int separator = record.indexOf('\u001f');
                if (separator < 0) {
                    telemetry.addLine(record);
                } else {
                    String caption = record.substring(0, separator);
                    String text = record.substring(separator + 1);
                    if (caption.isEmpty()) {
                        telemetry.addLine(text);
                    } else {
                        addText(telemetry, caption, text);
                    }
                }
            }
            errors.addAll(output.getAll("adapterError"));
        }
        errors.addAll(robot.drainUiErrors());
        errors.addAll(vision.drainUiErrors());
        for (String error : errors) {
            telemetry.addLine("adapterError: " + error);
        }
        telemetry.update();
    }

    private void showRemainingErrors(NativeRobot robot, NativeVision vision) {
        Set<String> errors = new LinkedHashSet<>();
        if (robot != null) {
            errors.addAll(robot.drainUiErrors());
        }
        if (vision != null) {
            errors.addAll(vision.drainUiErrors());
        }
        for (String error : errors) {
            telemetry.addLine("adapterError: " + error);
        }
    }

    static void addText(Telemetry telemetry, String caption, String text) {
        telemetry.addData(caption, (Object) text);
    }

    private static boolean usesVision(String name) {
        switch (name) {
            case "BioBuzz TeleOp":
            case "BioBuzz SelfPlay TeleOp":
            case "BioBuzz Autonomous":
            case "Visual Localization Test":
            case "Camera Calibration (C270)":
            case "Neural Net Test":
                return true;
            default:
                return false;
        }
    }

    private static String describe(RuntimeException error) {
        String message = error.getMessage();
        return error.getClass().getSimpleName()
                + (message == null || message.isEmpty() ? "" : ": " + message);
    }

    private static final class TickResult {
        private final boolean done;
        private final long sleepMs;

        private TickResult(boolean done, long sleepMs) {
            this.done = done;
            this.sleepMs = sleepMs;
        }
    }
}
