package org.firstinspires.ftc.teamcode.nativeapi;

import android.content.Context;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import java.io.File;
import java.io.FileInputStream;
import java.io.InputStreamReader;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.IdentityHashMap;
import java.util.Iterator;
import java.util.List;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.BuildConfig;
import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

/** Raw FTC hardware and gamepad boundary for the native engine. */
public final class NativeRobot {
    private static final String FRONT_LEFT = "frontleft";
    private static final String FRONT_RIGHT = "frontright";
    private static final String BACK_LEFT = "backleft";
    private static final String BACK_RIGHT = "backright";
    private static final String FLYWHEEL_LEFT = "flywheelleft";
    private static final String FLYWHEEL_RIGHT = "flywheelright";
    private static final String INTAKE = "intake";
    private static final String LOADER = "loader";
    private static final String IMU_NAME = "imu";
    private static final String DEAD_WHEEL_PAR0 = "backleftodo";
    private static final String DEAD_WHEEL_PAR1 = "backrightodo";
    private static final String DEAD_WHEEL_PERP = "frontodo";

    private static final double FLYWHEEL_ENCODER_CPR = 28.0;
    private static final double LOADER_STOP_POWER = 0.0;
    private static final double POWER_WRITE_EPSILON = 0.0005;

    private final Gamepad gamepad;
    private final Context appContext;
    private final List<LynxModule> lynxModules;
    private final VoltageSensor voltageSensor;

    private final DcMotorEx frontLeft;
    private final DcMotorEx backLeft;
    private final DcMotorEx backRight;
    private final DcMotorEx frontRight;
    private final DcMotorEx flywheelLeft;
    private final DcMotorEx flywheelRight;
    private final DcMotor intake;
    private final DcMotorEx deadWheelPar0;
    private final DcMotorEx deadWheelPar1;
    private final DcMotorEx deadWheelPerp;
    private final CRServo loader;
    private final IMU imu;

    private final List<String> inputErrors = new ArrayList<>();
    private final List<String> uiErrors = new ArrayList<>();
    private final IdentityHashMap<DcMotor, Double> lastPowers = new IdentityHashMap<>();
    private final IdentityHashMap<DcMotor, DcMotor.RunMode> lastRunModes = new IdentityHashMap<>();
    private final IdentityHashMap<DcMotor, DcMotor.ZeroPowerBehavior> lastZeroPowerBehaviors =
            new IdentityHashMap<>();
    private final boolean manualTeleOp;
    private ShotModel pendingShotModel;
    private boolean loaderWriteFault;
    private boolean lastDebugCaptureButton;

    public NativeRobot(HardwareMap hardwareMap, Gamepad gamepad, String opModeDisplayName) {
        this.gamepad = gamepad;
        this.manualTeleOp = "BioBuzz TeleOp".equals(opModeDisplayName);
        this.appContext = hardwareMap.appContext;
        this.lynxModules = new ArrayList<>();
        try {
            this.lynxModules.addAll(hardwareMap.getAll(LynxModule.class));
            for (LynxModule module : lynxModules) {
                module.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
            }
        } catch (RuntimeException error) {
            reportAdapterError("bulk-cache setup", error);
        }

        frontLeft = driveMotor(hardwareMap, FRONT_LEFT, "frontLeft", false);
        backLeft = driveMotor(hardwareMap, BACK_LEFT, "backLeft", true);
        backRight = driveMotor(hardwareMap, BACK_RIGHT, "backRight", false);
        frontRight = driveMotor(hardwareMap, FRONT_RIGHT, "frontRight", true);
        flywheelLeft = motor(hardwareMap, FLYWHEEL_LEFT, false, DcMotor.ZeroPowerBehavior.FLOAT);
        flywheelRight = motor(hardwareMap, FLYWHEEL_RIGHT, true, DcMotor.ZeroPowerBehavior.FLOAT);
        intake = intakeMotor(hardwareMap);
        deadWheelPar0 = deadWheel(hardwareMap, DEAD_WHEEL_PAR0);
        deadWheelPar1 = deadWheel(hardwareMap, DEAD_WHEEL_PAR1);
        deadWheelPerp = deadWheel(hardwareMap, DEAD_WHEEL_PERP);
        loader = crServo(hardwareMap, LOADER);
        imu = imu(hardwareMap);
        voltageSensor = voltageSensor(hardwareMap);
        pendingShotModel = loadShotModel();
    }

    /** Samples every configured sensor and the driver gamepad into one native input batch. */
    public NativeBatch.Builder batch(
            long nowNanos, boolean started, boolean active, boolean stop) {
        for (LynxModule module : lynxModules) {
            try {
                module.clearBulkCache();
            } catch (RuntimeException error) {
                reportAdapterError("bulk-cache clear", error);
            }
        }

        NativeBatch.Builder input = new NativeBatch.Builder()
                .add("now", nowNanos)
                .add("started", started)
                .add("active", active)
                .add("stop", stop)
                .add("build.version", BuildConfig.BIOBUZZ_VERSION)
                .add("build.commit", BuildConfig.BIOBUZZ_COMMIT)
                .add("build.branch", BuildConfig.BIOBUZZ_BRANCH)
                .add("build.dirty", BuildConfig.BIOBUZZ_DIRTY)
                .add("build.time", BuildConfig.BIOBUZZ_BUILD_TIME);
        boolean deadWheelsPresent = allPresent(deadWheelPar0, deadWheelPar1, deadWheelPerp);
        boolean debugCaptureButton = manualTeleOp && gamepad.dpad_down;
        boolean debugCapture = debugCaptureButton && !lastDebugCaptureButton;
        lastDebugCaptureButton = debugCaptureButton;

        addShotModel(input);
        addGamepad(input);
        input.add("hw.drive", allPresent(frontLeft, backLeft, backRight, frontRight));
        input.add("hw.drive.fl", frontLeft != null);
        input.add("hw.drive.bl", backLeft != null);
        input.add("hw.drive.br", backRight != null);
        input.add("hw.drive.fr", frontRight != null);
        input.add("hw.imu", imu != null);
        input.add("hw.flyLeft", flywheelLeft != null);
        input.add("hw.flyRight", flywheelRight != null);
        input.add("hw.intake", intake != null);
        input.add("hw.loader", loaderAvailable());
        input.add("hw.deadWheels", deadWheelsPresent);
        input.add("hw.deadWheel.par0", deadWheelPar0 != null);
        input.add("hw.deadWheel.par1", deadWheelPar1 != null);
        input.add("hw.deadWheel.perp", deadWheelPerp != null);

        // A requested snapshot restores one full sample without slowing normal TeleOp loops.
        if (!manualTeleOp || !deadWheelsPresent || debugCapture) {
            addDriveEncoder(input, "fl", frontLeft);
            addDriveEncoder(input, "bl", backLeft);
            addDriveEncoder(input, "br", backRight);
            addDriveEncoder(input, "fr", frontRight);
        }
        if (debugCapture) {
            addDebugConfiguration(input);
        }
        addDeadWheel(input, "par0", deadWheelPar0);
        addDeadWheel(input, "par1", deadWheelPar1);
        addDeadWheel(input, "perp", deadWheelPerp);
        addImu(input);
        addFlywheel(input, "left", flywheelLeft);
        addFlywheel(input, "right", flywheelRight);
        if (intake instanceof DcMotorEx) {
            addCurrent(input, "intake.current", (DcMotorEx) intake);
        }
        addBattery(input);
        input.add("loader.present", loaderAvailable());
        try {
            File external = appContext.getExternalFilesDir(null);
            File base = external != null ? external : appContext.getFilesDir();
            input.add("blackbox.dir", base.getAbsolutePath());
        } catch (RuntimeException error) {
            reportAdapterError("blackbox storage", error);
        }

        for (String error : inputErrors) {
            input.add("adapterError", error);
        }
        inputErrors.clear();
        return input;
    }

    private void addDebugConfiguration(NativeBatch.Builder input) {
        input.add("config.drive.fl", "FORWARD");
        input.add("config.drive.bl", "REVERSE");
        input.add("config.drive.br", "FORWARD");
        input.add("config.drive.fr", "REVERSE");
        input.add("config.bulkCaching", "AUTO");
        input.add("config.loader.type", "CRServo");
        addDevice(input, "drive.fl", frontLeft);
        addDevice(input, "drive.bl", backLeft);
        addDevice(input, "drive.br", backRight);
        addDevice(input, "drive.fr", frontRight);
        addDevice(input, "flywheel.left", flywheelLeft);
        addDevice(input, "flywheel.right", flywheelRight);
        addDevice(input, "intake", intake);
        addDevice(input, "deadWheel.par0", deadWheelPar0);
        addDevice(input, "deadWheel.par1", deadWheelPar1);
        addDevice(input, "deadWheel.perp", deadWheelPerp);
        addDevice(input, "loader", loader);
        addDevice(input, "imu", imu);
        for (int index = 0; index < lynxModules.size(); index++) {
            addDevice(input, "hub." + index, lynxModules.get(index));
        }
    }

    private void addDevice(NativeBatch.Builder input, String key, HardwareDevice device) {
        if (device == null) {
            input.add("device." + key, "MISSING");
            return;
        }
        try {
            input.add(
                    "device." + key,
                    device.getDeviceName()
                            + " | "
                            + device.getManufacturer()
                            + " | v"
                            + device.getVersion()
                            + " | "
                            + device.getConnectionInfo());
        } catch (RuntimeException error) {
            reportAdapterError("device." + key, error);
        }
    }

    /** Applies native commands. Stopped or malformed output always zeroes every actuator. */
    public void applyOutput(NativeBatch output, boolean stop) {
        if (stop) {
            zeroOutputs();
            return;
        }

        final Commands commands;
        try {
            commands = Commands.from(output, loaderAvailable());
        } catch (RuntimeException error) {
            reportAdapterError("output decode", error);
            zeroOutputs();
            return;
        }

        if (commands.resetImuYaw && imu != null) {
            try {
                imu.resetYaw();
            } catch (RuntimeException error) {
                reportAdapterError("imu.resetYaw", error);
            }
        }

        if (commands.driveZeroPower != null) {
            setDriveZeroPower("drive.fl", frontLeft, commands.driveZeroPower);
            setDriveZeroPower("drive.bl", backLeft, commands.driveZeroPower);
            setDriveZeroPower("drive.br", backRight, commands.driveZeroPower);
            setDriveZeroPower("drive.fr", frontRight, commands.driveZeroPower);
        }

        writePower("drive.fl", frontLeft, commands.frontLeft);
        writePower("drive.bl", backLeft, commands.backLeft);
        writePower("drive.br", backRight, commands.backRight);
        writePower("drive.fr", frontRight, commands.frontRight);
        writeFlywheel("fly.left", flywheelLeft, commands.leftFlywheelRpm, commands.leftBrake);
        writeFlywheel("fly.right", flywheelRight, commands.rightFlywheelRpm, commands.rightBrake);
        writePower("intake.power", intake, commands.intakePower);

        if (commands.loaderPower != null
                && (commands.loaderPresent || commands.loaderPower == LOADER_STOP_POWER)) {
            writeLoaderPower(commands.loaderPower);
        }
    }

    /** Best-effort, idempotent actuator shutdown used on every exit path. */
    public void zeroOutputs() {
        setDriveZeroPower("stop drive.fl", frontLeft, DcMotor.ZeroPowerBehavior.BRAKE);
        setDriveZeroPower("stop drive.bl", backLeft, DcMotor.ZeroPowerBehavior.BRAKE);
        setDriveZeroPower("stop drive.br", backRight, DcMotor.ZeroPowerBehavior.BRAKE);
        setDriveZeroPower("stop drive.fr", frontRight, DcMotor.ZeroPowerBehavior.BRAKE);
        writePower("stop drive.fl", frontLeft, 0.0);
        writePower("stop drive.bl", backLeft, 0.0);
        writePower("stop drive.br", backRight, 0.0);
        writePower("stop drive.fr", frontRight, 0.0);
        writeFlywheel("stop fly.left", flywheelLeft, 0.0, true);
        writeFlywheel("stop fly.right", flywheelRight, 0.0, true);
        writePower("stop intake", intake, 0.0);
        stopLoader();
    }

    private boolean loaderAvailable() {
        return loader != null && !loaderWriteFault;
    }

    private void writeLoaderPower(double power) {
        if (loader == null) {
            return;
        }
        double clipped = clip(power, -1.0, 1.0);
        if (loaderWriteFault && clipped != LOADER_STOP_POWER) {
            return;
        }
        try {
            loader.setPower(clipped);
        } catch (RuntimeException error) {
            loaderWriteFault = true;
            reportAdapterError("loader.power", error);
            if (clipped != LOADER_STOP_POWER) {
                stopLoader();
            }
        }
    }

    private void stopLoader() {
        if (loader == null) {
            return;
        }
        try {
            loader.setPower(LOADER_STOP_POWER);
        } catch (RuntimeException error) {
            loaderWriteFault = true;
            reportAdapterError("loader.power", error);
        }
    }

    List<String> drainUiErrors() {
        List<String> drained = new ArrayList<>(uiErrors);
        uiErrors.clear();
        return drained;
    }

    void reportAdapterError(String source, RuntimeException error) {
        String message = error.getMessage();
        reportAdapterError(source + ": " + error.getClass().getSimpleName()
                + (message == null || message.isEmpty() ? "" : ": " + message));
    }

    void reportAdapterError(String message) {
        inputErrors.add(message);
        uiErrors.add(message);
    }

    private ShotModel loadShotModel() {
        try {
            File external = appContext.getExternalFilesDir(null);
            File base = external != null ? external : appContext.getFilesDir();
            File modelFile = new File(new File(base, "nn"), "shot_predictor.json");
            if (!modelFile.exists()) {
                return null;
            }

            StringBuilder text = new StringBuilder();
            try (InputStreamReader reader = new InputStreamReader(
                    new FileInputStream(modelFile), StandardCharsets.UTF_8)) {
                char[] buffer = new char[4096];
                int count;
                while ((count = reader.read(buffer)) != -1) {
                    text.append(buffer, 0, count);
                }
            }
            return ShotModel.from(new JSONObject(text.toString()));
        } catch (Exception error) {
            String message = error.getMessage();
            reportAdapterError("shot model: " + error.getClass().getSimpleName()
                    + (message == null || message.isEmpty() ? "" : ": " + message));
            return null;
        }
    }

    private void addShotModel(NativeBatch.Builder input) {
        if (pendingShotModel == null) {
            return;
        }
        pendingShotModel.addTo(input);
        pendingShotModel = null;
    }

    private DcMotorEx driveMotor(
            HardwareMap hardwareMap, String name, String alias, boolean reversed) {
        DcMotorEx configured = motor(
                hardwareMap, name, reversed, DcMotor.ZeroPowerBehavior.BRAKE);
        return configured != null
                ? configured
                : motor(hardwareMap, alias, reversed, DcMotor.ZeroPowerBehavior.BRAKE);
    }

    private DcMotorEx motor(
            HardwareMap hardwareMap,
            String name,
            boolean reversed,
            DcMotor.ZeroPowerBehavior zeroPowerBehavior) {
        try {
            DcMotorEx motor = hardwareMap.tryGet(DcMotorEx.class, name);
            if (motor != null) {
                motor.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
                motor.setZeroPowerBehavior(zeroPowerBehavior);
                lastZeroPowerBehaviors.put(motor, zeroPowerBehavior);
                motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                lastRunModes.put(motor, DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            }
            return motor;
        } catch (RuntimeException error) {
            reportAdapterError("hardware " + name, error);
            return null;
        }
    }

    private DcMotor intakeMotor(HardwareMap hardwareMap) {
        try {
            DcMotor motor = hardwareMap.tryGet(DcMotor.class, INTAKE);
            if (motor != null) {
                motor.setDirection(DcMotorSimple.Direction.FORWARD);
                motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
                motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                motor.setPower(0.0);
            }
            return motor;
        } catch (RuntimeException error) {
            reportAdapterError("hardware " + INTAKE, error);
            return null;
        }
    }

    private DcMotorEx deadWheel(HardwareMap hardwareMap, String name) {
        try {
            DcMotorEx motor = hardwareMap.tryGet(DcMotorEx.class, name);
            if (motor != null) {
                motor.setDirection(DcMotorSimple.Direction.FORWARD);
                motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            }
            return motor;
        } catch (RuntimeException error) {
            reportAdapterError("hardware " + name, error);
            return null;
        }
    }

    private CRServo crServo(HardwareMap hardwareMap, String name) {
        try {
            CRServo servo = hardwareMap.tryGet(CRServo.class, name);
            if (servo != null) {
                servo.setPower(LOADER_STOP_POWER);
            }
            return servo;
        } catch (RuntimeException error) {
            reportAdapterError("hardware " + name, error);
            return null;
        }
    }

    private IMU imu(HardwareMap hardwareMap) {
        try {
            IMU device = hardwareMap.tryGet(IMU.class, IMU_NAME);
            if (device == null) {
                return null;
            }
            device.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                    RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                    RevHubOrientationOnRobot.UsbFacingDirection.UP)));
            return device;
        } catch (RuntimeException error) {
            reportAdapterError("hardware imu", error);
            return null;
        }
    }

    private VoltageSensor voltageSensor(HardwareMap hardwareMap) {
        try {
            Iterator<VoltageSensor> sensors = hardwareMap.voltageSensor.iterator();
            return sensors.hasNext() ? sensors.next() : null;
        } catch (RuntimeException error) {
            reportAdapterError("hardware battery", error);
            return null;
        }
    }

    private void addGamepad(NativeBatch.Builder input) {
        input.add("g1.leftStickX", gamepad.left_stick_x);
        input.add("g1.leftStickY", gamepad.left_stick_y);
        input.add("g1.rightStickX", gamepad.right_stick_x);
        input.add("g1.leftTrigger", gamepad.left_trigger);
        input.add("g1.rightTrigger", gamepad.right_trigger);
        input.add("g1.a", gamepad.a);
        input.add("g1.b", gamepad.b);
        input.add("g1.x", gamepad.x);
        input.add("g1.y", gamepad.y);
        input.add("g1.back", gamepad.back);
        input.add("g1.start", gamepad.start);
        input.add("g1.dpadUp", gamepad.dpad_up);
        input.add("g1.dpadDown", gamepad.dpad_down);
        input.add("g1.dpadLeft", gamepad.dpad_left);
        input.add("g1.dpadRight", gamepad.dpad_right);
        input.add("g1.leftBumper", gamepad.left_bumper);
        input.add("g1.rightBumper", gamepad.right_bumper);
        input.add("g1.leftStickButton", gamepad.left_stick_button);
        input.add("g1.rightStickButton", gamepad.right_stick_button);
    }

    private void addDriveEncoder(NativeBatch.Builder input, String wheel, DcMotorEx motor) {
        if (motor == null) {
            return;
        }
        try {
            input.add("enc." + wheel, motor.getCurrentPosition());
        } catch (RuntimeException error) {
            reportAdapterError("enc." + wheel, error);
        }
        try {
            input.add("ev." + wheel, roundedVelocity(motor.getVelocity()));
        } catch (RuntimeException error) {
            reportAdapterError("ev." + wheel, error);
        }
    }

    private void addDeadWheel(NativeBatch.Builder input, String wheel, DcMotorEx motor) {
        if (motor == null) {
            return;
        }
        try {
            input.add("dw." + wheel, motor.getCurrentPosition());
        } catch (RuntimeException error) {
            reportAdapterError("dw." + wheel, error);
        }
        try {
            input.add("dwv." + wheel, roundedVelocity(motor.getVelocity()));
        } catch (RuntimeException error) {
            reportAdapterError("dwv." + wheel, error);
        }
    }

    private void addImu(NativeBatch.Builder input) {
        if (imu == null) {
            return;
        }
        try {
            YawPitchRollAngles orientation = imu.getRobotYawPitchRollAngles();
            double yaw = orientation.getYaw(AngleUnit.RADIANS);
            double pitch = orientation.getPitch(AngleUnit.RADIANS);
            double roll = orientation.getRoll(AngleUnit.RADIANS);
            addFinite(input, "imu.yaw", yaw);
            addFinite(input, "imu.pitch", pitch);
            addFinite(input, "imu.roll", roll);
            addFinite(input, "tilt.deg", Math.toDegrees(Math.max(Math.abs(pitch), Math.abs(roll))));
        } catch (RuntimeException error) {
            reportAdapterError("imu orientation", error);
        }
    }

    private void addFlywheel(NativeBatch.Builder input, String side, DcMotorEx motor) {
        if (motor == null) {
            return;
        }
        try {
            addFinite(input, "fly." + side + "Rpm", motor.getVelocity() * 60.0 / FLYWHEEL_ENCODER_CPR);
        } catch (RuntimeException error) {
            reportAdapterError("fly." + side + "Rpm", error);
        }
        addCurrent(input, "fly." + side + "Current", motor);
    }

    private void addCurrent(NativeBatch.Builder input, String key, DcMotorEx motor) {
        if (motor == null) {
            return;
        }
        try {
            addFinite(input, key, motor.getCurrent(CurrentUnit.AMPS));
        } catch (RuntimeException error) {
            // Some motor controllers do not expose current. Presence remains explicit in hw.*.
            reportAdapterError(key, error);
        }
    }

    private void addBattery(NativeBatch.Builder input) {
        if (voltageSensor == null) {
            return;
        }
        try {
            addFinite(input, "battery.volts", voltageSensor.getVoltage());
        } catch (RuntimeException error) {
            reportAdapterError("battery.volts", error);
        }
    }

    private void addFinite(NativeBatch.Builder input, String key, double value) {
        if (Double.isFinite(value)) {
            input.add(key, value);
        } else {
            reportAdapterError(key + ": non-finite sensor value");
        }
    }

    private void setDriveZeroPower(
            String key, DcMotorEx motor, DcMotor.ZeroPowerBehavior behavior) {
        if (motor == null || lastZeroPowerBehaviors.get(motor) == behavior) {
            return;
        }
        try {
            motor.setZeroPowerBehavior(behavior);
            lastZeroPowerBehaviors.put(motor, behavior);
        } catch (RuntimeException error) {
            reportAdapterError(key + " zero-power behavior", error);
        }
    }

    private void writePower(String key, DcMotor motor, double power) {
        if (motor == null) {
            return;
        }
        double clipped = clip(power, -1.0, 1.0);
        Double lastPower = lastPowers.get(motor);
        if (lastPower != null && Math.abs(clipped - lastPower) <= POWER_WRITE_EPSILON) {
            return;
        }
        try {
            motor.setPower(clipped);
            lastPowers.put(motor, clipped);
        } catch (RuntimeException error) {
            reportAdapterError(key, error);
        }
    }

    private void writeFlywheel(String key, DcMotorEx motor, double rpm, boolean brake) {
        if (motor == null) {
            return;
        }
        try {
            DcMotor.ZeroPowerBehavior behavior = brake
                    ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT;
            if (lastZeroPowerBehaviors.get(motor) != behavior) {
                motor.setZeroPowerBehavior(behavior);
                lastZeroPowerBehaviors.put(motor, behavior);
            }
            DcMotor.RunMode mode = rpm == 0.0
                    ? DcMotor.RunMode.RUN_WITHOUT_ENCODER : DcMotor.RunMode.RUN_USING_ENCODER;
            if (lastRunModes.get(motor) != mode) {
                motor.setMode(mode);
                lastRunModes.put(motor, mode);
            }
            if (rpm == 0.0) {
                writePower(key, motor, 0.0);
            } else {
                lastPowers.remove(motor);
                motor.setVelocity(rpm * FLYWHEEL_ENCODER_CPR / 60.0);
            }
        } catch (RuntimeException error) {
            reportAdapterError(key, error);
            try {
                motor.setPower(0.0);
                lastPowers.put(motor, 0.0);
            } catch (RuntimeException stopError) {
                reportAdapterError(key + " emergency stop", stopError);
            }
        }
    }

    private static int roundedVelocity(double ticksPerSecond) {
        long rounded = Math.round(ticksPerSecond);
        if (rounded > Integer.MAX_VALUE) {
            return Integer.MAX_VALUE;
        }
        if (rounded < Integer.MIN_VALUE) {
            return Integer.MIN_VALUE;
        }
        return (int) rounded;
    }

    private static boolean allPresent(Object... devices) {
        for (Object device : devices) {
            if (device == null) {
                return false;
            }
        }
        return true;
    }

    private static double clip(double value, double minimum, double maximum) {
        return Math.max(minimum, Math.min(maximum, value));
    }

    private static final class ShotModel {
        private final String mean;
        private final String std;
        private final List<String> neurons = new ArrayList<>();
        private final String b2;

        private ShotModel(
                double[] mean,
                double[] std,
                double[][] w1,
                double[] b1,
                double[] w2,
                double b2) {
            this.mean = record(mean);
            this.std = record(std);
            for (int index = 0; index < w1.length; index++) {
                neurons.add(record(
                        w1[index][0], w1[index][1], w1[index][2], b1[index], w2[index]));
            }
            this.b2 = record(b2);
        }

        private static ShotModel from(JSONObject json) throws JSONException {
            double[] mean = vector(json.getJSONArray("mean"), 3);
            double[] std = vector(json.getJSONArray("std"), 3);
            JSONArray w1Values = json.getJSONArray("w1");
            JSONArray b1Values = json.getJSONArray("b1");
            JSONArray w2Values = json.getJSONArray("w2");
            int hidden = w1Values.length();
            if (hidden == 0 || b1Values.length() != hidden || w2Values.length() != hidden) {
                throw new JSONException("Invalid shot model hidden-layer dimensions");
            }

            double[][] w1 = new double[hidden][];
            for (int index = 0; index < hidden; index++) {
                w1[index] = vector(w1Values.getJSONArray(index), 3);
            }
            double[] b1 = vector(b1Values, hidden);
            double[] w2 = vector(w2Values, hidden);
            double b2 = finite(json.getDouble("b2"));
            return new ShotModel(mean, std, w1, b1, w2, b2);
        }

        private static double[] vector(JSONArray values, int size) throws JSONException {
            if (values.length() != size) {
                throw new JSONException("Invalid shot model vector dimension");
            }
            double[] vector = new double[size];
            for (int index = 0; index < size; index++) {
                vector[index] = finite(values.getDouble(index));
            }
            return vector;
        }

        private static double finite(double value) throws JSONException {
            if (!Double.isFinite(value)) {
                throw new JSONException("Shot model values must be finite");
            }
            return value;
        }

        private static String record(double... values) {
            StringBuilder record = new StringBuilder();
            for (int index = 0; index < values.length; index++) {
                if (index > 0) {
                    record.append('\u001f');
                }
                record.append(Double.toString(values[index]));
            }
            return record.toString();
        }

        private void addTo(NativeBatch.Builder input) {
            input.add("shotModel.mean", mean);
            input.add("shotModel.std", std);
            for (String neuron : neurons) {
                input.add("shotModel.neuron", neuron);
            }
            input.add("shotModel.b2", b2);
        }
    }

    private static final class Commands {
        private double frontLeft;
        private DcMotor.ZeroPowerBehavior driveZeroPower;
        private double backLeft;
        private double backRight;
        private double frontRight;
        private double leftFlywheelRpm;
        private double rightFlywheelRpm;
        private boolean leftBrake;
        private boolean rightBrake;
        private double intakePower;
        private Double loaderPower;
        private boolean loaderPresent;
        private boolean resetImuYaw;

        private static Commands from(NativeBatch output, boolean hardwareLoaderPresent) {
            Commands commands = new Commands();
            commands.frontLeft = output.getDouble("drive.fl", 0.0);
            String driveZeroPower = output.get("drive.zeroPower");
            if (driveZeroPower != null) {
                if ("FLOAT".equals(driveZeroPower)) {
                    commands.driveZeroPower = DcMotor.ZeroPowerBehavior.FLOAT;
                } else if ("BRAKE".equals(driveZeroPower)) {
                    commands.driveZeroPower = DcMotor.ZeroPowerBehavior.BRAKE;
                } else {
                    throw new IllegalArgumentException("invalid drive.zeroPower: " + driveZeroPower);
                }
            }
            commands.backLeft = output.getDouble("drive.bl", 0.0);
            commands.backRight = output.getDouble("drive.br", 0.0);
            commands.frontRight = output.getDouble("drive.fr", 0.0);
            commands.leftFlywheelRpm = output.getDouble("fly.leftRpm", 0.0);
            commands.rightFlywheelRpm = output.getDouble("fly.rightRpm", 0.0);
            commands.leftBrake = output.getBoolean("fly.leftBrake", true);
            commands.rightBrake = output.getBoolean("fly.rightBrake", true);
            commands.intakePower = output.getDouble("intake.power", 0.0);
            if (output.get("loader.power") != null) {
                commands.loaderPower = output.getDouble("loader.power", LOADER_STOP_POWER);
            }
            commands.loaderPresent = output.getBoolean("loader.present", hardwareLoaderPresent);
            commands.resetImuYaw = output.getBoolean("resetImuYaw", false);
            return commands;
        }
    }
}
