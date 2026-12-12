package org.firstinspires.ftc.teamcode

import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.IMU
import com.qualcomm.robotcore.hardware.CRServo
import com.qualcomm.robotcore.hardware.Servo
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit
import kotlin.math.abs

/**
 * ============ DRIVE BACKUP — the OpMode you run when nothing else works ============
 *
 * Drivetrain, flywheel, intake, loader and one gamepad. That is the whole list.
 * No camera, no vision, no Road Runner, no odometry solver, no NextFTC, no
 * native library. If the vision stack, the localization stack, the hub
 * configuration or the Rust toolchain is broken, this still scores.
 *
 * WHAT IT REUSES (deliberately):
 *   * [DriveConfig.mix] and the [DriveConfig] polarity flags — the same proven
 *     table the main TeleOp and Road Runner both read, so the robot drives the
 *     SAME WAY here as it does in "BioBuzz TeleOp". Do not inline a private
 *     copy of the mixing matrix; that is exactly how the two paths drifted
 *     apart before (see the DriveConfig docs).
 *   * The hardware names and mechanism geometry in globals.kt
 *     ([FlywheelLeftMotor], [FLYWHEEL_MOTOR_ENCODER_CPR], …)
 *     …) so a re-measured constant fixes this OpMode and the main one together.
 *   * The IMU orientation from NativeRobot — same mounting, same heading sign.
 *
 * IT REUSES NOTHING ELSE. In particular it does NOT build the [FlyWheel],
 * [Intake] or [Loader] classes, because those give up permanently: one failed
 * hardware access sets `missing = true` forever. That is the correct call for a
 * match OpMode, where a dead subsystem should stop being retried, and the wrong
 * call here — this OpMode's entire job is to keep trying. See [DeviceRef].
 *
 * ============ NOTHING HERE EVER GIVES UP ============
 *
 * The Expansion Hub drops off the USB bus mid-match. Sometimes it comes back,
 * sometimes it does not, and it does it to everybody. Three rules follow, and
 * they are the reason this file is longer than a teleop has any right to be:
 *
 *   1. NO ACCESS IS UNGUARDED. Every read and write goes through [DeviceRef],
 *      which catches the throw, counts it and returns a fallback. A dropped hub
 *      costs one loop tick, never the match.
 *   2. NO DEVICE IS EVER CONDEMNED. A fault drops the cached device object and
 *      the handle re-resolves it from the hardware map a moment later, so a hub
 *      that reconnects is picked back up with no restart and no input from the
 *      driver. There is no `missing` flag to get stuck on.
 *   3. THE LOOP NEVER THROWS. No allocation of exceptions per tick either —
 *      re-resolution is rate limited to [RESCAN_SECONDS] so a device that is
 *      simply absent does not build an exception every 20 ms.
 *
 * The SDK owns the actual USB reconnect; [serviceHubs] only does the two things
 * it does not: it tells the driver when the link is down, and when a hub that
 * had dropped answers again it clears the bulk cache, whose values were frozen
 * at the moment of the disconnect and would otherwise make the recovered hub
 * look like it is still dead.
 *
 * ============ ENCODERS ============
 *
 * Read on every motor except the intake, which has none fitted. Flywheel and
 * drive both report ENCODER-DERIVED values on the Driver Station, because "the
 * motor is being commanded" and "the wheel is turning" are different facts and
 * only the encoder knows the second one.
 *
 * Drive control itself stays open loop (`RUN_WITHOUT_ENCODER` + power): a
 * velocity loop on the drivetrain adds a failure mode (a dead encoder commanding
 * full power) for no benefit in a backup. The encoder is used as an
 * INSTRUMENT — a wheel reading 0 while its three partners read 1200 is a broken
 * chain, and that is worth seeing. The flywheel is the opposite case and does
 * run closed loop — but in SOFTWARE on power ([velocityPower]), because hitting
 * a repeatable RPM is the whole point of it — and the two wheels are trimmed
 * against each other's measured rpm on top of that, since a pair running at
 * different speeds throws the ball sideways. The hub's own RUN_USING_ENCODER
 * loop is deliberately not used: it saturates far above the commanded RPM.
 *
 * Controller controls (this gamepad's axes are reported rotated — see
 * updateDrive; verify with the "sticks LX LY RX RY" telemetry line):
 *   left stick    drive forward / back AND strafe left / right (one stick)
 *   right stick   turn left / right
 *   R1            intake toggle ON/OFF
 *   RT (full)     flywheel to 3000 RPM max (not just >30%)
 *   X hold        loader feed (+power)
 *   Y hold        loader reverse (-power, jam clear)
 *   RB            slow mode (40% drive power)
 *   START         zero the IMU heading
 */
@TeleOp(name = "BioBuzz Drive Backup", group = "TeleOp")
class BioBuzzDriveBackup : LinearOpMode() {

    // ------------------------------------------------------------------ devices
    //
    // Constructed eagerly, RESOLVED lazily. The lambdas capture `this` and
    // nothing else, so no hardware is touched until runOpMode() — the SDK
    // builds OpMode instances at registration time, when hardwareMap is not
    // there yet.

    private val driveRefs = listOf(
        Triple(DrivetrainFrontLeft, DriveConfig.FL_REVERSED, "FL"),
        Triple(DrivetrainFrontRight, DriveConfig.FR_REVERSED, "FR"),
        Triple(DrivetrainBackLeft, DriveConfig.BL_REVERSED, "BL"),
        Triple(DrivetrainBackRight, DriveConfig.BR_REVERSED, "BR"),
    ).map { (name, reversed, label) -> DeviceRef(label) { driveMotor(name, reversed) } }

    private val flywheelRefs = listOf(
        Triple(FlywheelLeftMotor, FLYWHEEL_LEFT_REVERSED, "L"),
        Triple(FlywheelRightMotor, FLYWHEEL_RIGHT_REVERSED, "R"),
    ).map { (name, reversed, label) -> DeviceRef(label) { flywheelMotor(name, reversed) } }

    private val intakeRef = DeviceRef("intake") { intakeMotor() }
    private val loaderRef = DeviceRef("loader") { loaderServo() }
    private val imuRef = DeviceRef("imu") { imuDevice() }

    // ------------------------------------------------------------------- state
    // Mirrored so telemetry can report what was APPLIED, not what was asked for.
    // If a hub is down these keep their last value and the fault counters move.

    private var drivePower = DoubleArray(DRIVE_MOTORS)

    // Flywheel, in rpm throughout: what the trigger asked for, what each wheel
    // is measured to be doing, and the setpoint each is actually being given
    // (which is the target, until the sync trim bends it — see [trimSetpoints]).
    private var flywheelTarget = 0.0
    private val flywheelMeasured = DoubleArray(FLYWHEEL_MOTORS) { Double.NaN }
    private val flywheelSetpoint = DoubleArray(FLYWHEEL_MOTORS)
    private var syncEngaged = false

    // Intake toggle state: R1 (right bumper) toggles intake ON/OFF
    private var intakeToggled = false
    private var lastR1Pressed = false
    private var intakePower = 0.0
    private var loaderPower = 0.0
    private var heading = 0.0
    private var imuOk = false

    private var hubs: List<LynxModule> = emptyList()
    private var hubsNextScanAt = 0.0
    private var hubsWereLost = false

    override fun runOpMode() {
        warmUp()

        telemetry.addLine("BioBuzz Drive Backup — drive + flywheel + intake + loader")
        val missing = missingDevices()
        telemetry.addLine(if (missing.isEmpty()) "all devices found" else "MISSING: ${missing.joinToString(" ")}")
        telemetry.addLine(if (imuRef.everSeen) "imu found" else "imu not configured — heading unavailable")
        telemetry.addLine("R1 intake toggle  RT flywheel (0-3000 RPM)")
        telemetry.addLine("X hold loader feed   Y hold reverse   RB slow drive")
        telemetry.addLine("START zero heading")
        telemetry.update()

        waitForStart()

        while (opModeIsActive()) {
            serviceHubs()
            updateDrive()
            updateFlywheel()
            updateIntake()
            updateLoader()
            updateImu()
            report()
            // Detect R1 press for intake toggle (not hold)
            val r1Pressed = gamepad1.right_bumper
            if (r1Pressed && !lastR1Pressed) {
                intakeToggled = !intakeToggled
            }
            lastR1Pressed = r1Pressed
        }

        stopEverything()
    }

    // ================================================================ mechanism

    private fun updateDrive() {
        // This gamepad reports its axes in a rotated order — measured on the
        // robot 2026-12-11 (left stick up/down showed up in right_stick_x,
        // left stick left/right in left_stick_y, right stick left/right in
        // left_stick_x). So the physical sticks map to SDK fields as:
        //   left stick vertical   -> right_stick_x
        //   left stick horizontal -> left_stick_y
        //   right stick horizontal-> left_stick_x
        // Check the "sticks LX LY RX RY" telemetry line: move one physical
        // stick and the matching field is the one that moves.
        val forward = deadzone(-gamepad1.right_stick_x.toDouble())
        val strafe = deadzone(gamepad1.left_stick_y.toDouble())
        val turn = deadzone(gamepad1.left_stick_x.toDouble())

        val scale = if (gamepad1.right_bumper) SLOW_SCALE else 1.0
        val wheels = DriveConfig.mix(forward, strafe, turn)

        drivePower = DoubleArray(DRIVE_MOTORS) { (wheels[it] * scale).coerceIn(-1.0, 1.0) }
        driveRefs.forEachIndexed { index, ref ->
            val power = drivePower[index]
            ref.withDevice { it.power = power }
        }
    }

    /**
     * The right trigger is the throttle: full squeeze (1.0) = FLYWHEEL_TELEOP_MAX_RPM (3000 RPM).
     * Releasing it stops both wheels, so there is no armed state a panicked driver can leave on.
     *
     * The wheel runs OPEN LOOP on power, and the velocity loop is closed in
     * software here ([velocityPower]) instead of the hub's RUN_USING_ENCODER
     * PID. The hub loop is feedforward-dominated and saturates at a multiple
     * of the commanded RPM — command 500 and the wheels sit at 3000 — so this
     * OpMode drives power from the measured encoder itself, with the same
     * feedforward + P gains the main TeleOp's [FlyWheel] uses (see
     * nextYellowJacket in motors.kt). Stop is simply a power of zero.
     *
     * Full trigger range (0.0–1.0) is used, capped at FLYWHEEL_TELEOP_MAX_RPM.
     * Motors can pull higher current during spin-up from stop - this is expected.
     */
    private fun updateFlywheel() {
        val throttle = gamepad1.right_trigger.toDouble()
        // Use full trigger range (0.0-1.0) mapped to 0-3000 RPM; no deadzone threshold
        flywheelTarget = if (throttle > 0.0) throttle.coerceAtMost(1.0) * FLYWHEEL_TELEOP_MAX_RPM else 0.0

        // Measure before commanding: the trim below is a function of what the
        // wheels are doing, not of what they were last told to do.
        flywheelRefs.forEachIndexed { index, ref ->
            flywheelMeasured[index] = ref.withDevice { rpmOf(it) } ?: Double.NaN
        }

        syncEngaged = trimSetpoints()
        flywheelRefs.forEachIndexed { index, ref ->
            ref.withDevice { it.power = velocityPower(flywheelSetpoint[index], flywheelMeasured[index]) }
        }
    }

    /**
     * Power for one wheel at [setpoint] rpm given its [measured] rpm: feedforward
     * (full power at the motor's free speed) plus a static term to break stiction,
     * plus a P term on the error. Negative feedback throughout — a wheel running
     * fast is driven HARDER DOWN, which is what the hub's velocity loop failed to
     * do. A missing encoder reading degrades to feedforward only.
     */
    private fun velocityPower(setpoint: Double, measured: Double): Double {
        if (setpoint <= 0.0) return 0.0
        val error = if (measured.isFinite()) setpoint - measured else 0.0
        return (FLYWHEEL_KV * setpoint + FLYWHEEL_STATIC_FF + FLYWHEEL_KP * error).coerceIn(-1.0, 1.0)
    }

    /**
     * Fills [flywheelSetpoint] and reports whether the pair is being trimmed
     * against each other.
     *
     * Both wheels are commanded the same speed so the ball leaves straight, but
     * commanded-equal is not the same as measured-equal: friction, belt tension
     * and motor wear all differ between the two. So each wheel's setpoint is
     * nudged by [SYNC_GAIN] times its error against the pair average, clamped to
     * [SYNC_TRIM_LIMIT_FRACTION] of the target. [velocityPower] closes the rest
     * of the loop; this only has to steer it.
     *
     * The trim engages only when BOTH wheels are genuinely spinning. Before that
     * — during spin-up, or when one wheel has died or its hub is away — a
     * wounded wheel would otherwise drag its healthy partner down with it, which
     * is precisely the failure this OpMode exists to survive. In that state both
     * are simply given the full target and the pair is reported as open loop.
     */
    private fun trimSetpoints(): Boolean {
        val target = flywheelTarget
        val left = flywheelMeasured[0]
        val right = flywheelMeasured[1]

        val bothRunning = target > 0.0 &&
            left.isFinite() && right.isFinite() &&
            left >= target * SYNC_MIN_RPM_FRACTION &&
            right >= target * SYNC_MIN_RPM_FRACTION
        if (!bothRunning) {
            for (index in 0 until FLYWHEEL_MOTORS) flywheelSetpoint[index] = target
            return false
        }

        val average = (left + right) / 2.0
        val limit = target * SYNC_TRIM_LIMIT_FRACTION
        for (index in 0 until FLYWHEEL_MOTORS) {
            val trim = (SYNC_GAIN * (average - flywheelMeasured[index])).coerceIn(-limit, limit)
            flywheelSetpoint[index] = (target + trim).coerceIn(0.0, FLYWHEEL_TELEOP_MAX_RPM)
        }
        return true
    }

    private fun updateIntake() {
        // R1 toggles intake ON/OFF using the toggle state detected in runOpMode loop
        val power = if (intakeToggled) INTAKE_POWER else 0.0
        intakePower = power

        // Open loop and encoder-free by design: this is the one motor with no
        // encoder fitted, so there is nothing to read even if we wanted to.
        intakeRef.withDevice { it.power = power }
    }

    /**
     * The loader is a CRServo, controlled exactly like the "Servo Test" OpMode
     * (which is proven on this robot): `hardwareMap.get("loader") as CRServo`,
     * then power straight from the buttons every loop — X held = feed (+1.0),
     * Y held = reverse (-1.0, jam clear), nothing held = stop (0.0).
     */
    private fun updateLoader() {
        val power = when {
            gamepad1.x -> LOADER_FEED_POWER
            gamepad1.y -> -LOADER_FEED_POWER
            else -> 0.0
        }
        loaderPower = power
        loaderRef.withDevice { it.power = power }
    }

    /**
     * Optional by design. The IMU is read for heading only — a rough "which way
     * am I facing" for the driver — and never feeds the drivetrain, so a missing
     * or late BNO055 costs nothing but one telemetry line. The last good heading
     * is held so a dropout shows as a stale-but-sane number, not as zero.
     */
    private fun updateImu() {
        if (gamepad1.start) imuRef.withDevice { it.resetYaw() }

        val read = imuRef.withDevice { it.robotYawPitchRollAngles.getYaw(AngleUnit.DEGREES) }
        imuOk = read != null
        if (read != null) heading = read
    }

    private fun stopEverything() {
        driveRefs.forEach { ref -> ref.withDevice { it.power = 0.0 } }
        flywheelRefs.forEach { ref -> ref.withDevice { it.power = 0.0 } }
        intakeRef.withDevice { it.power = 0.0 }
        loaderRef.withDevice { it.power = 0.0 }
    }

    // =========================================================== hub supervision

    /**
     * Keeps an eye on the Lynx modules themselves. The SDK owns the USB
     * reconnect; this adds the two pieces of glue it does not provide.
     */
    private fun serviceHubs() {
        val modules = pollHubs()
        val lost = modules.any { notResponding(it) }

        if (lost) {
            hubsWereLost = true
        } else if (hubsWereLost) {
            // The hub answered again. Its bulk cache still holds the values from
            // just before the drop, and stale cached values are exactly what
            // makes a recovered hub look like a dead one. One clear fixes it.
            hubsWereLost = false
            modules.forEach { module ->
                try {
                    module.clearBulkCache()
                } catch (_: Exception) {
                    // Still flapping; the next loop will try again.
                }
            }
        }
    }

    private fun pollHubs(): List<LynxModule> {
        if (hubs.isEmpty() && runtime >= hubsNextScanAt) {
            hubs = try {
                hardwareMap.getAll(LynxModule::class.java).toList()
            } catch (_: Exception) {
                emptyList()
            }
            if (hubs.isEmpty()) hubsNextScanAt = runtime + RESCAN_SECONDS
        }
        return hubs
    }

    private fun notResponding(module: LynxModule): Boolean =
        try {
            module.isNotResponding()
        } catch (_: Exception) {
            true
        }

    private fun hubSummary(): String {
        val modules = pollHubs()
        if (modules.isEmpty()) return "no hubs detected"
        val lost = modules.count { notResponding(it) }
        return when {
            lost == 0 -> "${modules.size} hub(s) ok"
            lost == modules.size -> "ALL HUBS LOST — retrying"
            else -> "$lost/${modules.size} hub(s) LOST — retrying"
        }
    }

    // ================================================================= telemetry

    private fun report() {
        telemetry.addText("hubs", hubSummary())
        // Raw stick fields, one at a time: move ONE stick and watch which value
        // moves, so a controller that reports its axes in a different order is
        // visible immediately instead of guessed at.
        telemetry.addText(
            "sticks LX LY RX RY",
            "LX %+.2f LY %+.2f RX %+.2f RY %+.2f".fmt(
                gamepad1.left_stick_x,
                gamepad1.left_stick_y,
                gamepad1.right_stick_x,
                gamepad1.right_stick_y,
            ),
        )
        telemetry.addText("FL FR BL BR", drivePower.joinToString(" ") { "%+.2f".fmt(it) })
        telemetry.addText("wheel t/s", encoderSpeeds())
        telemetry.addText("heading", headingLabel())
        telemetry.addText("fly rpm", flywheelMeasuredLabel())
        telemetry.addText("fly set", flywheelSetpointLabel())
        telemetry.addText("intake", intakeLabel())
        telemetry.addText("loader", loaderLabel())
        telemetry.addText("faults", faultLabel())
        telemetry.update()
    }

    /** Per-wheel encoder velocity in ticks/s; "--" means the device did not answer. */
    private fun encoderSpeeds(): String =
        driveRefs.joinToString(" ") { ref ->
            ref.withDevice { "%.0f".fmt(it.velocity) } ?: "--"
        }

    /** Encoder-derived rpm per wheel; "--" means the device did not answer. */
    private fun flywheelMeasuredLabel(): String =
        flywheelMeasured.joinToString(" ") { if (it.isFinite()) "%.0f".fmt(it) else "--" }

    /**
     * The setpoint each wheel is being given, and whether the sync trim is
     * holding them together. "sync" means both wheels are up and being trimmed
     * against each other; "open" means they are only getting the raw target,
     * which is normal on spin-up and is what you see if one wheel has dropped
     * out — the healthy wheel keeps its full speed in that case.
     */
    private fun flywheelSetpointLabel(): String {
        val pair = flywheelSetpoint.joinToString(" ") { "%.0f".fmt(it) }
        val state = when {
            flywheelTarget <= 0.0 -> "off"
            syncEngaged -> "sync"
            else -> "open"
        }
        return "$pair  $state"
    }

    private fun intakeLabel(): String = when {
        !intakeRef.everSeen -> "missing"
        intakeToggled -> "ON"
        else -> "off"
    }

    /** A dropout shows as the last good heading marked stale, never as a false zero. */
    private fun headingLabel(): String = when {
        !imuRef.everSeen -> "not configured"
        imuOk -> "%.0f deg".fmt(heading)
        else -> "%.0f deg (last)".fmt(heading)
    }

    private fun loaderLabel(): String =
        if (!loaderRef.everSeen) "missing"
        else "%+.1f".fmt(loaderPower)

    /**
     * Fault totals plus the most recent message. Non-zero here is information,
     * not an alarm: one or two means a hub hiccuped and recovered, and the
     * devices named in the message are back in service unless the fault count
     * is still climbing.
     */
    private fun faultLabel(): String {
        val total = totalFaults()
        if (total == 0) return "none"
        return "$total  ${lastFaultText()}"
    }

    private fun totalFaults(): Int =
        driveRefs.sumOf { it.faults } + flywheelRefs.sumOf { it.faults } +
            intakeRef.faults + loaderRef.faults + imuRef.faults

    private fun lastFaultText(): String =
        (driveRefs + flywheelRefs).mapNotNull { it.lastFault }
            .plus(listOfNotNull(intakeRef.lastFault, loaderRef.lastFault, imuRef.lastFault))
            .firstOrNull()
            ?.take(MAX_FAULT_CHARS)
            ?: "-"

    // ============================================================ device plumbing

    private fun warmUp() {
        (driveRefs + flywheelRefs).forEach { it.acquire() }
        intakeRef.acquire()
        loaderRef.acquire()
        imuRef.acquire()
    }

    private fun missingDevices(): List<String> =
        (driveRefs + flywheelRefs).filterNot { it.everSeen }.map { it.label } +
            listOfNotNull(
                "intake".takeIf { !intakeRef.everSeen },
                "loader".takeIf { !loaderRef.everSeen },
            )

    private fun driveMotor(name: String, reversed: Boolean): DcMotorEx? =
        hardwareMap.tryGet(DcMotorEx::class.java, name)?.apply {
            direction = directionOf(reversed)
            zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE
            mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
            power = 0.0
        }

    private fun flywheelMotor(name: String, reversed: Boolean): DcMotorEx? =
        hardwareMap.tryGet(DcMotorEx::class.java, name)?.apply {
            direction = directionOf(reversed)
            zeroPowerBehavior = DcMotor.ZeroPowerBehavior.FLOAT
            // Open loop on power; the velocity loop is closed in software
            // (see velocityPower), because the hub's RUN_USING_ENCODER loop
            // saturates well above the commanded RPM.
            mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
            power = 0.0
        }

    private fun rpmOf(motor: DcMotorEx): Double =
        motor.velocity * 60.0 / FLYWHEEL_MOTOR_ENCODER_CPR

    private fun intakeMotor(): DcMotor? =
        hardwareMap.tryGet(DcMotor::class.java, IntakeMotor)?.apply {
            direction = DcMotorSimple.Direction.FORWARD
            zeroPowerBehavior = DcMotor.ZeroPowerBehavior.FLOAT
            mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
            power = 0.0
        }

    private fun loaderServo(): CRServo? = hardwareMap.get(LoaderServoName) as? CRServo

    /** Orientation copied from NativeRobot so the heading sign matches the rest of the robot. */
    private fun imuDevice(): IMU? =
        hardwareMap.tryGet(IMU::class.java, RR_IMU_NAME)?.apply {
            initialize(
                IMU.Parameters(
                    RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                        RevHubOrientationOnRobot.UsbFacingDirection.UP,
                    ),
                ),
            )
        }

    private fun directionOf(reversed: Boolean): DcMotorSimple.Direction =
        if (reversed) DcMotorSimple.Direction.REVERSE else DcMotorSimple.Direction.FORWARD

    private fun deadzone(value: Double): Double =
        if (abs(value) < TELEOP_INPUT_DEADZONE) 0.0 else value

    /**
     * A lazily resolved hardware handle that never gives up.
     *
     * [acquire] resolves the device on demand and caches it; [withDevice] runs
     * an access against it and, if that access throws, drops the reference so
     * the next call resolves a fresh one. Between them a device that vanishes
     * and returns — the Expansion Hub's favourite trick — is picked back up
     * automatically and a fault costs one loop tick instead of the match.
     *
     * Re-resolution is rate limited to [RESCAN_SECONDS]. Without that, a device
     * that is simply not configured would build a fresh exception every loop
     * tick, which is a real cost at 50 Hz and buys nothing.
     */
    private inner class DeviceRef<T : Any>(val label: String, private val resolve: () -> T?) {
        private var cached: T? = null
        private var nextAttemptAt = 0.0

        /** True once the device has ever answered — telemetry only. */
        var everSeen = false
            private set

        /** Faults since the OpMode started — telemetry only. */
        var faults = 0
            private set

        /** Message from the most recent fault, kept for post-match diagnosis. */
        var lastFault: String? = null
            private set

        fun acquire(): T? {
            cached?.let { return it }
            val now = runtime
            if (now < nextAttemptAt) return null

            cached = try {
                resolve()
            } catch (e: Exception) {
                note(e)
                null
            }
            if (cached != null) {
                everSeen = true
            } else {
                nextAttemptAt = now + RESCAN_SECONDS
            }
            return cached
        }

        /** Runs [action] against the device, or returns null if it is unavailable or throws. */
        fun <R> withDevice(action: (T) -> R): R? {
            val device = acquire() ?: return null
            return try {
                action(device)
            } catch (e: Exception) {
                note(e)
                cached = null
                nextAttemptAt = runtime + RESCAN_SECONDS
                null
            }
        }

        private fun note(e: Exception) {
            faults++
            lastFault = "$label: ${e.message ?: e.javaClass.simpleName}"
        }
    }

    private companion object {
        const val DRIVE_MOTORS = 4
        const val FLYWHEEL_MOTORS = 2
        const val SLOW_SCALE = 0.4
        const val INTAKE_POWER = 1.0
        const val RESCAN_SECONDS = 0.25
        const val MAX_FAULT_CHARS = 40
        const val LOADER_FEED_POWER = 1.0

        // Software velocity loop gains, identical to the main TeleOp's FlyWheel
        // (nextYellowJacket in motors.kt): full power at the motor's free speed,
        // a small static term to break stiction, and P on the measured error.
        const val FLYWHEEL_KV = 1.0 / FLYWHEEL_MOTOR_MAX_RPM
        const val FLYWHEEL_KP = FLYWHEEL_KV
        const val FLYWHEEL_STATIC_FF = 0.03

        // Flywheel sync trim. Deliberately gentle: the software loop above does
        // the real work, so this only has to pull two speeds together slowly
        // enough that the pair cannot hunt. A wheel has to reach half the
        // target before either is trimmed, so a stalled partner is left to
        // catch up on its own instead of being compensated for forever.
        const val SYNC_GAIN = 0.4
        const val SYNC_TRIM_LIMIT_FRACTION = 0.15
        const val SYNC_MIN_RPM_FRACTION = 0.5
    }
}
