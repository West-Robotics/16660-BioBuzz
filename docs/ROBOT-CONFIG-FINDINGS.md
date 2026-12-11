# Robot configuration findings — port these into every branch

Measured on the real robot, 2026-12-10. Nothing in this file is an OpMode
preference or a style choice. Each item is a fact about **the physical robot
and the controller on the Driver Station**, so every branch that touches this
hardware is wrong in the same way until it is fixed.

Implemented on `no-rust-master` in commits `359edd4` (loader, flywheel
ceiling), `2f119d7` (first stick remap) and `b74d4f5` (the axes fix that
replaces it, after measuring one axis at a time). Every other branch still
needs the work described here; see the per-branch checklist at the end.

**Read the "Verified how" line before you argue with an item.** The loader
finding is proven. The stick finding's *axis assignment* is proven and its
*signs* are partly inferred — that distinction is called out where it
matters, because getting a sign wrong on a drive train sends the robot the
wrong way at speed.

---

## Finding 1 — the `loader` device is a CONTINUOUS-ROTATION servo

**Verified how:** the driver's own `Servo Test` OpMode works, and it does
`hardwareMap.get("loader") as CRServo`. Reading the same device as a
positional `Servo` does nothing. README Chapter 5 independently lists it as
"Continuous rotation", on Control Hub servo port 0.

### What this breaks

`CRServo` is not a subtype of `Servo`, so a `Servo` lookup does not fail
loudly — it returns nothing:

* `hardwareMap.tryGet(Servo::class.java, "loader")` returns **null**, so
  every write is silently dropped. This is exactly why the loader never
  moved in `BioBuzzDriveBackup`.
* `hardwareMap.get(Servo::class.java, "loader")` **throws**.
* A CRServo has no position. `servo.position = 0.85` is meaningless on it;
  the only control is `power` in `[-1.0, 1.0]`, and `0.0` is "stop", not
  "go to the middle".

### Known-wrong sites on `master` (all still broken)

| File | Line | Problem |
|---|---|---|
| `TeamCode/.../hardware.kt` | 115 | `loaderServo = has(Servo::class.java, LoaderServoName)` — the probe reports the loader as not configured, so pre-flight says the loader is missing. |
| `TeamCode/.../PreFlightCheck.kt` | 347–349 | `hardwareMap.get(Servo::class.java, ...)` then `servo.position = LOADER_HOME_POSITION` — throws, caught, reported as `FAIL Loader`. |
| `TeamCode/.../motors.kt` | 608–710 | The `Loader` `Mechanism` is built on `NextServo(LoaderServoName)` and positional writes, so the main TeleOp cannot feed a ball. |
| `TeamCode/.../BioBuzzDriveBackup.kt` | — | **Fixed** on `no-rust-master`. |

On the Rust branches the same assumption lives in:

* `TeamCode/rust/src/hardware.rs:245` — `has(hardware.try_get_servo(LOADER_SERVO_NAME))`
* `TeamCode/rust/src/motors.rs` — the `ServoOutput` trait and `set_position`
* `TeamCode/rust/src/diagnostic_runtime.rs` — `loader_position` (lines 279,
  297, 341, 363, 840, 1149) and the `PreflightLoaderCommand::Home { position }`
  path

### What correct code looks like

```kotlin
private fun loaderServo(): CRServo? =
    hardwareMap.tryGet(CRServo::class.java, LoaderServoName)?.apply { power = 0.0 }
```

and drive it by power. The backup's scheme is a reasonable default: hold X to
feed, Y to reverse and clear a jam, nothing held means stop.

### The `globals.kt` constants are positional and need re-expression

`LOADER_HOME_POSITION` (0.0), `LOADER_STROKE_END_POSITION` (1.0),
`LOADER_STROKE_MS` (800.0) and `LOADER_RETRACT_MS` (600.0) only make sense
for a positional servo. For a CRServo the meaningful quantities are a
**power** and a **duration**. Either repurpose them (`LOADER_FEED_POWER`,
`LOADER_FEED_MS`) or delete them — do not leave four constants whose names
claim a position model the hardware cannot do.

### The one legitimate alternative

If the team ever wants position control, it is a **two-part** change:
reprogram the servo to position mode, **and** change its type in the Driver
Station's Robot Configuration to `Servo`. Doing one without the other is what
produced this bug. The Robotics Team's current answer is "leave it
continuous and drive it by power", matching `Servo Test`.

---

## Finding 2 — every SDK stick field on this controller carries the wrong axis

**Verified how:** stick-by-stick measurement on the running robot, one axis
at full deflection at a time. This supersedes an earlier, partly wrong table:
a first pass inferred the order from behaviour alone and got the *left* stick
backwards, which shipped a build whose left stick drove instead of strafed —
the "the sticks are swapped" complaint. Measure one axis at a time.

| Stick moved | What the robot did | So that SDK field carries |
|---|---|---|
| left stick, left / right | drove **forward / back** | the left stick's horizontal — `right_stick_x` |
| left stick, up | strafed | the left stick's vertical — `left_stick_x` |
| right stick, left / right | turned | the right stick's horizontal — `left_stick_y` |
| right stick, up | **nothing at all** | the right stick's vertical — `right_stick_y` (dead) |

The SDK's field names carry neither the stick nor the axis of the same name.
The trap is the left stick: **its two axes are exchanged** between
`left_stick_x` and `right_stick_x`. So the obvious, standard-looking drive
code — `-left_stick_y` for forward, `left_stick_x` for strafe,
`right_stick_x` for turn — does not merely feel odd here, it puts strafe on
the left stick's up/down and drive on its left/right. That is the state of
every branch today.

### The corrected reads

```kotlin
// signs follow DriveConfig.mix: +forward, +strafe = right, +turn = right
val forward = -gamepad1.left_stick_x
val strafe =  -gamepad1.right_stick_x
val turn =    -gamepad1.left_stick_y
```

**Signs are the soft part; the axis assignment above is measured.** The two
signs off the left stick are inferred from behaviour, and the strafe one from
a hedged report ("it went left, I think, maybe right"), so treat it as the
least certain of the three:

* `forward = -left_stick_x` — from "left stick pushed right drives forward,
  and left drives backward", read through the current `forward =
  -right_stick_x`. That is a sign flip of the forward axis, so the negation
  follows; which way *up* goes is then the axis convention, not a second
  measurement.
* `strafe = -right_stick_x` — the same deduction carried onto the axis the
  left stick's horizontal landed on.
* `turn = -left_stick_y` — unchanged from the previous build, which was
  already turning from the right stick's left/right. Its **direction is
  unverified**: the driver only reported that the robot "sort of tries to
  spin".

If a direction comes out mirrored on the robot, flip that single sign here
and nothing else.

The way to settle any of it in one run: `BioBuzzDriveBackup` prints a
`sticks LX LY RX RY` telemetry line with the four raw axis values. Push one
stick at a time and read which number moves and which way it moves — that is
the measurement, no inference required.

### Where it is wrong

* `TeamCode/.../BioBuzzTeleOp.kt:207–209` — the main TeleOp, which will feel
  exactly as broken as the backup did.
* `TeamCode/.../BioBuzzDriveBackup.kt` — **fixed** on `no-rust-master`.
* The Rust branches' driver-input adapter.
* Any Road Runner / bench OpMode that reads sticks directly.

### Do this once, in one place

The worst outcome is a fourth copy of this mapping. Put the three reads (and
the signs) behind one shared helper — e.g. a `DriverInput` object — and have
every OpMode and both language paths read that. The next time the controller
is swapped, or a stick's sign is found to be wrong, it is then a one-line
change instead of a robot-wide audit.

### If the controller has an X/D switch

Check the back of the controller. A Logitech F310/F710 in **D (DirectInput)**
mode is the usual cause of an axis order like this, and moving the switch to
**X** may restore the standard order. Treat that as a separate question from
the fix above:

* Remapping the code makes the robot drivable with the controller as it is.
* Flipping the switch changes the axis order **back**, which means the remap
  must be re-measured and possibly reverted.

Pick one and write down which. Do not leave the team with code that silently
depends on a switch position nobody records. If the switch is flipped, delete
the remap rather than keeping both.

---

## Finding 3 — the flywheel trigger tops out at 3000 RPM

**Verified how:** driver requirement, not a hardware measurement. The motors
are rated to `FLYWHEEL_MOTOR_MAX_RPM` (6000), but teleop shooting wants a
lower ceiling, so full trigger must mean 3000 RPM, not free speed.

The backup carries a `FLYWHEEL_TELEOP_MAX_RPM = 3000.0` constant for this and
keeps `FLYWHEEL_MOTOR_MAX_RPM` for the motor's own limit. Any other branch
that maps trigger depth to RPM needs the same split — do not clamp or scale
the motor rating down in place, or the 6000 figure is lost for everything
that legitimately needs it.

---

## Ruled out — do not "fix" these

Checked while chasing the drive complaint, and found correct:

* **`DriveConfig.mix` and the four `*_REVERSED` polarity flags.** The mixing
  matrix and the mirrored-mecanum polarities are right. The drive was wonky
  because of the stick mapping above, not the mixer. Both the NextFTC path
  and the Road Runner path read this same table, which is why it must stay
  the single source of truth.
* **The `intake` device.** It is a real motor and
  `tryGet(DcMotor::class.java, "intake")` works. It is the only device on the
  robot that behaves the way its name suggests; the loader is the odd one.
* **The hub and port map.** Drive motors on the Control Hub, intake and both
  flywheels on the Expansion Hub, loader on Control Hub servo port 0. The
  flywheels on the same hub as the intake work, so a dead intake is not a
  hub problem.

---

## Per-branch checklist

For each branch, in rough order of how much it matters:

1. `loader` must be a `CRServo` everywhere it is looked up, probed, or
   written — `hardware.kt`, `PreFlightCheck.kt`, `motors.kt`'s `Loader`
   class, and the Rust `hardware.rs` / `motors.rs` / `diagnostic_runtime.rs`
   equivalents. A branch that still probes it as a `Servo` will report the
   loader as missing and cannot feed a ball.
2. Re-express or delete the positional `LOADER_*` constants in `globals.kt`
   (and their Rust mirror).
3. Fix the stick reads in every drive input, ideally behind one shared
   helper, and re-measure the two uncertain signs on the robot.
4. Split `FLYWHEEL_TELEOP_MAX_RPM` (3000) from `FLYWHEEL_MOTOR_MAX_RPM`
   (6000).
5. Leave `DriveConfig`, the polarity flags, and the intake alone.

## How to re-verify any of this

* `Servo Test` on the Driver Station proves the loader is a CRServo — if
  X and Y move it, the finding stands.
* The `sticks LX LY RX RY` telemetry line in `BioBuzzDriveBackup` proves the
  axis order, one stick at a time.
* `PRE-FLIGHT CHECK` should report the loader as configured once Finding 1 is
  fixed on that branch. Today it reports FAIL, which is a useful signal that
  the branch has not been ported yet.
