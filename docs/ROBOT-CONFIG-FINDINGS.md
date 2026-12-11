# Robot configuration findings — port these into every branch

Measured on the real robot, 2026-12-10. Nothing in this file is an OpMode
preference or a style choice. Each item is a fact about **the physical robot
and the controller on the Driver Station**, so every branch that touches this
hardware is wrong in the same way until it is fixed.

**Read the "Verified how" line before you argue with an item.** The loader
finding is proven. The stick finding's *axis assignment* is proven and its
*signs* are partly inferred — that distinction is called out where it
matters, because getting a sign wrong on a drive train sends the robot the
wrong way at speed.

---

## PS5 Controller Button Map (Primary TeleOp)

The robot uses a DualSense (PS5) controller. Button assignments below refer to the
standard layout:

| PS5 Button | Position | SDK Name | Function |
|---|---|---|---|
| R2 | Right trigger (above R1) | `right_trigger` | Flywheel shoot trigger |
| R1 | Right bumper | `right_bumper` | Intake toggle ON/OFF |
| L2 | Left trigger | `left_trigger` | Not used (reserved) |
| L1 | Left bumper | `left_bumper` | Ball capture assist |

### PS5 Face Button Functions

| Button | SDK Name | Function |
|---|---|---|
| X (□) | `cross` or `a` | Loader fire (indexer) |
| Circle (○) | `circle` or `b` | Loader reverse / jam clear |
| Triangle (△) | `triangle` or `y` | Drive scheme toggle (JJ raw stick) |
| Square (□) | `square` or `x` | Preview toggle (camera) |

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

### Drive stick mapping (PS5 controller verified)

The corrected mapping for the physical robot:

```kotlin
// signs follow DriveConfig.mix: +forward, +strafe = right, +turn = right
val forward = -gamepad1.left_stick_x   // left stick left/right = forward/back
val strafe = -gamepad1.right_stick_x   // right stick left/right = strafe
val turn = -gamepad1.left_stick_y      // left stick up/down = turn
```

---

## Finding 3 — the flywheel trigger should use full range to 3000 RPM max

**Verified how:** driver requirement. The motors are rated to 6000 RPM, but
teleop shooting wants a lower ceiling, so full trigger must mean 3000 RPM,
not free speed.

### Required changes

1. **Remove the 0.3 threshold** — currently requires > 30% trigger pull
2. **Map full trigger range (0.0–1.0) to flywheel speed (0–3000 RPM)**
3. **Add constant** `FLYWHEEL_TELEOP_MAX_RPM = 3000.0` in `globals.kt`

Example implementation:
```kotlin
val triggerValue = gamepad1.right_trigger  // 0.0 to 1.0
val targetRpm = triggerValue * FLYWHEEL_TELEOP_MAX_RPM  // 0 to 3000
if (triggerValue > 0.0) flywheel.spinToRpm(targetRpm)
```

### Spin-up current

The 6000 RPM Yellow Jacket motors can pull higher current during spin-up from
stop. This is normal and expected — the stall current is higher than running
current. The flywheel stall guard (`FlywheelStallGuard`) handles cases where
the wheels cannot reach speed.

---

## Finding 4 — intake should be a toggle on R1 (right bumper)

**Verified how:** driver preference for PS5 controller ergonomics. Using a toggle
reduces finger fatigue compared to holding a button during collection.

### Current broken implementation

Intake is currently held buttons:
- `gamepad1.a` → intake.spinUp(1.0) (forward)
- `gamepad1.b` → intake.spinUp(-1.0) (reverse)

Both do nothing when released.

### Required changes

1. Replace hold-based intake with a **toggle state machine**
2. R1 (right bumper) toggles intake ON/OFF
3. When ON, intake runs forward at full power

Example implementation:
```kotlin
var intakeToggled = false
val intake = Intake(hw.intakeMotor)

// On each cycle, detect R1 press (not hold)
if (gamepad1.right_bumper && !lastR1Pressed) {
    intakeToggled = !intakeToggled
}
lastR1Pressed = gamepad1.right_bumper

// Drive intake based on toggle state
if (intakeToggled) {
    intake.spinUp(1.0)
} else {
    intake.stop()
}
```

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

1. **Loader** must be a `CRServo` everywhere it is looked up, probed, or
   written — `hardware.kt`, `PreFlightCheck.kt`, `motors.kt`'s `Loader`
   class, and the Rust `hardware.rs` / `motors.rs` / `diagnostic_runtime.rs`
   equivalents. A branch that still probes it as a `Servo` will report the
   loader as missing and cannot feed a ball.

2. **Re-express or delete the positional `LOADER_*` constants** in `globals.kt`
   (and their Rust mirror).

3. **Fix the stick reads** in every drive input using the corrected mapping above:
   ```kotlin
   val forward = -gamepad1.left_stick_x
   val strafe = -gamepad1.right_stick_x
   val turn = -gamepad1.left_stick_y
   ```

4. **Fix the flywheel trigger** to use full range (0.0–1.0) mapped to 0–3000 RPM.

5. **Convert intake to R1 toggle** instead of hold-based A/B buttons.

6. **Leave `DriveConfig`, the polarity flags, and the intake motor alone.**

## How to re-verify any of this

* `Servo Test` on the Driver Station proves the loader is a CRServo — if
  X and Y move it, the finding stands.
* The `sticks LX LY RX RY` telemetry line in `BioBuzzDriveBackup` proves the
  axis order, one stick at a time.
* `PRE-FLIGHT CHECK` should report the loader as configured once Finding 1 is
  fixed on that branch. Today it reports FAIL, which is a useful signal that
  the branch has not been ported yet.