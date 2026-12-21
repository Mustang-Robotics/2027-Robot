# MaxSwerve 2027 Template (SystemCore, Commands v3)

REV MAXSwerve drivetrain template for the 2027 control system:

- **WPILib 2027.0.0-alpha-8** (Java 25, SystemCore, `org.wpilib.*` packages)
- **Commands v3** + **OpModes** (`OpModeRobot`, `@Teleop` / `@Autonomous` / `@Utility`)
- **NEO Vortex + SPARK Flex** driving, **NEO 550 + SPARK MAX** turning, through-bore absolute encoder
- **BLine** autonomous
- **PhotonVision** + **QuestNav** localization fused into one `SwerveDrivePoseEstimator`
- **SystemCore onboard IMU**, behind a `Gyro` interface so you can swap it
- Pit op modes: **Rezero (REV jig)**, **Rezero (wheels forward)** and **Tune Swerve**. None of them
  needs REV Hardware Client.

Everything here builds, and a simulation test boots the whole robot and runs every op mode. It
has **not been run on a real SystemCore or real modules yet.** See [What's verified](#whats-verified).

---

## 2027 library status (as of Dec 16, 2026)

| Library | Version used | Commands v3? | Notes |
|---|---|---|---|
| WPILib | `2027.0.0-alpha-8` | ✅ native | Commands v3 is still alpha and its API is still changing. Beta 1 is expected to break vendordeps again. |
| REVLib | `2027.0.0-alpha-9` | n/a | Official alpha. **Conversion factors were removed**, so the code converts units itself (see below). |
| BLine-Lib | `v2027.0.0-beta.3` | ✅ native `FollowPath` | Built for WPILib alpha-7. Verified working on alpha-8 in sim. |
| PhotonLib | `dev-v2027.0.0-alpha-2-106-gaa1e0778` (snapshot) | n/a | No official 2027 release yet. The dev build targets alpha-8. Run PhotonVision on a coprocessor, not on SystemCore. |
| QuestNavLib | `39ef029-dev` (snapshot) | n/a | No 2027 release yet. QuestNav says SystemCore support is **not yet tested on hardware**. |

### Commands v3 support

**BLine supports v3 natively.** It ships `bline.commands.FollowPath` for v3 and `FollowPathV2` for
v2, and event triggers work.

**PathPlanner was removed.** Its newest official 2027 build (alpha-4.1) only makes Commands **v2**
commands, and WPILib won't let a project install the v2 and v3 vendordeps together. There is an
unofficial community fork with v3 support (`JosephTLockwood/pathplanner`). If PathPlanner ships
official v3 support, it can be added back.

PhotonLib, QuestNavLib and REVLib don't use commands at all, so v3 doesn't affect them.

---

## Project layout

```
src/main/java/frc/robot/
  Main.java, Robot.java          Robot = OpModeRobot; holds drive, vision, followers, controller
  Constants.java                 CAN IDs, geometry, gear ratio, gains, cameras, Quest mount
  gyro/                          Gyro interface, SystemCoreGyro (OnboardIMU), SimGyro
  mechanisms/
    Drive.java                   Commands v3 Mechanism: kinematics, pose estimator, drive commands
    MAXSwerveModule.java         SPARK Flex + SPARK MAX config/control, zero-offset helpers
    ElevatorArm.java             Elevator + arm placed by (x, y) with inverse kinematics
    ElevatorArmGains.java        Elevator/arm gains in human units (live-tunable)
    SwerveGains.java             Gains in human units, plus conversion to SPARK native units
  vision/
    PhotonVisionLocalizer.java   Multi-tag / lowest-ambiguity estimates, distance-scaled std devs
    QuestNavLocalizer.java       Quest frames -> robot pose; re-seeded on every Drive.resetPose()
  auto/
    BLineFollower.java           BLine FollowPath.Builder wiring
  opmodes/
    teleop/DriveTeleop.java      "Drive"
    auto/                        "Do Nothing", "BLine Example"
    utility/                     "Pit: Rezero (REV jig)", "Pit: Rezero (wheels forward)",
                                 "Pit: Tune Swerve", "Pit: Coast Drive", "Carpet: Wheel Diameter",
                                 "Pit: Rezero Arm", "Pit: Tune Elevator + Arm"
src/main/deploy/
  autos/config.json, paths/*.json  BLine editor project
src/test/java/frc/robot/RobotSimTest.java, mechanisms/DriveLimiterTest.java,
  mechanisms/ElevatorArmKinematicsTest.java
```

### How Commands v3 + OpModes are wired

- `Robot` builds the hardware once. Its `robotPeriodic()` updates odometry and vision, then calls
  `Scheduler.getDefault().run()`.
- OpModes are found **automatically** from their annotations; you don't register them anywhere.
  Each one gets the `Robot` in its constructor.
- Anything set up in an op mode's constructor (default commands, trigger bindings) **only applies
  while that op mode is selected.** Anything set up in `Robot()` applies in every op mode. The
  global drive default is `idle()` (stop), and `DriveTeleop` replaces it with joystick drive.
- Autos start with `new Trigger(RobotState::isEnabled).onTrue(auto)`, the same pattern as WPILib's
  examples.
- **The op mode object is rebuilt after every enable/disable**, so don't keep state in op mode
  fields that has to survive a disable.

---

## First-time setup

1. Install the **WPILib 2027 alpha-8** release, which includes JDK 25.
2. The team number (4174) is already set in `.wpilib/wpilib_preferences.json`.
3. `Constants.java` starts with the 2026 robot's values: 12T pinion, 23.5 in × 23.5 in, its CAN
   IDs, cameras, Quest mount and vision std devs. Check them for the 2027 robot:
   - `DRIVING_CAN_IDS` / `TURNING_CAN_IDS`, and `MODULE_CAN_BUSES` (diagonal split: FL+BR on S0,
     FR+BL on S1; see "CAN buses" below)
   - `TRACK_WIDTH_M`, `WHEEL_BASE_M`, `DRIVING_PINION_TEETH`
   - `IMU_MOUNT` (how the SystemCore is mounted)
   - `THROUGH_BORE_ENCODER_V2` (`false` = original Through Bore encoders, which is what we have)
   - `CAMERAS` (names must match the PhotonVision UI; robot-to-camera transforms)
   - `ROBOT_TO_QUEST` (headset mount)
4. Update SPARK firmware. `positionWrappingInputRange` needs firmware with configurable wrap
   bounds (REVLib alpha-9 changelog). RHC2 can run **on SystemCore** as a package, so you don't
   need a laptop on CAN.
5. Deploy, then run **Pit: Rezero (REV jig)** (below).
6. Run **Pit: Tune Swerve** to check and tune gains.

### Changing the IMU

Implement `gyro/Gyro.java` for the new device (e.g. a Pigeon 2 or navX 2027 class), then change
the one line in `Drive`'s constructor marked `// ---- Swap IMUs here. ----`.

---

## Pit: Rezero (Utility op modes)

These replace REV Hardware Client's "zero offset" step. There are two, and both give the same
result: the drive code doesn't care which one you used.

`CHASSIS_ANGULAR_OFFSETS_RAD` holds REV's per-corner values `{-π/2, 0, π, π/2}` (the same values
the 2026 robot used). In REV's convention, each encoder reads **0 while its module is in the
jig**, and the wheels end up pointing different ways at each corner. The code subtracts each
corner's offset to get "wheel forward = 0".

### Pit: Rezero (REV jig): the normal way

1. Put the robot on a cart. In the DS, pick **Utility → Pit: Rezero (REV jig)**.
2. Optional: set `/Pit/Rezero/Modules` to the modules that have a jig on, e.g. `FL` or `FL,BR`.
   The default is `ALL`. The value you type is kept between runs.
3. Install the jig. You don't need to point anything robot-forward; only the jig position matters.
4. **Enable.** Each selected encoder is set to read **0**, exactly as RHC does.
5. Check `/Pit/Rezero/Status`, then **disable** and remove the jig. If you have one jig, move it
   to the next module and repeat.

### Pit: Rezero (wheels forward): no jig

Point the selected wheels straight forward, with every bevel gear on the same side as the
front-right module's bevel gear when it sits in the jig. (FR's offset is 0, so in the jig it
already points forward; use it as the reference.) Then enable. Each encoder is set to read its
`CHASSIS_ANGULAR_OFFSETS_RAD` value.

### What both do

For each module, the op mode:
- clears the offset and reads the raw angle
- tries the possible offsets and **reads each one back to verify it**. (This avoids relying on how
  REV applies inversion to the offset.)
- **burns the verified offset to the SPARK MAX's flash**, so it survives power cycles exactly like
  an RHC zero
- puts back the old offset if it can't verify a new one

Nothing moves during these op modes. At boot the robot code never writes the zero offset. Only
these op modes do.

### SPARK configuration at boot

Every boot, each SPARK is configured the way REV's MAXSwerve template does it:
- **Reset safe parameters** first, so nothing left over from the 2026 code or REV Hardware Client
  can leak in. Per REVLib, this does *not* reset the CAN ID, motor type, idle mode, or the absolute
  encoder zero offset, so jig zeros survive.
- **Persist** the result, so a SPARK that reboots mid-match comes back configured.

Changes made while running are never persisted: tuned gains, Coast Drive, and the motor-encoder
fallback. A power cycle always returns to the code's defaults. Copy tuned gains into
`Constants.DefaultGains` to keep them. All of this is in `MAXSwerveModule.java` (`drivingConfig()`,
`turningConfig()`, and the constructor).

## Pit: Tune Swerve (Utility op mode)

Replaces REV Hardware Client PID tuning. **Robot on blocks.** Open `/Tuning/Swerve` in Elastic,
AdvantageScope or Glass.

- **`Gains/Drive/kP kI kD kS_volts kV_voltsPerMps kA_voltsPerMpsSq`** and **`Gains/Turn/kP kI kD`**
  - Units are human units (per m/s, per radian). Edits are applied to all 4 modules within a loop,
    whether enabled or disabled.
  - They stay in RAM until code restarts, so you can switch to the **Drive** teleop and try them.
  - `PrintGains = true` prints a block to paste into `Constants.ModuleConstants.DefaultGains`.
  - `ResetToCodeDefaults = true` puts the code defaults back.
- **`Test/Mode = closedloop`**: enable to run `VelocityMps` at `AngleDeg`. Set `SquareWave = true`
  to step between setpoint and zero every `SquareWavePeriodSec`, so you can see the step response.
- **`Test/Mode = voltage`**: drives the motors open-loop at `Volts`.
  - kS is the voltage where the wheels just start to turn.
  - kV ≈ (V − kS) / `Measured/VelocityMps`.
- Graph `Modules/<name>/Measured/*` against `Desired/*`. For a swerve visual, use
  `/Drive/MeasuredStates` and `/Drive/DesiredStates` in AdvantageScope.

### Why gains are in "human units"

REVLib 2027 **removed position/velocity conversion factors**. The SPARKs now always work in motor
RPM (driving) and absolute-encoder rotations (turning). `SwerveGains` converts for you:

- driving P/I/D/kV/kA ÷ (motor RPM per m/s)
- turning P/I/D × 2π

So gains in 2026 units, like REV's MAXSwerve template, still carry over.

---

## Pit: Coast Drive (Utility op mode)

All drive and turning motors coast **only while this op mode is selected**, so you can push the
robot and turn modules by hand (handy for the jig). Selecting any other op mode puts them back in
brake, and the field does that for every match. Every boot also starts in brake. After a match the
robot stays in brake until you pick this.

## Carpet: Wheel Diameter (Utility op mode)

A **one-time calibration** of the wheels' effective diameter: the size they actually roll at on
carpet, which differs from the nominal 3 in because they sink in.

- **Run it only on carpet like the field's**: your practice-field carpet, or an event's practice
  field.
- **Never run it on a hard floor.** Spiked wheels ride on their spike tips there instead of sinking
  in, so the result comes out too large and makes odometry worse on the field.
- **Spike wear doesn't change the result much**, because the wheel rolls at the depth it sinks to.
  Re-run it only if you change carpet type, wheel type, or the robot's weight changes a lot (a
  heavier robot sinks deeper).
- **It matters less than it used to.** QuestNav and vision correct wheel odometry constantly, so
  this mainly helps when QuestNav isn't tracking.

Steps:
1. Put the robot on field-like carpet with room to spin. Select **Utility → Carpet: Wheel
   Diameter**. Optional: `/Pit/WheelDiameter/SpinRadPerSec` (default 1.5) and `Turns` (default
   3).
2. Enable. It ramps up, spins in place for the set number of turns at a steady speed, then stops.
3. Read `/Pit/WheelDiameter/MeasuredInches` (from the gyro) and `QuestMeasuredInches` (from
   QuestNav, if it's tracking). They should agree within about 1%. If they don't, trust QuestNav
   and suspect the IMU.
4. Copy the value into `ModuleConstants.WHEEL_DIAMETER_M`.

How it works: when spinning in place, each wheel rolls around a circle whose radius is the
center-to-module distance. So heading change × radius is how far each wheel really rolled.
Comparing that with what the drive encoders report gives the effective diameter.

## Turning encoder failure handling

Each module checks its steering sensors every loop and degrades in steps. It never steps back up
until code restarts, so a flaky connector can't make a module switch back and forth mid-match.

| State | When | What the module does |
|---|---|---|
| **OK** | normal | steers from the absolute (Through Bore) encoder |
| **MOTOR_ENCODER_FALLBACK** | absolute encoder lost (no data for 0.1 s, or the NEO 550 turned the module but the absolute encoder saw under a quarter of it, twice in 0.25 s windows) | keeps steering, from the NEO 550's built-in encoder |
| **COASTING** | SPARK MAX not responding, SPARK sensor fault, SPARK reboot during fallback, or a failure before any line-up was captured | both motors coast so the wheel casters; odometry uses an estimated angle and the distance it rolled |

**How fallback stays accurate.** The two encoders are geared together (9424:203), so the difference
between them is constant while both work. The code captures that difference whenever a 0.25 s window
shows them clearly agreeing. On a failure it uses the last such capture, which is always from before
the failure started. It then runs the SPARK MAX's position loop on the motor encoder with the same
gains, rescaled. Accuracy is about the same, apart from a degree or two of gear slop.

Each state change raises a HIGH alert (for example, "Swerve FL absolute encoder failed: … Steering
from the NEO 550 encoder; fix the cable after the match.") and prints to the DS console.

**Driving SPARK offline.** If a module's SPARK Flex stops reporting for 0.1 s (CAN or power), its
encoder is no longer trusted. The wheel's distance is then estimated from the commanded speed, and
vision and QuestNav correct the rest. A HIGH alert names the module. The code can't make an offline
SPARK coast, so it keeps sending commands in case the SPARK comes back.

**SPARK reboots.** A SPARK that reboots mid-match (brownout, loose power wire) comes back with
the boot config saved in its flash but loses runtime changes (tuned gains, coast), and its motor
count resets. The code watches each SPARK's "has
reset" flag:
- a reboot while healthy re-applies the current gains and brake/coast setting
- a reboot during fallback means the line-up is gone, so the module coasts

**Pit check.** Put the robot on the cart, run **Pit: Tune Swerve** with the square-wave test, and
unplug one encoder cable. That module should keep snapping between angles, and the alert should
appear.

## CAN buses

The drivetrain is split diagonally across two SystemCore buses (`MODULE_CAN_BUSES` in
`Constants`):
- **S0:** front-left and back-right, both the SPARK Flex and the SPARK MAX
- **S1:** front-right and back-left

If one bus fails, you lose two opposite corners. Those modules coast, and the other diagonal pair
can still translate and rotate. Put mechanisms on S2–S4, giving anything with wires through a
moving joint its own bus.

Each bus needs termination at its far end. Check SystemCore's docs for its built-in termination,
and for which bus the power distribution hub belongs on.

`CanBusMonitor` publishes each bus's health five times a second under `/CAN/<S0..S4>/`:
- `Utilization`: as reported by WPILib. On the roboRIO this was 0–1; check the scale on SystemCore.
  Aim for under about half.
- `BusOffCount`, `TxFullCount`, `ReceiveErrorCount`, `TransmitErrorCount`: error counters that
  climb when a bus has a bad connector or a missing terminator, even if everything still works.
- A "bus-off" event (the bus shut down from too many errors) raises a HIGH alert.

Check these with the robot driving hard in the pits.

## Match logging

`Robot` starts WPILib's `DataLogManager` before anything else. It records every NetworkTables
value (all the `/Drive`, `/Vision`, `/Pit` telemetry), console output, and joystick and DS data to
a `.wpilog` file. Logs go to a USB stick if one is plugged into the SystemCore (in a `logs`
folder), otherwise to `/home/systemcore/logs`. At events, files are named by match. When space runs
low, old practice logs are deleted automatically; match logs are kept. REVLib also records all
SPARK CAN traffic to `.revlog` files in the same place.

Open both in **AdvantageScope** (File → Open Logs; you can open a `.wpilog` and `.revlog` together).
**Use a USB stick**: it's the easiest way to get logs off the robot.

## Elevator + arm

`ElevatorArm` places the end effector at a point (x forward from robot center, y up from the
floor, in meters) using inverse kinematics. Each joint follows its own motion profile, and the
faster joint is slowed so both finish together. Settings are in `Constants.ElevatorArmConstants`.

**Commands** (none are bound to buttons yet; bind them in an op mode for the season's game):
- `moveTo(x, y)`: moves there and finishes on arrival. If the point can't be reached it ends right
  away and sets `/ElevatorArm/LastTargetReachable` to false.
- `moveToJoints(elevatorM, armRad)`: for poses like stow, where IK isn't needed.
- `nudgeCommand(dx, dy)`: moves the target by a small amount, e.g. on a D-pad press.

Between commands it holds the last goal. While disabled it follows where the mechanism actually is,
so it never jumps on enable.

**Safety:**
- Targets outside the joint limits, or whose final pose would break the collision rule (arm below
  `ARM_SAFE_MIN_RAD` with the elevator below `ELEVATOR_SAFE_HEIGHT_M`), are rejected.
- While moving, the arm is held at or above the safe angle until the elevator clears the safe
  height.
- Elevator soft limits are also set on the SPARK as a backup.
- If the arm encoder stops responding, the arm motor stops and a HIGH alert goes up.
- Both motors are in brake mode, including while disabled, so the elevator doesn't drop fast when
  the robot disables. Only the Tune op mode can switch them to coast. Brake slows a fall but can't hold a heavy elevator up
  indefinitely.

**Homing the elevator.** The elevator only has the NEO's built-in encoder, which counts from wherever
it was at boot. `homeElevatorCommand()` fixes a wrong zero the way the 2026 robot did: it raises the
arm clear, drives down gently (−1.8 V, 10 A current limit, bottom soft limit off) until the elevator
stops on the bottom, and zeros there. It gives up after 5 s and keeps the old zero. Run it after a
code restart with the elevator up, or from the Tune op mode (`Test/Mode = home`). Bind it to a
driver or operator button for matches.

If the elevator's SPARK reboots mid-match, its count restarts at 0, so the position is lost. The
code detects this: the elevator holds where it is, `/ElevatorArm/ElevatorHomed` goes false, a HIGH
alert goes up, and new goals are refused until it's homed. Either SPARK also gets its live
(tuned) settings re-sent after a reboot.

**Before the first run:**
- **The elevator should be fully down when the robot code starts.** Its encoder is zeroed at
  boot. If it wasn't, home it.
- Set `ARM_THROUGH_BORE_ENCODER_V2` to match the arm's encoder (`false` = original Through Bore).
- Zero the arm's absolute encoder with **Pit: Rezero Arm**. Like the swerve zeros, it survives the
  boot reset.
- Measure the gearing and geometry in `Constants`, and check that positive motor output and the
  arm encoder both go up.
- Tune the feedforward and P gains with **Pit: Tune Elevator + Arm**; all values are
  placeholders.

Telemetry is under `/ElevatorArm/`: target, goals, profile setpoints, measured height, angle and
velocity, applied volts, current, and `AtGoal`.

### Pit: Rezero Arm (Utility op mode)

1. While disabled, set the arm exactly horizontal (check with a level) and keep it there: rest it on
   a block or have someone hold it.
2. Enable. The arm motor switches off (brake mode) while the elevator holds. The new offset is
   measured, checked, and saved to the SPARK MAX like REV Hardware Client would.
3. When `/Pit/RezeroArm/Status` says Done, disable. `/Pit/RezeroArm/ArmReadingDeg` should read 0.

### Pit: Tune Elevator + Arm (Utility op mode)

**Clear the area: the mechanism moves.** Open `/Tuning/ElevatorArm` in a dashboard and graph the
measured vs setpoint values under `/ElevatorArm`.

- **Gains** (`Gains/Elevator/*`, `Gains/Arm/*`): PID, feedforward and motion limits, in the same
  units as `Constants`. Edits apply within one loop and last until the robot code restarts. Set
  `PrintGains` to print lines to paste into `Constants`; `ResetToCodeDefaults` restores them.
- **Tests** (`Test/Mode`):
  - `setpoint`: moves to `ElevatorA_m` / `ArmA_deg`. With `SquareWave` on, alternates with
    `ElevatorB_m` / `ArmB_deg` every `SquareWavePeriodSec` so you can see the step response.
  - `elevator_voltage`: applies `ElevatorVolts` to the elevator while the arm holds.
  - `arm_voltage`: applies `ArmVolts` to the arm while the elevator holds.
  - `home`: homes the elevator once, then switches `Mode` to `hold`.
  - `hold`: holds position.

  Voltage tests are capped at ±6 V and stop at the joint limits and the collision zone.
- **Brake/coast** (`ElevatorBrake`, `ArmBrake`): switch either motor to coast to move it by hand
  while disabled, or to compare profile tracking in brake vs coast. **In coast, a raised elevator
  or arm can drop when disabled**, so support it first. The choice lasts through enable/disable
  while this op mode stays selected. Selecting any other op mode puts both back in brake, and
  selecting this one again starts in brake.

**Suggested order:**
1. **kG and kS** with the voltage tests. Raise the voltage until the joint just starts to creep up
   (Vup), then lower it until it just creeps down (Vdown). kG = (Vup + Vdown) / 2 and
   kS = (Vup − Vdown) / 2. Do the arm starting from horizontal.
2. **kV:** with kS and kG set, apply a steady voltage and read the velocity once it's steady.
   kV = (V − kS − kG) / velocity, going up. The elevator velocity is in m/s; for the arm, convert
   `/ElevatorArm/ArmVelocity_degps` to rad/s and do this near horizontal.
3. **P (then D):** `setpoint` mode with `SquareWave` on. Raise P until each joint tracks its profile
   setpoint closely without oscillating; add a little D if it rings.
4. **Motion limits:** raise the max velocity and acceleration until moves are as fast as the
   mechanism handles cleanly.

## Autonomous

- Draw paths in the BLine **2027 beta** web editor (`web-beta.bline-web.pages.dev`). Paths save to
  `deploy/autos/paths/*.json`.
- Use `robot.bline.followPath("name")` or `followPathWithPoseReset("name")`.
- For event triggers, call `BLineFollower.registerEvent(key, command)`.
- Paths flip automatically for the red alliance.
- Every pose reset, including BLine's `withPoseReset()`, also re-seeds QuestNav.
- Localization works the way the 2026 robot's did:
  - QuestNav poses are ignored until the Quest has been seeded.
  - The first good multi-tag PhotonVision pose seeds the robot (unless an auto already set it).
  - Later multi-tag poses that disagree with QuestNav by more than their own std dev re-seed the
    Quest (with a 0.5 s cooldown).
  - Single-tag poses more than 4 m from the tag, or more than 1 m from the current pose, are
    ignored.
  - Turn this off with `AUTO_SEED_QUEST_FROM_VISION`.
- **Example auto paths are placeholders on the 2026 field.** WPILib alpha-8 has no 2027 field yet.
  `PhotonVisionLocalizer` loads `Fields.DEFAULT_FIELD` (2026 Rebuilt) and has a `TODO` to change it
  after kickoff.

## Teleop ("Drive")

- Left stick: translate, field-relative from your alliance wall
- Right stick X: rotate
- **Start**: reset heading
- **X / face-left (hold)**: lock wheels in an X
- **Back**: re-seed odometry + QuestNav from a recent multi-tag PhotonVision pose

Translation is limited to `TELEOP_MAX_ACCEL_MPS2` (8 m/s²; carpet traction is about 10 m/s², so
this mostly removes wheel spin). Braking is unlimited (`TELEOP_MAX_DECEL_MPS2`), so the robot
stops as soon as you let go. Rotation isn't limited. Set either limit to
`Double.POSITIVE_INFINITY` to turn it off.

The driver controller is on DS port 0.

---

## Building and testing

```bash
./gradlew build
```

```bash
./gradlew simulateJava
```

```bash
./gradlew deploy
```

`RobotSimTest` boots the full robot in simulation and drives it through the simulated Driver
Station:

- checks all 8 op modes are found
- runs the **BLine** auto (ends at x=4.97, y=4.99, 88°)
- runs teleop and Tune without crashing
- puts the simulated wheels at random angles, then checks that both Rezero op modes make every
  encoder read its target (the sim models the SPARK zero offset)
- checks that Coast Drive coasts while selected and brakes again after
- runs Carpet: Wheel Diameter (measures exactly 3.000 in on the ideal sim wheels)
- unplugs FL's simulated encoder in the middle of the BLine auto. FL must switch to the
  motor encoder with its angle within 1° of the truth, no other module may be flagged, and the
  auto must still finish on target.
- then makes FL's SPARK MAX report a reboot. FL must coast, and the BLine auto must still finish.
- then fails bus S1 mid-auto. FR and BL must be flagged (drive offline and coasting), BR must stay
  healthy, and the auto must still finish. The ideal sim doesn't model the extra drag, so this
  checks the logic, not real performance.
- checks the CAN monitor publishes
- `DriveLimiterTest` checks the teleop acceleration limiter's math

Simulation treats the modules as ideal.

## What's verified

- ✅ Compiles against the real alpha-8 / REVLib alpha-9 / BLine beta.3 /
  PhotonLib and QuestNav dev artifacts. All SystemCore (`linuxsystemcore`) native libraries resolve.
- ✅ Simulation: op mode discovery, Commands v3 coroutines, the BLine path follower, pit op modes.
- ⚠️ **Not tested on hardware.** Check these on the robot first:
  - motor and encoder directions (`TURNING_ENCODER_INVERTED`, and the drive motor direction)
  - the rezero op mode's offset verification on real SPARKs
  - the `positionWrappingInputRange` firmware requirement
  - the IMU axis for yaw rate
  - QuestNav on SystemCore, which QuestNav itself hasn't validated yet
  - the encoder-failure checks against a real unplugged cable (see the pit check above), including
    no false alarms during hard driving
- ⚠️ Every 2027 dependency here is alpha, beta or a dev snapshot. Expect to update vendordeps when
  WPILib Beta 1 ships (it is expected to break vendordeps).
