package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Arrays;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.MethodOrderer;
import org.junit.jupiter.api.Order;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.TestMethodOrder;
import org.junit.jupiter.api.parallel.ResourceLock;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.OpModeOption;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.util.MathUtil;
import org.wpilib.networktables.NetworkTableInstance;
import frc.robot.mechanisms.MAXSwerveModule;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

/**
 * Boots the whole robot in simulation, then selects and enables op modes through the simulated
 * Driver Station. This catches the things that only fail at runtime on 2027 alphas: op mode
 * discovery, vendordep binary compatibility (BLine, REVLib, PhotonLib, QuestNav)
 * and Commands v3 coroutines.
 */
@ResourceLock("timing")
@TestMethodOrder(MethodOrderer.OrderAnnotation.class)
class RobotSimTest {
  // Hardware objects (SPARKs, alerts, IMU) are per-process singletons, so one Robot is shared by
  // every test in this class.
  private static Robot m_robot;
  private static Thread m_robotThread;

  @BeforeAll
  static void startRobot() {
    assertTrue(HAL.initialize());
    SimHooks.pauseTiming();
    SimHooks.setProgramStarted(false);
    DriverStationSim.resetData();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(false);

    m_robot = new Robot();
    m_robotThread = new Thread(m_robot::startCompetition);
    m_robotThread.start();
    SimHooks.waitForProgramStart();
  }

  @AfterAll
  static void stopRobot() throws InterruptedException {
    m_robot.endCompetition();
    m_robotThread.join();
    m_robot.close();
    DriverStationBackend.clearOpModes();
    SimHooks.resumeTiming();
  }

  private static void select(RobotMode mode, String name) {
    DriverStationSim.setRobotMode(mode);
    DriverStationSim.setOpMode(OpModeOption.makeId(mode, name.hashCode()));
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    SimHooks.stepTiming(0.1);
  }

  private static void enableFor(double seconds) {
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    // Small steps so a crashed robot thread fails the test instead of hanging the whole run.
    for (double t = 0; t < seconds - 1e-9; t += 0.1) {
      assertTrue(m_robotThread.isAlive(), "robot thread died (see stderr)");
      SimHooks.stepTiming(Math.min(0.1, seconds - t));
    }
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    SimHooks.stepTiming(0.1);
  }

  @Test
  void allOpModesAreDiscovered() {
    var names =
        Arrays.stream(DriverStationSim.getOpModeOptions()).map(o -> o.name).toList();
    System.out.println("Discovered op modes: " + names);
    for (String expected :
        new String[] {
          "Drive",
          "Do Nothing",
          "BLine Example",
          "Pit: Rezero (REV jig)",
          "Pit: Rezero (wheels forward)",
          "Pit: Tune Swerve",
          "Pit: Coast Drive",
          "Carpet: Wheel Diameter",
          "Pit: Rezero Arm",
          "Pit: Tune Elevator + Arm"
        }) {
      assertTrue(names.contains(expected), "missing op mode " + expected + " in " + names);
    }
  }

  @Test
  void blineAutoDrivesThePath() {
    select(RobotMode.AUTONOMOUS, "BLine Example");
    enableFor(8.0);
    Pose2d pose = m_robot.drive.getPose();
    System.out.println("BLine end pose: " + pose);
    assertEquals(5.0, pose.getX(), 0.25);
    assertEquals(5.0, pose.getY(), 0.25);
    assertEquals(90.0, pose.getRotation().getDegrees(), 10.0);
  }

  @Test
  void teleopAndPitOpModesRunWithoutCrashing() {
    m_robot.drive.resetPose(new Pose2d(1, 1, Rotation2d.ZERO));
    select(RobotMode.TELEOPERATED, "Drive");
    enableFor(0.5);
    select(RobotMode.UTILITY, "Pit: Tune Swerve");
    enableFor(0.5);
    assertTrue(m_robotThread.isAlive(), "robot thread died");
  }

  @Test
  void elevatorArmReachesTargetWithoutBreakingCollisionRule() {
    var arm = m_robot.elevatorArm;
    select(RobotMode.TELEOPERATED, "Drive");
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    SimHooks.stepTiming(0.1);

    // Starts at elevator 0, arm horizontal. Target: arm down at -30 deg, elevator ~0.55 m. The arm
    // must wait above -10 deg until the elevator clears 0.25 m.
    double x = 0.10 + 0.60 * Math.cos(Math.toRadians(30));
    double y = 0.60;
    assertTrue(arm.setTarget(x, y), "target should be reachable");
    assertTrue(!arm.setTarget(5.0, 1.0), "far target should be rejected");

    double elevFinishedAt = -1;
    double armFinishedAt = -1;
    for (double t = 0; t < 3.0; t += 0.02) {
      assertTrue(m_robotThread.isAlive(), "robot thread died (see stderr)");
      SimHooks.stepTiming(0.02);
      double h = arm.getElevatorHeightM();
      double deg = Math.toDegrees(arm.getArmAngleRad());
      if (h < 0.25 - 0.01) {
        assertTrue(deg > -10.5, "arm at " + deg + " deg with elevator at " + h + " m");
      }
      if (elevFinishedAt < 0 && Math.abs(h - 0.55) < 0.005) {
        elevFinishedAt = t;
      }
      if (armFinishedAt < 0 && Math.abs(deg + 30) < 0.5) {
        armFinishedAt = t;
      }
    }
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    SimHooks.stepTiming(0.1);

    System.out.printf(
        "ElevatorArm: elevator done at %.2f s, arm done at %.2f s, end %.3f m / %.1f deg%n",
        elevFinishedAt, armFinishedAt, arm.getElevatorHeightM(),
        Math.toDegrees(arm.getArmAngleRad()));
    assertEquals(0.55, arm.getElevatorHeightM(), 0.005);
    assertEquals(-30, Math.toDegrees(arm.getArmAngleRad()), 0.5);
    assertTrue(elevFinishedAt > 0 && armFinishedAt > 0, "both joints should finish");
  }

  @Test
  void rezeroArmMakesTheLevelArmReadZero() {
    var arm = m_robot.elevatorArm;
    // The arm is physically level, but its stored zero is off by 0.07 rot (25 deg).
    arm.simSetRawArmRotations(arm.getArmZeroOffset() + 0.07);
    select(RobotMode.UTILITY, "Pit: Rezero Arm");
    SimHooks.stepTiming(0.1);
    assertEquals(25.2, Math.toDegrees(arm.getArmAngleRad()), 0.5, "precondition: wrong zero");
    enableFor(3.0);
    System.out.println("Rezero arm: offset now " + arm.getArmZeroOffset());
    assertEquals(0.0, Math.toDegrees(arm.getArmAngleRad()), 0.7);
  }

  @Test
  void tuneElevatorArmAppliesGainsAndRunsTests() {
    var arm = m_robot.elevatorArm;
    var nt = NetworkTableInstance.getDefault();
    select(RobotMode.UTILITY, "Pit: Tune Elevator + Arm");
    String root = "/Tuning/ElevatorArm/";
    nt.getEntry(root + "Test/Mode").setString("setpoint");
    nt.getEntry(root + "Test/ElevatorA_m").setDouble(0.5);
    nt.getEntry(root + "Test/ArmA_deg").setDouble(20.0);
    nt.getEntry(root + "Gains/Elevator/kG_volts").setDouble(0.5);
    enableFor(3.0);
    assertEquals(0.5, arm.getGains().elevatorKg(), 1e-9, "gain edit should apply");
    assertEquals(0.5, arm.getElevatorHeightM(), 0.005);
    assertEquals(20.0, Math.toDegrees(arm.getArmAngleRad()), 0.5);

    // Voltage test runs (the ideal sim doesn't move a voltage-driven joint).
    nt.getEntry(root + "Test/Mode").setString("elevator_voltage");
    nt.getEntry(root + "Test/ElevatorVolts").setDouble(2.0);
    enableFor(0.5);
    nt.getEntry(root + "Test/Mode").setString("arm_voltage");
    nt.getEntry(root + "Test/ArmVolts").setDouble(-2.0);
    enableFor(0.5);

    nt.getEntry(root + "Gains/ResetToCodeDefaults").setBoolean(true);
    SimHooks.stepTiming(0.1);
    assertEquals(
        frc.robot.mechanisms.ElevatorArmGains.defaults(), arm.getGains(), "reset to defaults");
    nt.getEntry(root + "Test/Mode").setString("setpoint");
  }

  @Test
  void elevatorRebootRequiresHomingAndHomingRecovers() {
    var arm = m_robot.elevatorArm;
    var nt = NetworkTableInstance.getDefault();
    String root = "/Tuning/ElevatorArm/";

    // Raise the elevator to 0.5 m, then its SPARK reboots: the count restarts at 0 up there.
    select(RobotMode.UTILITY, "Pit: Tune Elevator + Arm");
    nt.getEntry(root + "Test/Mode").setString("setpoint");
    nt.getEntry(root + "Test/SquareWave").setBoolean(false);
    nt.getEntry(root + "Test/ElevatorA_m").setDouble(0.5);
    nt.getEntry(root + "Test/ArmA_deg").setDouble(20.0);
    enableFor(2.0);
    assertEquals(0.5, arm.getElevatorHeightM(), 0.005);
    arm.simRebootElevatorSpark(0.5);
    SimHooks.stepTiming(0.1);
    assertTrue(!arm.isElevatorHomed(), "reboot should mark the elevator not homed");
    assertEquals(0.0, arm.getElevatorHeightM(), 0.005, "encoder restarted at 0");
    assertTrue(!arm.setJointGoals(0.3, 0.0), "goals must be refused until homed");

    // Home it from the tune op mode: drives down to the real bottom (0.5 m below), zeros there.
    nt.getEntry(root + "Test/Mode").setString("home");
    enableFor(4.0);
    assertTrue(arm.isElevatorHomed(), "homing should succeed");
    assertEquals("hold", nt.getEntry(root + "Test/Mode").getString(""));

    // Now a 0.3 m goal really is 0.3 m.
    nt.getEntry(root + "Test/Mode").setString("setpoint");
    nt.getEntry(root + "Test/ElevatorA_m").setDouble(0.3);
    enableFor(2.0);
    assertEquals(0.3, arm.getElevatorHeightM(), 0.005);
  }

  @Test
  void tuneElevatorArmCoastSwitchOnlyLastsWhileSelected() {
    var arm = m_robot.elevatorArm;
    var nt = NetworkTableInstance.getDefault();
    String root = "/Tuning/ElevatorArm/";
    select(RobotMode.UTILITY, "Pit: Tune Elevator + Arm");
    nt.getEntry(root + "Test/Mode").setString("hold");
    assertTrue(arm.isElevatorBrake() && arm.isArmBrake(), "starts in brake");

    nt.getEntry(root + "ArmBrake").setBoolean(false);
    SimHooks.stepTiming(0.1);
    assertTrue(!arm.isArmBrake() && arm.isElevatorBrake(), "arm coasts, elevator still brakes");

    // Enable/disable rebuilds the op mode; the choice must survive that.
    enableFor(0.5);
    assertTrue(!arm.isArmBrake(), "coast should survive an enable/disable cycle");

    // Another op mode puts it back in brake, and coming back starts in brake.
    select(RobotMode.UTILITY, "Pit: Rezero Arm");
    assertTrue(arm.isArmBrake(), "other op modes are brake");
    select(RobotMode.UTILITY, "Pit: Tune Elevator + Arm");
    SimHooks.stepTiming(0.1);
    assertTrue(arm.isArmBrake(), "reselecting starts in brake");
    assertTrue(nt.getEntry(root + "ArmBrake").getBoolean(false), "dashboard shows brake again");
    nt.getEntry(root + "Test/Mode").setString("setpoint");
  }

  @Test
  void rezeroOpModesMakeEncodersReadTheirTargets() {
    var modules = m_robot.drive.getModules();
    // Put the wheels at arbitrary physical angles, as if the old zero offsets were wrong.
    double[] raw = {0.13, 0.42, 0.77, 0.91};
    for (int i = 0; i < 4; i++) {
      modules[i].simSetRawTurnRotations(raw[i]);
    }
    select(RobotMode.UTILITY, "Pit: Rezero (wheels forward)");
    enableFor(8.0); // ~1-2 s per module (waits for encoder status frames)
    for (int i = 0; i < 4; i++) {
      double target =
          frc.robot.mechanisms.MAXSwerveModule.wrapRotations(
              frc.robot.Constants.DriveConstants.CHASSIS_ANGULAR_OFFSETS_RAD[i] / (2 * Math.PI));
      double err = org.wpilib.math.util.MathUtil.inputModulus(
          modules[i].getAbsoluteRotations() - target, -0.5, 0.5);
      assertEquals(0.0, err, 0.003, "wheels-forward rezero, module " + i);
      // Reads forward in robot terms.
      assertEquals(0.0, modules[i].getAngle().getDegrees(), 1.5, "module " + i + " angle");
    }
    for (int i = 0; i < 4; i++) {
      modules[i].simSetRawTurnRotations(raw[3 - i]); // "install the jig"
    }
    select(RobotMode.UTILITY, "Pit: Rezero (REV jig)");
    enableFor(8.0);
    for (int i = 0; i < 4; i++) {
      double err = org.wpilib.math.util.MathUtil.inputModulus(
          modules[i].getAbsoluteRotations(), -0.5, 0.5);
      assertEquals(0.0, err, 0.003, "jig rezero, module " + i);
    }
    assertTrue(m_robotThread.isAlive(), "robot thread died");
  }

  @Test
  void coastOpModeCoastsOnlyWhileSelected() {
    var modules = m_robot.drive.getModules();
    select(RobotMode.UTILITY, "Pit: Coast Drive");
    SimHooks.stepTiming(0.2);
    for (var module : modules) {
      assertTrue(!module.isBrakeMode(), module.getName() + " should coast");
    }
    select(RobotMode.TELEOPERATED, "Drive");
    SimHooks.stepTiming(0.2);
    for (var module : modules) {
      assertTrue(module.isBrakeMode(), module.getName() + " should brake again");
    }
  }

  @Test
  void wheelDiameterOpModeMeasuresTheSimulatedWheel() {
    m_robot.drive.resetPose(new Pose2d(8, 4, Rotation2d.ZERO));
    // Subscribe first: the op mode's publishers go away when it is closed after disabling.
    var result =
        org.wpilib.networktables.NetworkTableInstance.getDefault()
            .getDoubleTopic("/Pit/WheelDiameter/MeasuredInches")
            .subscribe(0.0, org.wpilib.networktables.PubSubOption.KEEP_DUPLICATES);
    select(RobotMode.UTILITY, "Carpet: Wheel Diameter");
    enableFor(20.0);
    double[] values = result.readQueueValues();
    double measured = values.length > 0 ? values[values.length - 1] : 0.0;
    result.close();
    System.out.println("Wheel diameter measured in sim: " + measured + " in");
    // Ideal sim wheels are exactly the nominal size.
    assertEquals(3.0, measured, 0.03);
  }

  /** Runs near the end: encoder faults are latched until code restarts. */
  @Test
  @Order(Integer.MAX_VALUE - 2)
  void unpluggedEncoderFallsBackToMotorEncoderAndKeepsSteering() {
    var modules = m_robot.drive.getModules();
    select(RobotMode.AUTONOMOUS, "BLine Example");
    enableFor(0.6); // get going (and let the encoders agree for a while) first
    modules[0].simBreakEncoder();
    enableFor(7.4);
    for (int i = 1; i < 4; i++) {
      assertEquals(
          MAXSwerveModule.TurningHealth.OK,
          modules[i].getTurningHealth(),
          modules[i].getName() + " falsely faulted");
    }
    assertEquals(
        MAXSwerveModule.TurningHealth.MOTOR_ENCODER_FALLBACK, modules[0].getTurningHealth());
    assertTrue(modules[0].isBrakeMode(), "fallback module should still be in brake");
    // The reconstructed angle matches where the wheel really points.
    double err =
        MathUtil.inputModulus(
            Rotation2d.fromRotations(modules[0].simTrueEncoderRotations())
                .minus(Rotation2d.fromRotations(modules[0].getAbsoluteRotationsOrEstimate()))
                .getDegrees(),
            -180,
            180);
    assertEquals(0.0, err, 1.0, "fallback angle error (deg)");
    Pose2d pose = m_robot.drive.getPose();
    System.out.println("End pose with FL encoder unplugged (fallback): " + pose);
    assertEquals(5.0, pose.getX(), 0.25);
    assertEquals(5.0, pose.getY(), 0.25);
  }

  @Test
  @Order(Integer.MAX_VALUE - 1)
  void sparkRebootDuringFallbackCoastsTheModuleAndRobotStillDrives() {
    var modules = m_robot.drive.getModules();
    assertEquals(
        MAXSwerveModule.TurningHealth.MOTOR_ENCODER_FALLBACK, modules[0].getTurningHealth());
    modules[0].simRebootTurningSpark();
    select(RobotMode.AUTONOMOUS, "BLine Example");
    enableFor(8.0);
    assertEquals(MAXSwerveModule.TurningHealth.COASTING, modules[0].getTurningHealth());
    assertTrue(!modules[0].isBrakeMode(), "coasting module should be in coast");
    Pose2d pose = m_robot.drive.getPose();
    System.out.println("End pose with FL coasting: " + pose);
    assertEquals(5.0, pose.getX(), 0.5);
    assertEquals(5.0, pose.getY(), 0.5);
    assertTrue(m_robotThread.isAlive(), "robot thread died");
  }

  /** Runs last: the FR/BL bus (S1 in the diagonal split) dies mid-auto. */
  @Test
  @Order(Integer.MAX_VALUE)
  void canBusFailureTakesOutOneDiagonalAndRobotStillDrives() {
    var modules = m_robot.drive.getModules();
    assertEquals(
        org.wpilib.hardware.bus.CANPort.CAN_S1,
        frc.robot.Constants.DriveConstants.MODULE_CAN_BUSES[1]);
    assertEquals(
        frc.robot.Constants.DriveConstants.MODULE_CAN_BUSES[1],
        frc.robot.Constants.DriveConstants.MODULE_CAN_BUSES[2]);
    select(RobotMode.AUTONOMOUS, "BLine Example");
    enableFor(0.6);
    modules[1].simCanBusDown(); // FR
    modules[2].simCanBusDown(); // BL
    enableFor(7.4);
    for (int i : new int[] {1, 2}) {
      assertTrue(modules[i].isDriveOffline(), modules[i].getName() + " drive offline not detected");
      assertEquals(MAXSwerveModule.TurningHealth.COASTING, modules[i].getTurningHealth());
    }
    assertTrue(!modules[3].isDriveOffline(), "BR falsely flagged");
    assertEquals(MAXSwerveModule.TurningHealth.OK, modules[3].getTurningHealth());
    Pose2d pose = m_robot.drive.getPose();
    System.out.println("End pose with bus S1 down: " + pose);
    assertEquals(5.0, pose.getX(), 0.5);
    assertEquals(5.0, pose.getY(), 0.5);
    assertTrue(m_robotThread.isAlive(), "robot thread died");
  }

  @Test
  void canBusMonitorPublishes() {
    SimHooks.stepTiming(0.3);
    var topics = org.wpilib.networktables.NetworkTableInstance.getDefault().getTable("CAN/S0");
    assertTrue(topics.getTopic("Utilization").exists(), "CAN monitor not publishing");
  }
}
