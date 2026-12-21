package frc.robot.opmodes.utility;

import frc.robot.Robot;
import frc.robot.mechanisms.ElevatorArm;
import frc.robot.mechanisms.ElevatorArmGains;
import java.util.ArrayList;
import java.util.List;
import org.wpilib.command3.Command;
import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.networktables.BooleanEntry;
import org.wpilib.networktables.DoubleEntry;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StringEntry;
import org.wpilib.networktables.StringPublisher;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Utility;
import org.wpilib.system.Timer;

/**
 * Pit utility: tune the elevator and arm live over NetworkTables, no REV Hardware Client.
 *
 * <p><b>Clear the area around the mechanism: it moves.</b> Open {@code /Tuning/ElevatorArm} in
 * Elastic, AdvantageScope or Glass, and graph the measured vs setpoint values under {@code
 * /ElevatorArm}.
 *
 * <p><b>Gains</b> ({@code /Tuning/ElevatorArm/Gains/...}) are in the same units as {@code
 * Constants.ElevatorArmConstants} and apply within one loop of being edited, enabled or disabled.
 * They stay applied (in every op mode) until the robot code restarts. When you like them, set
 * {@code PrintGains} true and paste the printed lines into Constants. {@code ResetToCodeDefaults}
 * puts the Constants values back.
 *
 * <p><b>Test</b> ({@code /Tuning/ElevatorArm/Test/...}) runs while enabled:
 *
 * <ul>
 *   <li>{@code Mode = "setpoint"}: move both joints to {@code ElevatorA_m} / {@code ArmA_deg}
 *       using the full profile + feedforward + PID. With {@code SquareWave} true, alternate between
 *       A and B every {@code SquareWavePeriodSec} to see the step response. The collision rule and
 *       joint limits still apply.
 *   <li>{@code Mode = "elevator_voltage"}: apply {@code ElevatorVolts} to the elevator while the
 *       arm holds. Find the voltage where it just starts to creep up (Vup) and down (Vdown): kG =
 *       (Vup + Vdown) / 2, kS = (Vup - Vdown) / 2.
 *   <li>{@code Mode = "arm_voltage"}: apply {@code ArmVolts} to the arm while the elevator holds.
 *       Start with the arm horizontal and use the same Vup/Vdown method for the arm's kG and kS.
 *   <li>{@code Mode = "home"}: home the elevator once (arm up clear, drive down gently until it
 *       stalls, zero), then switch Mode to {@code "hold"}. Use it after a code restart with the
 *       elevator up, or after its SPARK rebooted.
 *   <li>{@code Mode = "hold"}: hold position, do nothing.
 * </ul>
 *
 * <p><b>Brake/coast</b> ({@code /Tuning/ElevatorArm/ElevatorBrake} and {@code ArmBrake}): switch
 * either motor to coast to move it by hand while disabled, or to compare profile tracking in brake
 * vs coast. <b>In coast, a raised elevator or arm can drop when disabled.</b> Both go back to brake
 * when you select another op mode, and start in brake each time this op mode is selected.
 *
 * <p>Voltage tests are limited to ±{@value #MAX_TEST_VOLTS} V and stop at the joint limits and the
 * collision zone.
 */
@Utility(
    name = "Pit: Tune Elevator + Arm",
    group = "Pit",
    description = "CLEAR AREA. Edit /Tuning/ElevatorArm in a dashboard")
public class TuneElevatorArmOpMode implements OpMode {
  static final double MAX_TEST_VOLTS = 6.0;

  private final ElevatorArm m_arm;
  private final List<AutoCloseable> m_handles = new ArrayList<>();

  // Gains
  private final DoubleEntry m_elevP;
  private final DoubleEntry m_elevD;
  private final DoubleEntry m_elevKs;
  private final DoubleEntry m_elevKg;
  private final DoubleEntry m_elevKv;
  private final DoubleEntry m_elevKa;
  private final DoubleEntry m_elevMaxVel;
  private final DoubleEntry m_elevMaxAccel;
  private final DoubleEntry m_armP;
  private final DoubleEntry m_armD;
  private final DoubleEntry m_armKs;
  private final DoubleEntry m_armKg;
  private final DoubleEntry m_armKv;
  private final DoubleEntry m_armKa;
  private final DoubleEntry m_armMaxVel;
  private final DoubleEntry m_armMaxAccel;
  private final BooleanEntry m_printGains;
  private final BooleanEntry m_resetGains;

  // Test settings
  private final StringEntry m_mode;
  private final DoubleEntry m_elevA;
  private final DoubleEntry m_armADeg;
  private final DoubleEntry m_elevB;
  private final DoubleEntry m_armBDeg;
  private final BooleanEntry m_squareWave;
  private final DoubleEntry m_squareWavePeriod;
  private final DoubleEntry m_elevVolts;
  private final DoubleEntry m_armVolts;
  private final StringPublisher m_statusPub;
  private final BooleanEntry m_elevBrake;
  private final BooleanEntry m_armBrake;

  /**
   * The framework closes this op mode on every disable after it ran and builds a new one on the next
   * loop. That rebuild keeps the brake/coast choice; any other way of arriving here (selecting it
   * again later) starts in brake.
   */
  private static double s_closedAfterRunningAt = Double.NEGATIVE_INFINITY;

  private boolean m_ran = false;

  public TuneElevatorArmOpMode(Robot robot) {
    m_arm = robot.elevatorArm;
    NetworkTable root = NetworkTableInstance.getDefault().getTable("Tuning/ElevatorArm");
    NetworkTable gains = root.getSubTable("Gains");
    NetworkTable test = root.getSubTable("Test");

    ElevatorArmGains g = m_arm.getGains();
    m_elevP = entry(gains, "Elevator/kP", g.elevatorP());
    m_elevD = entry(gains, "Elevator/kD", g.elevatorD());
    m_elevKs = entry(gains, "Elevator/kS_volts", g.elevatorKs());
    m_elevKg = entry(gains, "Elevator/kG_volts", g.elevatorKg());
    m_elevKv = entry(gains, "Elevator/kV_voltsPerMps", g.elevatorKv());
    m_elevKa = entry(gains, "Elevator/kA_voltsPerMpsSq", g.elevatorKa());
    m_elevMaxVel = entry(gains, "Elevator/MaxVelocityMps", g.elevatorMaxVelocity());
    m_elevMaxAccel = entry(gains, "Elevator/MaxAccelMpsSq", g.elevatorMaxAccel());
    m_armP = entry(gains, "Arm/kP", g.armP());
    m_armD = entry(gains, "Arm/kD", g.armD());
    m_armKs = entry(gains, "Arm/kS_volts", g.armKs());
    m_armKg = entry(gains, "Arm/kG_volts", g.armKg());
    m_armKv = entry(gains, "Arm/kV_voltsPerRadPerSec", g.armKv());
    m_armKa = entry(gains, "Arm/kA_voltsPerRadPerSecSq", g.armKa());
    m_armMaxVel = entry(gains, "Arm/MaxVelocityRotPerSec", g.armMaxVelocity());
    m_armMaxAccel = entry(gains, "Arm/MaxAccelRotPerSecSq", g.armMaxAccel());
    m_printGains = boolEntry(gains, "PrintGains", false);
    m_resetGains = boolEntry(gains, "ResetToCodeDefaults", false);

    m_mode = test.getStringTopic("Mode").getEntry("setpoint");
    m_mode.set(m_mode.get());
    m_handles.add(m_mode);
    m_elevA = keepEntry(test, "ElevatorA_m", 0.3);
    m_armADeg = keepEntry(test, "ArmA_deg", 0.0);
    m_elevB = keepEntry(test, "ElevatorB_m", 0.8);
    m_armBDeg = keepEntry(test, "ArmB_deg", 45.0);
    m_squareWave = test.getBooleanTopic("SquareWave").getEntry(false);
    m_squareWave.set(m_squareWave.get());
    m_handles.add(m_squareWave);
    m_squareWavePeriod = keepEntry(test, "SquareWavePeriodSec", 2.0);
    m_elevVolts = keepEntry(test, "ElevatorVolts", 0.0);
    m_armVolts = keepEntry(test, "ArmVolts", 0.0);
    m_statusPub = root.getStringTopic("Status").publish();
    m_handles.add(m_statusPub);
    m_statusPub.set("CLEAR AREA. Set Test/* then Enable. Graph /ElevatorArm.");

    boolean rebuiltAfterDisable = Timer.getTimestamp() - s_closedAfterRunningAt < 0.5;
    s_closedAfterRunningAt = Double.NEGATIVE_INFINITY;
    m_elevBrake = root.getBooleanTopic("ElevatorBrake").getEntry(true);
    m_armBrake = root.getBooleanTopic("ArmBrake").getEntry(true);
    m_elevBrake.set(rebuiltAfterDisable ? m_elevBrake.get() : true);
    m_armBrake.set(rebuiltAfterDisable ? m_armBrake.get() : true);
    m_handles.add(m_elevBrake);
    m_handles.add(m_armBrake);
    m_arm.setIdleModes(m_elevBrake.get(), m_armBrake.get());

    new Trigger(RobotState::isEnabled).onTrue(testCommand());
  }

  /** Gains: always published from the mechanism's current gains (which survive op mode restarts). */
  private DoubleEntry entry(NetworkTable table, String name, double initial) {
    DoubleEntry e = table.getDoubleTopic(name).getEntry(initial);
    e.set(initial);
    m_handles.add(e);
    return e;
  }

  /** Test settings: keep whatever is already on the dashboard, else use the default. */
  private DoubleEntry keepEntry(NetworkTable table, String name, double initial) {
    DoubleEntry e = table.getDoubleTopic(name).getEntry(initial);
    e.set(e.get());
    m_handles.add(e);
    return e;
  }

  private BooleanEntry boolEntry(NetworkTable table, String name, boolean initial) {
    BooleanEntry e = table.getBooleanTopic(name).getEntry(initial);
    e.set(initial);
    m_handles.add(e);
    return e;
  }

  @Override
  public void disabledPeriodic() {
    updateGains();
    m_arm.setIdleModes(m_elevBrake.get(), m_armBrake.get());
  }

  @Override
  public void periodic() {
    m_ran = true;
    updateGains();
    m_arm.setIdleModes(m_elevBrake.get(), m_armBrake.get());
  }

  @Override
  public void close() {
    m_arm.setIdleModes(true, true); // never leave this op mode in coast
    if (m_ran) {
      s_closedAfterRunningAt = Timer.getTimestamp();
    }
    // The framework builds a fresh op mode object after every enable/disable, so release our NT
    // handles. Tuned gains are kept on the mechanism (until reboot) and re-read by the next one.
    for (AutoCloseable handle : m_handles) {
      try {
        handle.close();
      } catch (Exception e) {
        // ignore
      }
    }
  }

  private void updateGains() {
    if (m_resetGains.get()) {
      m_resetGains.set(false);
      ElevatorArmGains d = ElevatorArmGains.defaults();
      m_elevP.set(d.elevatorP());
      m_elevD.set(d.elevatorD());
      m_elevKs.set(d.elevatorKs());
      m_elevKg.set(d.elevatorKg());
      m_elevKv.set(d.elevatorKv());
      m_elevKa.set(d.elevatorKa());
      m_elevMaxVel.set(d.elevatorMaxVelocity());
      m_elevMaxAccel.set(d.elevatorMaxAccel());
      m_armP.set(d.armP());
      m_armD.set(d.armD());
      m_armKs.set(d.armKs());
      m_armKg.set(d.armKg());
      m_armKv.set(d.armKv());
      m_armKa.set(d.armKa());
      m_armMaxVel.set(d.armMaxVelocity());
      m_armMaxAccel.set(d.armMaxAccel());
    }

    ElevatorArmGains requested =
        new ElevatorArmGains(
            m_elevP.get(),
            m_elevD.get(),
            m_elevKs.get(),
            m_elevKg.get(),
            m_elevKv.get(),
            m_elevKa.get(),
            m_elevMaxVel.get(),
            m_elevMaxAccel.get(),
            m_armP.get(),
            m_armD.get(),
            m_armKs.get(),
            m_armKg.get(),
            m_armKv.get(),
            m_armKa.get(),
            m_armMaxVel.get(),
            m_armMaxAccel.get());
    if (!requested.equals(m_arm.getGains())) {
      m_arm.applyGains(requested);
      System.out.println("[TuneElevatorArm] Applied " + requested);
    }

    if (m_printGains.get()) {
      m_printGains.set(false);
      System.out.println(
          "[TuneElevatorArm] Paste into Constants.ElevatorArmConstants:\n"
              + requested.toConstantsText());
    }
  }

  /** Runs the requested test until disabled. */
  private Command testCommand() {
    return m_arm
        .run(
            coroutine -> {
              Timer timer = Timer.createStarted();
              String lastMode = "";
              double lastElevGoal = Double.NaN;
              double lastArmGoalDeg = Double.NaN;
              while (true) {
                String mode = m_mode.get().trim().toLowerCase();
                if (!mode.equals(lastMode)) {
                  m_arm.holdHere(); // switching tests: start from where the mechanism is
                  lastMode = mode;
                  lastElevGoal = Double.NaN;
                  lastArmGoalDeg = Double.NaN;
                }

                switch (mode) {
                  case "home" -> {
                    m_statusPub.set("Homing elevator...");
                    boolean ok = m_arm.homeElevator(coroutine);
                    m_statusPub.set(ok ? "Elevator homed. Mode set to hold." : "Homing FAILED");
                    m_mode.set("hold");
                    lastMode = "hold";
                  }
                  case "hold" -> {
                    if (!m_arm.isElevatorHomed()) {
                      m_statusPub.set("Holding. Elevator NOT HOMED: set Mode to home");
                    }
                  }
                  case "elevator_voltage" -> {
                    m_statusPub.set("Elevator open-loop voltage test (arm holding)");
                    m_arm.setElevatorVoltage(clampVolts(m_elevVolts.get()));
                  }
                  case "arm_voltage" -> {
                    m_statusPub.set("Arm open-loop voltage test (elevator holding)");
                    m_arm.setArmVoltage(clampVolts(m_armVolts.get()));
                  }
                  default -> {
                    double period = Math.max(0.2, m_squareWavePeriod.get());
                    boolean useB = m_squareWave.get() && (timer.get() % (2 * period)) >= period;
                    double elevGoal = useB ? m_elevB.get() : m_elevA.get();
                    double armGoalDeg = useB ? m_armBDeg.get() : m_armADeg.get();
                    // Only re-plan when the goal changes, so each move runs its full profile.
                    if (elevGoal != lastElevGoal || armGoalDeg != lastArmGoalDeg) {
                      m_arm.setJointGoals(elevGoal, Math.toRadians(armGoalDeg));
                      lastElevGoal = elevGoal;
                      lastArmGoalDeg = armGoalDeg;
                    }
                    m_statusPub.set(
                        "Setpoint test: " + (useB ? "B" : "A") + (m_arm.atGoal() ? " (at goal)" : ""));
                  }
                }
                coroutine.yield();
              }
            })
        .whenCanceled(
            () -> {
              m_arm.holdHere();
              m_statusPub.set("Stopped. CLEAR AREA. Set Test/* then Enable.");
            })
        .named("Pit.TuneElevatorArm");
  }

  private static double clampVolts(double volts) {
    return Math.clamp(volts, -MAX_TEST_VOLTS, MAX_TEST_VOLTS);
  }
}
