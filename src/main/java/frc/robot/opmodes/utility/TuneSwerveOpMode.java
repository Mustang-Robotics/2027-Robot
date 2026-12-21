package frc.robot.opmodes.utility;

import frc.robot.Constants.DriveConstants;
import frc.robot.Robot;
import frc.robot.mechanisms.Drive;
import frc.robot.mechanisms.MAXSwerveModule;
import frc.robot.mechanisms.SwerveGains;
import org.wpilib.command3.Command;
import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.networktables.BooleanEntry;
import org.wpilib.networktables.DoubleEntry;
import org.wpilib.networktables.DoublePublisher;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StringEntry;
import org.wpilib.networktables.StringPublisher;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Utility;
import org.wpilib.system.Timer;
import java.util.ArrayList;
import java.util.List;

/**
 * Pit utility: tune swerve PID and feedforward live over NetworkTables, no REV Hardware Client.
 *
 * <p><b>Put the robot on blocks — the wheels spin.</b> Open {@code /Tuning/Swerve} in Elastic,
 * AdvantageScope or Glass.
 *
 * <p><b>Gains</b> ({@code /Tuning/Swerve/Gains/...}) are in human units and apply to all four
 * modules within one loop of being edited, enabled or disabled. They live only in SPARK RAM and stay
 * applied (in every op mode, so you can test-drive them in teleop) until the robot code restarts.
 * When you like them, set {@code PrintGains} true and copy the printed block into {@code
 * Constants.ModuleConstants.DefaultGains}. {@code ResetToCodeDefaults} puts the code values back.
 *
 * <p><b>Test</b> ({@code /Tuning/Swerve/Test/...}) runs while enabled:
 *
 * <ul>
 *   <li>{@code Mode = "closedloop"}: drive at {@code VelocityMps} with wheels at {@code AngleDeg}.
 *       If {@code SquareWave} is true, both alternate between the setpoint and zero/0° every {@code
 *       SquareWavePeriodSec} so you can see the step response.
 *   <li>{@code Mode = "voltage"}: apply {@code Volts} open-loop to the drive motors with wheels at
 *       {@code AngleDeg}. Raise slowly until the wheels just turn (kS), then read {@code
 *       Measured/VelocityMps} at a few voltages to get kV = (V - kS) / velocity.
 * </ul>
 *
 * Measured vs desired values for each module are under {@code /Tuning/Swerve/Modules}; also see
 * {@code /Drive/MeasuredStates} and {@code /Drive/DesiredStates} in AdvantageScope's swerve view.
 */
@Utility(
    name = "Pit: Tune Swerve",
    group = "Pit",
    description = "ROBOT ON BLOCKS. Edit /Tuning/Swerve in a dashboard")
public class TuneSwerveOpMode implements OpMode {
  private final Drive m_drive;
  private final List<AutoCloseable> m_handles = new ArrayList<>();

  // Gains
  private final DoubleEntry m_driveP;
  private final DoubleEntry m_driveI;
  private final DoubleEntry m_driveD;
  private final DoubleEntry m_driveKs;
  private final DoubleEntry m_driveKv;
  private final DoubleEntry m_driveKa;
  private final DoubleEntry m_turnP;
  private final DoubleEntry m_turnI;
  private final DoubleEntry m_turnD;
  private final BooleanEntry m_printGains;
  private final BooleanEntry m_resetGains;

  // Test setpoints
  private final StringEntry m_mode;
  private final DoubleEntry m_velocityMps;
  private final DoubleEntry m_angleDeg;
  private final DoubleEntry m_volts;
  private final BooleanEntry m_squareWave;
  private final DoubleEntry m_squareWavePeriod;
  private final StringPublisher m_statusPub;

  // Per-module telemetry
  private final DoublePublisher[] m_measVel = new DoublePublisher[4];
  private final DoublePublisher[] m_desVel = new DoublePublisher[4];
  private final DoublePublisher[] m_measAngle = new DoublePublisher[4];
  private final DoublePublisher[] m_desAngle = new DoublePublisher[4];
  private final DoublePublisher[] m_current = new DoublePublisher[4];
  private final DoublePublisher[] m_appliedVolts = new DoublePublisher[4];

  public TuneSwerveOpMode(Robot robot) {
    m_drive = robot.drive;
    NetworkTable root = NetworkTableInstance.getDefault().getTable("Tuning/Swerve");
    NetworkTable gains = root.getSubTable("Gains");
    NetworkTable test = root.getSubTable("Test");

    SwerveGains g = m_drive.getGains();
    m_driveP = entry(gains, "Drive/kP", g.driveP());
    m_driveI = entry(gains, "Drive/kI", g.driveI());
    m_driveD = entry(gains, "Drive/kD", g.driveD());
    m_driveKs = entry(gains, "Drive/kS_volts", g.driveKs());
    m_driveKv = entry(gains, "Drive/kV_voltsPerMps", g.driveKv());
    m_driveKa = entry(gains, "Drive/kA_voltsPerMpsSq", g.driveKa());
    m_turnP = entry(gains, "Turn/kP", g.turnP());
    m_turnI = entry(gains, "Turn/kI", g.turnI());
    m_turnD = entry(gains, "Turn/kD", g.turnD());
    m_printGains = boolEntry(gains, "PrintGains", false);
    m_resetGains = boolEntry(gains, "ResetToCodeDefaults", false);

    m_mode = test.getStringTopic("Mode").getEntry("closedloop");
    m_mode.set(m_mode.get());
    m_handles.add(m_mode);
    m_velocityMps = keepEntry(test, "VelocityMps", 0.0);
    m_angleDeg = keepEntry(test, "AngleDeg", 0.0);
    m_volts = keepEntry(test, "Volts", 0.0);
    m_squareWave = test.getBooleanTopic("SquareWave").getEntry(false);
    m_squareWave.set(m_squareWave.get());
    m_handles.add(m_squareWave);
    m_squareWavePeriod = keepEntry(test, "SquareWavePeriodSec", 2.0);
    m_statusPub = root.getStringTopic("Status").publish();
    m_handles.add(m_statusPub);
    m_statusPub.set("ROBOT ON BLOCKS. Set Test/* then Enable.");

    NetworkTable modules = root.getSubTable("Modules");
    for (int i = 0; i < 4; i++) {
      NetworkTable mod = modules.getSubTable(DriveConstants.MODULE_NAMES[i]);
      m_measVel[i] = pub(mod, "Measured/VelocityMps");
      m_desVel[i] = pub(mod, "Desired/VelocityMps");
      m_measAngle[i] = pub(mod, "Measured/AngleDeg");
      m_desAngle[i] = pub(mod, "Desired/AngleDeg");
      m_current[i] = pub(mod, "DriveCurrentAmps");
      m_appliedVolts[i] = pub(mod, "DriveAppliedVolts");
    }

    new Trigger(RobotState::isEnabled).onTrue(testCommand());
  }

  /** Gains: always published from the Drive's current gains (which survive op mode restarts). */
  private DoubleEntry entry(NetworkTable table, String name, double initial) {
    DoubleEntry e = table.getDoubleTopic(name).getEntry(initial);
    e.set(initial); // publish so it shows up (and is editable) on dashboards immediately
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

  private DoublePublisher pub(NetworkTable table, String name) {
    DoublePublisher p = table.getDoubleTopic(name).publish();
    m_handles.add(p);
    return p;
  }

  @Override
  public void disabledPeriodic() {
    updateGains();
    publishTelemetry();
  }

  @Override
  public void periodic() {
    updateGains();
    publishTelemetry();
  }

  @Override
  public void close() {
    // The framework builds a fresh op mode object after every enable/disable, so release our NT
    // handles. Tuned gains are kept on the Drive (until reboot) and re-read by the next instance.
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
      SwerveGains d = SwerveGains.defaults();
      m_driveP.set(d.driveP());
      m_driveI.set(d.driveI());
      m_driveD.set(d.driveD());
      m_driveKs.set(d.driveKs());
      m_driveKv.set(d.driveKv());
      m_driveKa.set(d.driveKa());
      m_turnP.set(d.turnP());
      m_turnI.set(d.turnI());
      m_turnD.set(d.turnD());
    }

    SwerveGains requested =
        new SwerveGains(
            m_driveP.get(),
            m_driveI.get(),
            m_driveD.get(),
            m_driveKs.get(),
            m_driveKv.get(),
            m_driveKa.get(),
            m_turnP.get(),
            m_turnI.get(),
            m_turnD.get());
    if (!requested.equals(m_drive.getGains())) {
      m_drive.applyGains(requested);
      System.out.println("[Tune] Applied " + requested);
    }

    if (m_printGains.get()) {
      m_printGains.set(false);
      System.out.println(
          String.format(
              """
              [Tune] Paste into Constants.ModuleConstants.DefaultGains:
                    public static final double DRIVE_P = %s;
                    public static final double DRIVE_I = %s;
                    public static final double DRIVE_D = %s;
                    public static final double DRIVE_KS = %s;
                    public static final double DRIVE_KV = %s;
                    public static final double DRIVE_KA = %s;
                    public static final double TURN_P = %s;
                    public static final double TURN_I = %s;
                    public static final double TURN_D = %s;""",
              requested.driveP(),
              requested.driveI(),
              requested.driveD(),
              requested.driveKs(),
              requested.driveKv(),
              requested.driveKa(),
              requested.turnP(),
              requested.turnI(),
              requested.turnD()));
    }
  }

  private void publishTelemetry() {
    MAXSwerveModule[] modules = m_drive.getModules();
    for (int i = 0; i < 4; i++) {
      SwerveModuleVelocity measured = modules[i].getVelocity();
      SwerveModuleVelocity desired = modules[i].getDesiredState();
      m_measVel[i].set(measured.velocity);
      m_measAngle[i].set(measured.angle.getDegrees());
      m_desVel[i].set(desired.velocity);
      m_desAngle[i].set(desired.angle.getDegrees());
      m_current[i].set(modules[i].getDriveCurrentAmps());
      m_appliedVolts[i].set(modules[i].getDriveAppliedVolts());
    }
  }

  /** Runs the requested test until disabled. */
  private Command testCommand() {
    return m_drive
        .run(
            coroutine -> {
              Timer timer = Timer.createStarted();
              while (true) {
                boolean secondHalf =
                    m_squareWave.get()
                        && (timer.get() % (2 * Math.max(0.2, m_squareWavePeriod.get())))
                            >= Math.max(0.2, m_squareWavePeriod.get());
                double velocity = secondHalf ? 0.0 : m_velocityMps.get();
                Rotation2d angle =
                    secondHalf ? Rotation2d.ZERO : Rotation2d.fromDegrees(m_angleDeg.get());

                if ("voltage".equalsIgnoreCase(m_mode.get().trim())) {
                  m_statusPub.set("Running open-loop voltage test");
                  for (MAXSwerveModule module : m_drive.getModules()) {
                    module.setDriveVoltage(m_volts.get(), angle);
                  }
                } else {
                  m_statusPub.set("Running closed-loop test");
                  for (MAXSwerveModule module : m_drive.getModules()) {
                    module.setRawState(velocity, angle);
                  }
                }
                coroutine.yield();
              }
            })
        .whenCanceled(
            () -> {
              m_drive.stopModules();
              m_statusPub.set("Stopped. ROBOT ON BLOCKS. Set Test/* then Enable.");
            })
        .named("Pit.TuneSwerve");
  }
}
