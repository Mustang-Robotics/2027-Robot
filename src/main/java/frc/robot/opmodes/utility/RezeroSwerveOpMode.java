package frc.robot.opmodes.utility;

import static org.wpilib.units.Units.Seconds;

import com.revrobotics.REVLibError;
import frc.robot.Constants.DriveConstants;
import frc.robot.Robot;
import frc.robot.mechanisms.Drive;
import frc.robot.mechanisms.MAXSwerveModule;
import java.util.OptionalDouble;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.util.MathUtil;
import org.wpilib.networktables.DoublePublisher;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StringEntry;
import org.wpilib.networktables.StringPublisher;
import org.wpilib.opmode.OpMode;

/**
 * Shared logic for the two pit op modes that re-zero the MAXSwerve absolute encoders without REV
 * Hardware Client. See {@link RezeroJigOpMode} (REV alignment jig) and {@link
 * RezeroWheelsForwardOpMode} (no jig, wheels pointed forward on the robot).
 *
 * <p>Each selected module's new offset is measured, written, verified and burned to the SPARK MAX's
 * flash, so it survives power cycles exactly like an offset set in REV Hardware Client. Nothing
 * moves during these op modes.
 *
 * <p>{@code /Pit/Rezero/Modules} picks which modules to zero: {@code ALL} (default) or a list such as
 * {@code FL} or {@code FL,BR}. Handy when you only have one jig.
 */
public abstract class RezeroSwerveOpMode implements OpMode {
  /** How long to wait after a config write for the next absolute-encoder status frame. */
  private static final double SETTLE_SECONDS = 0.3;

  /** How close (rotations) a verified reading must be to the target: 0.002 rot = 0.7 degrees. */
  private static final double TOLERANCE_ROT = 0.002;

  private final Drive m_drive;
  private final StringPublisher m_statusPub;
  private final DoublePublisher[] m_readingDegPub = new DoublePublisher[4];
  private final DoublePublisher[] m_offsetPub = new DoublePublisher[4];
  private final StringPublisher[] m_resultPub = new StringPublisher[4];
  private final StringEntry m_modulesEntry;
  private final String m_readyMessage;

  /**
   * @param readyMessage shown in {@code /Pit/Rezero/Status} while waiting to be enabled.
   */
  protected RezeroSwerveOpMode(Robot robot, String readyMessage) {
    m_drive = robot.drive;

    NetworkTable table = NetworkTableInstance.getDefault().getTable("Pit/Rezero");
    m_statusPub = table.getStringTopic("Status").publish();
    for (int i = 0; i < 4; i++) {
      NetworkTable mod = table.getSubTable(DriveConstants.MODULE_NAMES[i]);
      m_readingDegPub[i] = mod.getDoubleTopic("AbsoluteReadingDeg").publish();
      m_offsetPub[i] = mod.getDoubleTopic("StoredZeroOffsetRot").publish();
      m_resultPub[i] = mod.getStringTopic("Result").publish();
      m_resultPub[i].set("not run");
    }
    m_modulesEntry = table.getStringTopic("Modules").getEntry("ALL");
    m_modulesEntry.setDefault("ALL"); // keeps whatever you typed last time
    m_readyMessage = readyMessage;
    m_statusPub.set(readyMessage + " (Modules: " + m_modulesEntry.get() + ")");

    // Only bound while this op mode is selected.
    new Trigger(RobotState::isEnabled).onTrue(rezeroCommand());
  }

  @Override
  public void close() {
    // A fresh op mode object is built after every enable/disable; release our NT publishers.
    m_statusPub.close();
    m_modulesEntry.close();
    for (int i = 0; i < 4; i++) {
      m_readingDegPub[i].close();
      m_offsetPub[i].close();
      m_resultPub[i].close();
    }
  }

  @Override
  public void disabledPeriodic() {
    publishLiveReadings();
  }

  @Override
  public void periodic() {
    publishLiveReadings();
  }

  /** What module {@code i}'s encoder should read once zeroed, in rotations [0, 1). */
  protected abstract double targetRotations(int moduleIndex);

  /** Parse /Pit/Rezero/Modules. Returns null if it names a module that doesn't exist. */
  private boolean[] selectedModules() {
    String text = m_modulesEntry.get().trim().toUpperCase();
    boolean[] selected = new boolean[4];
    if (text.isEmpty() || text.equals("ALL")) {
      java.util.Arrays.fill(selected, true);
      return selected;
    }
    for (String part : text.split("[,\\s]+")) {
      int index = java.util.Arrays.asList(DriveConstants.MODULE_NAMES).indexOf(part);
      if (index < 0) {
        return null;
      }
      selected[index] = true;
    }
    return selected;
  }

  private void publishLiveReadings() {
    MAXSwerveModule[] modules = m_drive.getModules();
    for (int i = 0; i < 4; i++) {
      m_readingDegPub[i].set(modules[i].getAbsoluteRotations() * 360.0);
      m_offsetPub[i].set(modules[i].getZeroOffset());
    }
  }

  /** Requires the drive so nothing else can move it while we reconfigure the encoders. */
  private Command rezeroCommand() {
    return m_drive
        .run(
            coroutine -> {
              m_drive.stopModules();
              boolean[] selected = selectedModules();
              if (selected == null) {
                String status =
                    "Bad /Pit/Rezero/Modules value '"
                        + m_modulesEntry.get()
                        + "'. Use ALL or e.g. FL,BR. Nothing changed.";
                m_statusPub.set(status);
                DriverStationErrors.reportError("[Rezero] " + status, false);
                coroutine.park();
              }
              m_statusPub.set("Rezeroing...");
              MAXSwerveModule[] modules = m_drive.getModules();
              int attempted = 0;
              int ok = 0;
              for (int i = 0; i < 4; i++) {
                if (!selected[i]) {
                  continue;
                }
                attempted++;
                String result = rezeroModule(coroutine, modules[i], targetRotations(i));
                m_resultPub[i].set(result);
                if (result.startsWith("OK")) {
                  ok++;
                } else {
                  DriverStationErrors.reportError(
                      "Rezero " + modules[i].getName() + ": " + result, false);
                }
                System.out.println("[Rezero] " + modules[i].getName() + ": " + result);
              }
              String status =
                  ok == attempted
                      ? "Done: " + ok + " module(s) zeroed and saved. Disable now."
                      : "FAILED on " + (attempted - ok) + " module(s); see Result entries.";
              m_statusPub.set(status);
              System.out.println("[Rezero] " + status);
              coroutine.park(); // Hold here (doing nothing) until disabled.
            })
        .named("Pit.RezeroSwerve");
  }

  /**
   * Find, verify and persist the zero offset that makes this module's encoder read {@code
   * targetRot} at its current (aligned) position.
   *
   * <p>REV defines the zero offset in the encoder's raw, non-inverted frame, while we read the
   * inverted value. Rather than rely on that detail, we measure with a zero offset of 0, try the
   * candidate offsets for both conventions, and keep the one whose read-back actually matches.
   */
  private String rezeroModule(Coroutine coroutine, MAXSwerveModule module, double targetRot) {
    double originalOffset = module.getZeroOffset();

    REVLibError err = module.setZeroOffset(0.0, false);
    if (err != REVLibError.kOk) {
      return "ERROR clearing offset: " + err;
    }
    coroutine.wait(Seconds.of(SETTLE_SECONDS));
    double reading = module.getAbsoluteRotations();
    if (Double.isNaN(reading)) {
      module.setZeroOffset(originalOffset, false);
      return "ERROR: no absolute encoder reading (check encoder cable)";
    }

    // Candidate offsets for "reading = raw - offset" and "reading = offset - raw" conventions.
    double[] candidates = {
      reading - targetRot, // non-inverted semantics
      (1.0 - reading) - targetRot, // offset in raw frame with an inverted reading
      reading + targetRot,
      (1.0 - reading) + targetRot
    };
    OptionalDouble chosen = OptionalDouble.empty();
    for (double candidate : candidates) {
      module.setZeroOffset(candidate, false);
      coroutine.wait(Seconds.of(SETTLE_SECONDS));
      double check = module.getAbsoluteRotations();
      if (Math.abs(MathUtil.inputModulus(check - targetRot, -0.5, 0.5)) < TOLERANCE_ROT) {
        chosen = OptionalDouble.of(MAXSwerveModule.wrapRotations(candidate));
        break;
      }
    }

    if (chosen.isEmpty()) {
      module.setZeroOffset(originalOffset, false);
      return "ERROR: could not verify a new offset; restored the old one ("
          + String.format("%.4f", originalOffset)
          + "). Was the wheel moving?";
    }

    err = module.setZeroOffset(chosen.getAsDouble(), true); // burn to flash
    if (err != REVLibError.kOk) {
      return "ERROR saving to flash: " + err;
    }
    coroutine.wait(Seconds.of(SETTLE_SECONDS));
    return String.format(
        "OK offset %.4f -> %.4f rot (reads %.1f deg)",
        originalOffset, chosen.getAsDouble(), module.getAbsoluteRotations() * 360.0);
  }
}
