package frc.robot.opmodes.utility;

import com.revrobotics.REVLibError;
import frc.robot.Constants.DriveConstants;
import frc.robot.Robot;
import frc.robot.mechanisms.Drive;
import frc.robot.mechanisms.MAXSwerveModule;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.RobotState;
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
  private final Drive m_drive;
  private final StringPublisher m_statusPub;
  private final DoublePublisher[] m_readingDegPub = new DoublePublisher[4];
  private final DoublePublisher[] m_offsetPub = new DoublePublisher[4];
  private final StringPublisher[] m_resultPub = new StringPublisher[4];
  private final StringEntry m_modulesEntry;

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

  /** Find, verify and save the offset that makes this module's encoder read {@code targetRot}. */
  private static String rezeroModule(
      Coroutine coroutine, MAXSwerveModule module, double targetRot) {
    return AbsoluteEncoderRezero.rezero(
        coroutine,
        new AbsoluteEncoderRezero.ZeroableEncoder() {
          @Override
          public double reading() {
            return module.getAbsoluteRotations();
          }

          @Override
          public double zeroOffset() {
            return module.getZeroOffset();
          }

          @Override
          public REVLibError setZeroOffset(double offsetRotations, boolean persist) {
            return module.setZeroOffset(offsetRotations, persist);
          }
        },
        targetRot);
  }
}
