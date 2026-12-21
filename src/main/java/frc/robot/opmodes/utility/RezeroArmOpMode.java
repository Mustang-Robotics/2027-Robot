package frc.robot.opmodes.utility;

import com.revrobotics.REVLibError;
import frc.robot.Robot;
import frc.robot.mechanisms.ElevatorArm;
import org.wpilib.command3.Command;
import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.RobotState;
import org.wpilib.networktables.DoublePublisher;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StringPublisher;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Utility;

/**
 * Pit utility: zero the arm's absolute encoder with the arm horizontal, no REV Hardware Client.
 *
 * <ol>
 *   <li>While disabled, set the arm exactly horizontal (check with a level) and keep it there:
 *       rest it on a block or have someone hold it.
 *   <li>Enable. The arm motor is switched off (brake mode) while the elevator holds its position.
 *       The new offset is measured, verified and saved to the SPARK MAX's memory, so it survives
 *       power cycles exactly like an offset set in REV Hardware Client.
 *   <li>When {@code /Pit/RezeroArm/Status} says Done, disable.
 * </ol>
 *
 * {@code /Pit/RezeroArm/ArmReadingDeg} shows the live angle so you can check it before and after.
 */
@Utility(
    name = "Pit: Rezero Arm",
    group = "Pit",
    description = "Hold the arm level, then enable")
public class RezeroArmOpMode implements OpMode {
  private final ElevatorArm m_arm;
  private final StringPublisher m_statusPub;
  private final StringPublisher m_resultPub;
  private final DoublePublisher m_readingDegPub;
  private final DoublePublisher m_offsetPub;

  public RezeroArmOpMode(Robot robot) {
    m_arm = robot.elevatorArm;
    NetworkTable table = NetworkTableInstance.getDefault().getTable("Pit/RezeroArm");
    m_statusPub = table.getStringTopic("Status").publish();
    m_resultPub = table.getStringTopic("Result").publish();
    m_readingDegPub = table.getDoubleTopic("ArmReadingDeg").publish();
    m_offsetPub = table.getDoubleTopic("StoredZeroOffsetRot").publish();
    m_statusPub.set("Set the arm level (horizontal) and hold it there, then Enable.");
    m_resultPub.set("not run");

    // Only bound while this op mode is selected.
    new Trigger(RobotState::isEnabled).onTrue(rezeroCommand());
  }

  @Override
  public void close() {
    // A fresh op mode object is built after every enable/disable; release our NT publishers.
    m_statusPub.close();
    m_resultPub.close();
    m_readingDegPub.close();
    m_offsetPub.close();
  }

  @Override
  public void disabledPeriodic() {
    publishLiveReadings();
  }

  @Override
  public void periodic() {
    publishLiveReadings();
  }

  private void publishLiveReadings() {
    m_readingDegPub.set(Math.toDegrees(m_arm.getArmAngleRad()));
    m_offsetPub.set(m_arm.getArmZeroOffset());
  }

  /** Requires the elevator/arm so nothing else can move it while the encoder is reconfigured. */
  private Command rezeroCommand() {
    return m_arm
        .run(
            coroutine -> {
              m_arm.setArmVoltage(0.0); // arm motor off; the elevator keeps holding
              m_statusPub.set("Rezeroing arm...");
              String result =
                  AbsoluteEncoderRezero.rezero(
                      coroutine,
                      new AbsoluteEncoderRezero.ZeroableEncoder() {
                        @Override
                        public double reading() {
                          return m_arm.getArmAbsoluteRotations();
                        }

                        @Override
                        public double zeroOffset() {
                          return m_arm.getArmZeroOffset();
                        }

                        @Override
                        public REVLibError setZeroOffset(double offsetRotations, boolean persist) {
                          return m_arm.setArmZeroOffset(offsetRotations, persist);
                        }
                      },
                      0.0);
              m_resultPub.set(result);
              System.out.println("[RezeroArm] " + result);
              if (result.startsWith("OK")) {
                m_statusPub.set("Done: arm zeroed and saved. Disable now.");
              } else {
                m_statusPub.set("FAILED; see Result.");
                DriverStationErrors.reportError("Rezero arm: " + result, false);
              }
              coroutine.park(); // Hold here (arm motor off) until disabled.
            })
        .named("Pit.RezeroArm");
  }
}
