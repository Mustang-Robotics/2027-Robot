package frc.robot;

import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.hal.can.CANStatus;
import org.wpilib.networktables.DoublePublisher;
import org.wpilib.networktables.IntegerPublisher;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.system.RobotController;
import org.wpilib.util.Alert;

/**
 * Publishes the health of each SystemCore CAN bus (S0..S4) to {@code /CAN/<bus>/...} five times a
 * second, and raises an alert when a bus goes "bus-off" (the controller gave up because of too
 * many errors, almost always a wiring or termination problem).
 *
 * <p>{@code Utilization} is exactly what WPILib reports. On the roboRIO this was a 0..1 fraction;
 * check the scale on SystemCore before trusting a threshold. Rough guide: keep a bus under about
 * half full. Rising {@code ReceiveErrorCount} / {@code TransmitErrorCount} mean a bad connector or
 * missing terminator on that bus, even if everything still works.
 */
public class CanBusMonitor {
  private static final CANPort[] BUSES = {
    CANPort.CAN_S0, CANPort.CAN_S1, CANPort.CAN_S2, CANPort.CAN_S3, CANPort.CAN_S4
  };
  private static final int LOOPS_PER_UPDATE = 10;

  private final DoublePublisher[] m_utilization = new DoublePublisher[BUSES.length];
  private final IntegerPublisher[] m_busOff = new IntegerPublisher[BUSES.length];
  private final IntegerPublisher[] m_txFull = new IntegerPublisher[BUSES.length];
  private final IntegerPublisher[] m_rxErrors = new IntegerPublisher[BUSES.length];
  private final IntegerPublisher[] m_txErrors = new IntegerPublisher[BUSES.length];
  private final Alert[] m_busOffAlerts = new Alert[BUSES.length];
  private final int[] m_lastBusOffCount = new int[BUSES.length];
  private int m_loops = 0;

  public CanBusMonitor() {
    NetworkTable root = NetworkTableInstance.getDefault().getTable("CAN");
    for (int i = 0; i < BUSES.length; i++) {
      String name = busName(BUSES[i]);
      NetworkTable table = root.getSubTable(name);
      m_utilization[i] = table.getDoubleTopic("Utilization").publish();
      m_busOff[i] = table.getIntegerTopic("BusOffCount").publish();
      m_txFull[i] = table.getIntegerTopic("TxFullCount").publish();
      m_rxErrors[i] = table.getIntegerTopic("ReceiveErrorCount").publish();
      m_txErrors[i] = table.getIntegerTopic("TransmitErrorCount").publish();
      m_busOffAlerts[i] =
          new Alert("Alerts", "CAN/" + name, "CAN bus " + name + " went bus-off", Alert.Level.HIGH);
      m_lastBusOffCount[i] = -1;
    }
  }

  private static String busName(CANPort bus) {
    return bus.name().replace("CAN_", "");
  }

  /** Call every loop; it only reads the buses every {@value #LOOPS_PER_UPDATE} loops. */
  public void periodic() {
    if (m_loops++ % LOOPS_PER_UPDATE != 0) {
      return;
    }
    for (int i = 0; i < BUSES.length; i++) {
      CANStatus status = RobotController.getCANStatus(BUSES[i]);
      m_utilization[i].set(status.percentBusUtilization);
      m_busOff[i].set(status.busOffCount);
      m_txFull[i].set(status.txFullCount);
      m_rxErrors[i].set(status.receiveErrorCount);
      m_txErrors[i].set(status.transmitErrorCount);
      if (m_lastBusOffCount[i] >= 0 && status.busOffCount > m_lastBusOffCount[i]) {
        String text =
            "CAN bus "
                + busName(BUSES[i])
                + " went bus-off ("
                + status.busOffCount
                + " times since boot): check wiring and termination";
        m_busOffAlerts[i].setText(text);
        m_busOffAlerts[i].set(true);
        DriverStationErrors.reportError(text, false);
      }
      m_lastBusOffCount[i] = status.busOffCount;
    }
  }
}
