package frc.robot.util;

import com.ctre.phoenix6.CANBus;
import org.wpilib.hardware.bus.CANPort;

/**
 * Bus plumbing shared by every motor controller.
 *
 * <p>2027 requires an explicit CAN bus on all device constructors. The SystemCore exposes
 * can_s0..can_s4 (on-board) and can_d0..can_d19 (device) buses as {@link CANPort} values; team 20
 * runs everything on the first on-board bus.
 */
public final class CAN {
  private CAN() {}

  public static final CANPort kPort = CANPort.CAN_S0;
  public static final CANBus kBus = new CANBus(kPort);
}
