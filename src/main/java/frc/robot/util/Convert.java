package frc.robot.util;

import org.wpilib.units.Units;

/**
 * Scalar conversions.
 *
 * <p>WPILib 2027 removed the {@code Convert.metersToFeet(...)}-style static helpers; only unit
 * objects remain ({@code Units.Feet.convertFrom(value, Units.Meters)}). These shims keep the robot
 * code readable and the call sites unchanged from 2026.
 */
public final class Convert {
  private Convert() {}

  public static double metersToFeet(double meters) {
    return Units.Feet.convertFrom(meters, Units.Meters);
  }

  public static double feetToMeters(double feet) {
    return Units.Meters.convertFrom(feet, Units.Feet);
  }

  public static double inchesToMeters(double inches) {
    return Units.Meters.convertFrom(inches, Units.Inches);
  }

  public static double metersToInches(double meters) {
    return Units.Inches.convertFrom(meters, Units.Meters);
  }
}
