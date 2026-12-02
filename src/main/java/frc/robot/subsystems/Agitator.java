package frc.robot.subsystems;

import frc.robot.util.CAN;

import static frc.robot.Constants.*;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;

import org.wpilib.telemetry.Telemetry;
import org.wpilib.command2.SubsystemBase;
import frc.robot.Constants.Subsystems.AgitatorConstants;

/**
 * The Transport subsystem is responsible for moving game pieces from the intake
 * to the shooter. It uses a motor controller to achieve this functionality.
 */
public class Agitator extends SubsystemBase {
	private static Agitator s_theAgitator;
	private final SparkFlex m_agitator;

	/**
	 * Constructs a new Transport subsystem.
	 * This initializes the motor controller and ensures only one instance of the
	 * subsystem exists.
	 */
	public Agitator() {
		m_agitator = new SparkFlex(CAN.kPort, AgitatorConstants.kAgitatorPort, MotorType.kBrushless);
		SparkMaxConfig config = new SparkMaxConfig();
		config.inverted(AgitatorConstants.kAgitatorInvert);
		config.smartCurrentLimit(AgitatorConstants.kAgitatorSmartCurrentLimit);
		config.secondaryCurrentLimit(AgitatorConstants.kAgitatorSecondaryCurrentLimit);
		m_agitator.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

		if (s_theAgitator == null) {
			s_theAgitator = this;
		} else {
			throw new Error("The Agitator subsystem has already been created");
		}
	}

	/**
	 * Retrieves the singleton instance of the Transport subsystem.
	 *
	 * @return The singleton instance of the Transport subsystem.
	 */
	public static Agitator getAgitator() {
		return s_theAgitator;
	}

	/**
	 * Sets the motor speed for the transport subsystem.
	 *
	 * @param speed The speed to set, between -1.0 and 1.0.
	 */
	public static void setPower(double speed) {
		s_theAgitator.m_agitator.setThrottle(speed);
	}

	/**
	 * Stops the transport motor by setting its speed to zero.
	 */
	public static void stop() {
		s_theAgitator.m_agitator.setThrottle(0);
	}

	@Override
	public void periodic() {
		if (kLogging) {
			Telemetry.log("Agitator/Current", s_theAgitator.m_agitator.getOutputCurrent());
			Telemetry.log("Agitator/Voltage", s_theAgitator.m_agitator.getAppliedOutput());
		}
	}
}