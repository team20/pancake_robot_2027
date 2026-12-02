package frc.robot.subsystems;

import frc.robot.util.CAN;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkAbsoluteEncoder;
import com.revrobotics.spark.SparkLowLevel.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import org.wpilib.telemetry.Telemetry;
import org.wpilib.command2.SubsystemBase;
import frc.robot.AngleUtility;
import frc.robot.Constants;

/**
 * An angular position subsystem is a motor controlled by a spark max attached
 * to an absolute encoder. This class makes it easy to move to a specific
 * angle/position and also perform relative movements within set boundaries.
 */
public class AngularPositionSubsystem extends SubsystemBase {
	private double m_dutyCycle;
	private final SparkMax m_motor;
	private final double m_minAngle;
	private final double m_maxAngle;
	private final String m_name;
	private final double m_maxDutyCycle;
	private final SparkAbsoluteEncoder m_encoder;
	private final SparkClosedLoopController m_controller;
	private double m_setpoint;
	private double m_tolerance;

	public AngularPositionSubsystem(int id, String name,
			double kP, double kI, double kS,
			int currentLimit, int smartCurrentLimit,
			double minAngle, double maxAngle,
			double conversionFactor,
			double maxDutyCycle, boolean motorInverted, boolean encoderInverted, double tolerance) {
		m_name = name;
		m_minAngle = minAngle;
		m_maxAngle = maxAngle;
		m_maxDutyCycle = maxDutyCycle;
		m_motor = new SparkMax(CAN.kPort, id, MotorType.kBrushless);
		SparkMaxConfig config = new SparkMaxConfig();
		config.idleMode(IdleMode.kBrake);
        // 2027: REVLib removed encoder conversion factors; scaling is applied at the
        // read sites (see the gear ratio / conversion constants in Constants).
		config.absoluteEncoder.inverted(encoderInverted);
		config.closedLoop.pid(kP, kI, 0);
		config.closedLoop.feedForward.kS(kS);
		config.closedLoop.feedbackSensor(FeedbackSensor.kAbsoluteEncoder);
		config.closedLoop.positionWrappingEnabled(false);
		config.smartCurrentLimit(smartCurrentLimit);
		config.secondaryCurrentLimit(currentLimit);
		config.inverted(motorInverted);
		m_motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
		m_encoder = m_motor.getAbsoluteEncoder();
		m_controller = m_motor.getClosedLoopController();
		m_tolerance = tolerance;
		Telemetry.log("Aim Distance", 0);
	}

	public void moveToPosition(double position) {
		setSetpoint(position);
		m_controller.setSetpoint(m_setpoint, ControlType.kPosition);
	}

	public void setSetpoint(double setpointPosition) {
		if (setpointPosition < m_minAngle) {
			setpointPosition = m_minAngle;
		} else if (setpointPosition > m_maxAngle) {
			setpointPosition = m_maxAngle;
		}

		m_dutyCycle = 0;
		m_setpoint = setpointPosition;
	}

	public double getSetpoint() {
		return m_setpoint;
	}

	public boolean isSettled(double tolerance) {
		return Math.abs(getPosition() - m_setpoint) <= tolerance;
	}

	public double getPosition() {
		return m_encoder.getPosition().get();
	}

	public void runAtDutyCycle(double dutyCycle) {
		double sign = Math.signum(dutyCycle);
		dutyCycle = Math.min(m_maxDutyCycle, Math.abs(dutyCycle));
		m_dutyCycle = dutyCycle * sign;
		m_motor.setThrottle(limited() ? 0 : m_dutyCycle);
	}

	public void stop() {
		m_motor.stopMotor();
	}

	private boolean limited() {
		if (Constants.kLogging) {
			Telemetry.log(String.format("%s current draw (A)", m_name), m_motor.getOutputCurrent());
		}
		double position = getPosition();
		if (position < m_maxAngle && position > m_minAngle) {
			return false;
		}
		double distanceToMax = AngleUtility.minDifference(position, m_maxAngle);
		double distanceToMin = AngleUtility.minDifference(position, m_minAngle);
		if (distanceToMin < distanceToMax) {
			return m_dutyCycle < 0; // We overshot the minimum, no negative power
		} else {
			return m_dutyCycle > 0; // We overshot the maximum, no positive power
		} // Ensure that you cannot overshoot even more after overshooting has already
			// ocurred.
	}

	@Override
	public void periodic() {
		if (limited()) {
			stop();
		}
		if (Constants.kLogging) {
			Telemetry.log(String.format("%s/Position", m_name), getPosition());
			Telemetry.log(String.format("%s/Setpoint", m_name), m_setpoint);
			Telemetry.log(String.format("%s/Setpoint Upper Threshold", m_name), m_setpoint + m_tolerance);
			Telemetry.log(String.format("%s/Setpoint Lower Threshold", m_name), m_setpoint - m_tolerance);
		}
	}
}
