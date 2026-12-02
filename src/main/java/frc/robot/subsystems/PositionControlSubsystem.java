package frc.robot.subsystems;

import frc.robot.util.CAN;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkLowLevel.ControlType;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;

import org.wpilib.telemetry.Telemetry;
import org.wpilib.command2.SubsystemBase;

public class PositionControlSubsystem extends SubsystemBase {
	private final SparkBase m_motor;
	private final double m_maxPower;

	public PositionControlSubsystem(int port, boolean sparkMax, double maxPower) {
		m_maxPower = maxPower;
		if (sparkMax) {
			m_motor = new SparkMax(CAN.kPort, port, MotorType.kBrushless);

		} else {
			m_motor = new SparkFlex(CAN.kPort, port, MotorType.kBrushless);

		}
	}

	public void setMotorPosition(double position) {
		m_motor.getClosedLoopController().setSetpoint(position, ControlType.kPosition);
	}

	public void setMotorPower(double power) {
		// Clamp power between (-m_maxPower, m_maxPower)
		if (Math.abs(power) > m_maxPower) {
			power = Math.signum(power) * m_maxPower;
		}
		m_motor.setThrottle(power);
	}

	public double getMotorRotations() {
		return m_motor.getEncoder().getPosition().get();
	}

	public void stopMotor() {
		m_motor.stopMotor();
	}

	public void resetMotorEncoder() {
		m_motor.getEncoder().setPosition(0);
	}

	public void resetMotorEncoderOffset(double offset) {
		m_motor.getEncoder().setPosition(offset);
	}

	public void configureMotor(SparkMaxConfig config) {
		com.revrobotics.REVLibError err = m_motor.configure(config, ResetMode.kResetSafeParameters,
				PersistMode.kPersistParameters);
		System.out.println("SPARKDBG id=" + m_motor.getDeviceId()
				+ " configure=" + err
				+ " fw=" + m_motor.getFirmwareString()
				+ " type=" + m_motor.getMotorType()
				+ " lastErr=" + m_motor.getLastError());
	}

	public SparkBase getMotor() {
		return m_motor;
	}

	@Override
	public void periodic() {
		Telemetry.log(getClass().getName() + "/Motor Position", getMotorRotations());
		Telemetry.log(getClass().getName() + "/Motor Speed", m_motor.getThrottle());
		Telemetry.log(
				getClass().getName() + "/Error",
				m_motor.getEncoder().getPosition().get() - m_motor.getClosedLoopController().getSetpoint().get());
	}
}
