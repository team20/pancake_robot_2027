package frc.robot.commands;

import org.wpilib.system.Timer;
import org.wpilib.command2.Command;
import org.wpilib.command2.SequentialCommandGroup;
import frc.robot.AngleUtility;
import frc.robot.ClampedP;
import frc.robot.subsystems.PositionControlSubsystem;

public class PositionControlCommands {
	public static class SpinMotorPowerForTime extends Command {
		private double m_speed;
		private double m_time;
		private PositionControlSubsystem m_subsystem;
		private Timer m_timer = new Timer();

		public SpinMotorPowerForTime(PositionControlSubsystem subsystem, double speed, double time) {
			setName("Spin at Power for Time");
			addRequirements(subsystem);
			m_speed = speed;
			m_time = time;
			m_subsystem = subsystem;
		}

		@Override
		public void initialize() {
			m_subsystem.setMotorPower(m_speed);
			m_timer.reset();
			m_timer.start();
		}

		@Override
		public void end(boolean interrupted) {
			m_subsystem.stopMotor();
		}

		@Override
		public boolean isFinished() {
			return m_timer.hasElapsed(m_time);
		}
	}

	public static class SpinMotorPower extends Command {
		private double m_speed;
		private PositionControlSubsystem m_subsystem;

		public SpinMotorPower(PositionControlSubsystem subsystem, double speed) {
			setName("Spin at Power for Time");
			addRequirements(subsystem);
			m_speed = speed;
			m_subsystem = subsystem;
		}

		@Override
		public void initialize() {
			m_subsystem.setMotorPower(m_speed);
		}

		@Override
		public void execute() {
			// Re-send every loop: the SPARK drops its output if no command frame
			// arrives within its watchdog window, so a one-shot set in initialize()
			// only produces a ~100 ms twitch.
			m_subsystem.setMotorPower(m_speed);
		}

		@Override
		public void end(boolean interrupted) {
			m_subsystem.stopMotor();
		}

		@Override
		public boolean isFinished() {
			return false;
		}
	}

	public static class SetMotorPower extends Command {
		private double m_speed;
		private PositionControlSubsystem m_subsystem;

		public SetMotorPower(PositionControlSubsystem subsystem, double speed) {
			setName("Spin at Power for Time");
			addRequirements(subsystem);
			m_speed = speed;
			m_subsystem = subsystem;
		}

		@Override
		public void initialize() {
			m_subsystem.setMotorPower(m_speed);
		}

		@Override
		public void end(boolean interrupted) {

		}

		@Override
		public boolean isFinished() {
			return true;
		}
	}

	public static class MoveMotorToPosition extends Command {
		private double m_position;
		private PositionControlSubsystem m_subsystem;
		private boolean m_hold;
		private double m_minPower;
		private double m_maxPower;
		private double m_maxError;
		private double m_tolerance;

		// position is an absolute position, in number of rotations,
		// relative to the last time the subsytem was zeroed
		public MoveMotorToPosition(PositionControlSubsystem subsystem, double position, double minPower,
				double maxPower, double maxError, double tolerance, boolean hold) {
			addRequirements(subsystem);
			m_position = position;
			m_subsystem = subsystem;
			m_minPower = minPower;
			m_maxPower = maxPower;
			m_maxError = maxError;
			m_tolerance = tolerance;
		}

		@Override
		public void execute() {
			double error = m_subsystem.getMotorRotations() - m_position;
			m_subsystem.setMotorPower(ClampedP.clampedP(error, m_minPower, m_maxPower, m_maxError, m_tolerance));
		}

		@Override
		public void end(boolean interrupted) {
			m_subsystem.stopMotor();
		}

		@Override
		public boolean isFinished() {
			if (m_hold) {
				return false;
			}

			return Math.abs(m_position - m_subsystem.getMotorRotations()) <= m_tolerance;
		}
	}

	public static class RunToPositionHardware extends Command {
		private final PositionControlSubsystem m_subsystem;
		private final double m_tolerance;
		private final double m_position;

		public RunToPositionHardware(PositionControlSubsystem subsystem, double position, double tolerance) {
			m_subsystem = subsystem;
			m_position = position;
			m_tolerance = tolerance;
			setName(String.format("Run %s To Angle Using Motor Controller", m_subsystem.getName()));
			addRequirements(m_subsystem);
		}

		// Called every time the scheduler runs while the command is scheduled.
		@Override
		public void initialize() {
			m_subsystem.setMotorPosition(m_position);
		}

		// Called once the command ends or is interrupted.
		@Override
		public void end(boolean interrupted) {
			m_subsystem.stopMotor();
		}

		// Returns true when the command should end.
		@Override
		public boolean isFinished() {
			return AngleUtility.minDifference(m_subsystem.getMotorRotations(), m_position) < m_tolerance;
		}
	}

	public static class ResetEncoder extends Command {
		private final PositionControlSubsystem m_subsystem;
		private final double m_offset;

		public ResetEncoder(PositionControlSubsystem subsystem, double offset) {
			m_subsystem = subsystem;
			m_offset = offset;
			addRequirements(subsystem);
		}

		@Override
		public void initialize() {
			m_subsystem.resetMotorEncoderOffset(m_offset);
		}
	}

	public static Command getZeroCommand(PositionControlSubsystem subsystem, double power, double time) {
		return new SequentialCommandGroup(
				new PositionControlCommands.SpinMotorPowerForTime(subsystem, power, time),
				new PositionControlCommands.ResetEncoder(subsystem, 0));
	}
}
