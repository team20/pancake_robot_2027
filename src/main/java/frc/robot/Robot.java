// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.button.CommandNiDsPS4Controller;
import org.wpilib.command2.button.CommandNiDsPS5Controller;
import org.wpilib.command2.button.Trigger;
import org.wpilib.driverstation.Gamepad;
import org.wpilib.driverstation.GenericHID;
import org.wpilib.framework.TimedRobot;

import frc.robot.commands.DriveCommands;
import frc.robot.subsystems.Drive;

/**
 * PANCAKE ROBOT 2027 - drive-only build for the SystemCore (Raspberry Pi 5,
 * limelightosr-2027) stack.
 *
 * Ported from team20/Robot2026 branch practice-bot-drive (the 2026 practice
 * "pancake" chassis: frame + four swerve modules, nothing else).
 *
 * Only {@link Drive} is constructed here. Every other subsystem class in this
 * tree (turret, hood, shooter/flywheel, intake arm/wheels/extra arm, agitator,
 * climber, vision, USB serial LEDs) is left in place so the drivetrain keeps
 * compiling against the same commands and constants, but NONE of them is ever
 * instantiated - so Phoenix never tries to configure CAN devices that are not
 * on the pancake chassis and there are no bus timeouts.
 *
 * CONTROLLER: either pad works on the same port. The gamepad type reported by
 * the Driver Station picks the mapping - PS4 (DualShock 4) at home, PS5
 * (DualSense) at school - and everything else falls back to the PS5 mapping,
 * which is what the bench robot was validated with.
 *
 * CAN IDs come straight from Constants.DriveConstants and match the 2026
 * practice bot: FR 10/11/12, FL 40/41/42, BR 20/21/22, BL 30/31/32.
 */
public class Robot extends TimedRobot {
	private static final int kPadPort = Constants.ControllerConstants.kDriverControllerPort;

	private final CommandScheduler m_scheduler = CommandScheduler.getInstance();

	// Pad detection has to run before either wrapper is built, so the wrappers
	// are created in the field order below (m_probe -> m_isPS4 -> wrapper).
	private final Gamepad m_probe = new Gamepad(kPadPort);
	private final boolean m_isPS4 = m_probe.getGamepadType() == GenericHID.HIDType.PS4;
	private final CommandNiDsPS5Controller m_ps5 = m_isPS4 ? null : new CommandNiDsPS5Controller(kPadPort);
	private final CommandNiDsPS4Controller m_ps4 = m_isPS4 ? new CommandNiDsPS4Controller(kPadPort) : null;

	{ // Subsystems: drive train only.
		new Drive();
	}

	public Robot() {
		System.out.println("[pancake] controller " + kPadPort + ": " + m_probe.getName()
				+ " [" + m_probe.getGamepadType() + "] -> " + (m_isPS4 ? "PS4 mapping" : "PS5 mapping"));

		// Same teleop mapping the practice bot used in 2026.
		Drive.getDrive().setDefaultCommand(
				new DriveCommands.JoystickDrive(
						this::leftY,
						this::leftX,
						this::rotate,
						() -> false)); // field-centric off, same as the 2026 practice bot

		// OPTIONS/START button zeroes the heading (works on both pads).
		options().debounce(0.1).onTrue(new DriveCommands.ResetHeading());
	}

	// --- controller accessors: identical API on both wrappers ---

	private double leftY() {
		return m_isPS4 ? m_ps4.getLeftY() : m_ps5.getLeftY();
	}

	private double leftX() {
		return m_isPS4 ? m_ps4.getLeftX() : m_ps5.getLeftX();
	}

	private double rotate() {
		return m_isPS4
				? m_ps4.getL2Axis() - m_ps4.getR2Axis()
				: m_ps5.getL2Axis() - m_ps5.getR2Axis();
	}

	private Trigger options() {
		return m_isPS4 ? m_ps4.options() : m_ps5.options();
	}

	private void initSubsystems() {
		Drive.resetHeading();
	}

	@Override
	public void robotPeriodic() {
		m_scheduler.run();
	}

	@Override
	public void autonomousInit() {
		initSubsystems();
		m_scheduler.cancelAll();
	}

	@Override
	public void teleopInit() {
		initSubsystems();
		m_scheduler.cancelAll();
	}

	@Override
	public void disabledInit() {
		Drive.stop();
	}
}
