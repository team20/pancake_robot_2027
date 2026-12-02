PANCAKE ROBOT 2027  (SystemCore / Raspberry Pi 5, limelightosr-2027)
=====================================================================

WHAT THIS IS
------------
The 2026 practice robot ("pancake" = frame + 4 swerve modules, nothing else),
ported to the 2027 SystemCore stack. Same drivetrain code and same CAN IDs as
the 2026 practice bot; everything that is not the drivetrain is present in the
tree but never instantiated, so no CAN device is configured except the eight
drive/steer motors and four cancoders.

Source of the 2026 code: github.com/team20/Robot2026, branch practice-bot-drive.

DRIVE CAN IDS  (Constants.java -> DriveConstants)
-------------------------------------------------
  Front Right  10 drive / 11 steer / 12 encoder
  Front Left   40 drive / 41 steer / 42 encoder
  Back Right   20 drive / 21 steer / 22 encoder
  Back Left    30 drive / 31 steer / 32 encoder

  drive gear ratio 6.75:1   steer gear ratio 150/7

HOW TO USE IT (VS Code)
-----------------------
1. Start "2027 WPILib VS Code" (or open the folder in the WPILib VS Code).
2. File > Open Folder > D:\2027\pancake_robot_2027
3. Wait for the Java language server to finish importing (bottom bar).
4. Plug the PS5 controller into the Driver Station laptop.
5. With the robot on and the DS connected to the robot's Wi-Fi:
      Ctrl+Shift+P > "WPILib: Deploy Robot Code"
   or run:  gradlew.bat deploy
   Deploy targets robot.local and 172.30.0.1 automatically (build.gradle).
6. Driver Station: select team 20, press Enable.

CONTROLLER
----------
Works with a PS5 (DualSense) or PS4 (DualShock 4) pad on port 0 - school or home,
no code change. The Driver Station reports the pad type and Robot.java picks the
matching mapping automatically; anything unrecognised falls back to PS5. The
detected pad is printed once at startup, e.g.
    [pancake] controller 0: Wireless Controller [PS4] -> PS4 mapping

  left stick    translate
  L2 / R2       rotate (analog, L2 - R2)
  OPTIONS       reset heading to zero (PS4 OPTIONS / PS5 Options button)
  field-centric = OFF (false), same as the 2026 practice bot

IF IT MISBEHAVES ON THE PANCAKE
-------------------------------
- Wheels point the wrong way / spin backward: the absolute-encoder offsets in
  Constants.DriveConstants are calibrated for the comp/practice bot. Zero them
  or re-learn them with Phoenix Tuner X if the module was rebuilt.
- Motor IDs must match the roster above. A chassis rewired differently needs
  the IDs in Constants.java changed, nothing else.

FILES THAT ARE NOT USED BY THIS BUILD
-------------------------------------
subsystems: Turret, Hood, Shooter (flywheel), Intake*, Agitator, Climber,
            Vision, USB serial / LEDs
autos:      all of them (no auto routine is bound)
commands:   everything except DriveCommands (JoystickDrive, ResetHeading,
            DrivePowerAndTime, SpinToAngle, WheelRadiusCharacterization)

They compile and can be re-enabled later by constructing them in Robot.java.

BUILD STATUS
------------
gradlew build = BUILD SUCCESSFUL (WPILib 2027 alpha-7, JDK from
C:\Users\Public\wpilib\2027_alpha7\jdk, Phoenix6 26.70.0-alpha-2, REVLib 2026,
ChoreoLib 2027 alpha).
