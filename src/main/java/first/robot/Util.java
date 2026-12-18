// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Utility;

import first.robot.mechanisms.Drive.DriveCommands;

@Utility
public class Util implements OpMode {
  public Util(Robot robot) {
    robot.drive.setDefaultCommand(DriveCommands.myDrive(robot.drive, robot.driveController));
    robot.driveController.triangle().onTrue(robot.drive.deferredCommandToPose(new Pose2d(13.6, 2.75, Rotation2d.ZERO)));
  }

  @Override
  public void periodic() {

  }

}
