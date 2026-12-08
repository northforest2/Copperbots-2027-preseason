// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;
import org.wpilib.opmode.Utility;

import first.robot.mechanisms.Drive.DriveCommands;

@Utility
public class ExampleTeleop1 implements OpMode {
  public ExampleTeleop1(Robot robot) {
    robot.drive.setDefaultCommand(DriveCommands.joystickDrive(robot.drive, robot.exampleController::getLeftX,
        robot.exampleController::getLeftY, robot.exampleController::getRightX));
  }

  @Override
  public void periodic() {

  }

}
