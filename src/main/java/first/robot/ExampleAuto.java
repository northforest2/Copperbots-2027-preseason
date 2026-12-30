// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.OpMode;

import first.robot.mechanisms.Autos;

@Autonomous
public class ExampleAuto implements OpMode {
  private Command autoCommand = null;

  public ExampleAuto(Robot robot) {
    // robot.exampleMechanism.exampleCondition.whileTrue(robot.exampleMechanism.exampleCommand());

    // robot.drive.commandFromPath(robot.drive.pathFromString(null));
  }

  @Override
  public void start() {
    // Runs once immediately when Autonomous is enabled
    autoCommand = Autos.getAuto();
    Scheduler.getDefault().schedule(autoCommand);
  }

  // // unnecessary because the opmode will cancel all commands it created when it exits
  // @Override
  // public void end() {
  //   // Cancels the sequence if the OpMode closes or disables early
  //   Scheduler.getDefault().cancel(autoCommand);
  // }
}
