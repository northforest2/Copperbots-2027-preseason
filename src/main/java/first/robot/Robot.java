// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedOpModeRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandDualShock4Controller;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.command3.button.CommandNiDsPS4Controller;
import org.wpilib.tunable.Tunable;

import first.robot.constants.DriverConstants;
import first.robot.mechanisms.Drive.Drive;

public class Robot extends LoggedOpModeRobot {
  public final Drive drive = Drive.getInstance();

  final CommandDualShock4Controller exampleController = new CommandDualShock4Controller(
      DriverConstants.DRIVER_CONTROLLER_PORT);

  public Robot() {
    Logger.recordMetadata("ProjectName", "MyProject"); // Set a metadata value

    if (isReal()) {
      Logger.addDataReceiver(new WPILOGWriter()); // Log to a USB stick ("/U/logs")
      Logger.addDataReceiver(new NT4Publisher()); // Publish data to NetworkTables
    } else {
      setUseTiming(false); // Run as fast as possible
      String logPath = LogFileUtil.findReplayLog(); // Pull the replay log from AdvantageScope (or prompt the user)
      Logger.setReplaySource(new WPILOGReader(logPath)); // Read replay log
      Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim"))); // Save outputs to a new log
    }

    Logger.start(); // Start logging! No more data receivers, replay sources, or metadata values may
                    // be added.
  }

  @Override
  public void robotPeriodic() {
    mechanisimPereodics();
    Scheduler.getDefault().run();
  }

  public void mechanisimPereodics() {
    drive.periodic();
  }
}
