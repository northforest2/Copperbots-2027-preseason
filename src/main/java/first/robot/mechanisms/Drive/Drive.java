package first.robot.mechanisms.Drive;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.CANBus;

import bline.commands.FollowPath;

import java.util.concurrent.locks.Lock;
import java.util.concurrent.locks.ReentrantLock;
import java.util.function.Consumer;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.driverstation.Alliance;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.linalg.Matrix;
// import org.wpilib.system.;;;;;;
import org.wpilib.util.Alert;
import org.wpilib.util.AlertException;

// import org.wpilib.util.Alert;
import first.robot.Constants;
import first.robot.Constants.Mode;
import first.robot.mechanisms.Drive.TunerConstants;

public class Drive implements Mechanism {
  
  private static Drive instance = null;
  static final double ODOMETRY_FREQUENCY = TunerConstants.DrivetrainConstants.Network.isNetworkFD() ? 250.0 : 100.0;
  public static final double DRIVE_BASE_RADIUS = Math.max(
      Math.max(
          Math.hypot(TunerConstants.FrontLeft.LocationX, TunerConstants.FrontLeft.LocationY),
          Math.hypot(TunerConstants.FrontRight.LocationX, TunerConstants.FrontRight.LocationY)),
      Math.max(
          Math.hypot(TunerConstants.BackLeft.LocationX, TunerConstants.BackLeft.LocationY),
          Math.hypot(TunerConstants.BackRight.LocationX, TunerConstants.BackRight.LocationY)));

  static final Lock odometryLock = new ReentrantLock();
  private final GyroIO gyroIO;
  private final GyroIOInputsAutoLogged gyroInputs = new GyroIOInputsAutoLogged();
  private final Module[] modules = new Module[4]; // FL, FR, BL, BR
  private final Alert gyroDisconnectedAlert = new Alert("Gyro Disconect",
      "Disconnected gyro, using kinematics as fallback.", Alert.Level.MEDIUM);

  private final SwerveDriveKinematics kinematics = new SwerveDriveKinematics(getModuleTranslations());
  private Rotation2d rawGyroRotation = Rotation2d.ZERO;
  private final SwerveModulePosition[] lastModulePositions = new SwerveModulePosition[] {
      new SwerveModulePosition(),
      new SwerveModulePosition(),
      new SwerveModulePosition(),
      new SwerveModulePosition()
  };
  private final SwerveDrivePoseEstimator poseEstimator = new SwerveDrivePoseEstimator(kinematics, rawGyroRotation,
      lastModulePositions, Pose2d.ZERO);

      // MARK:- getInstance
  public static Drive getInstance() {
    if (instance == null) {
      switch (Constants.currentMode) {
        case REAL:
          instance = new Drive(
              new GyroIOPigeon2(),
              new ModuleIOTalonFX(TunerConstants.FrontLeft),
              new ModuleIOTalonFX(TunerConstants.FrontRight),
              new ModuleIOTalonFX(TunerConstants.BackLeft),
              new ModuleIOTalonFX(TunerConstants.BackRight));
          break;
        default:// Replayed robot, disable IO implementations
          instance = new Drive(
              new GyroIO() {
              },
              new ModuleIO() {
              },
              new ModuleIO() {
              },
              new ModuleIO() {
              },
              new ModuleIO() {
              });
          break;
      }
    }
    return instance;
  }

  private Drive(
      GyroIO gyroIO,
      ModuleIO flModuleIO,
      ModuleIO frModuleIO,
      ModuleIO blModuleIO,
      ModuleIO brModuleIO) {
    this.gyroIO = gyroIO;
    modules[0] = new Module(flModuleIO, 0, TunerConstants.FrontLeft);
    modules[1] = new Module(frModuleIO, 1, TunerConstants.FrontRight);
    modules[2] = new Module(blModuleIO, 2, TunerConstants.BackLeft);
    modules[3] = new Module(brModuleIO, 3, TunerConstants.BackRight);

    // // Usage reporting for swerve template
    // HAL.report(tResourceType.kResourceType_RobotDrive, tInstances.kRobotDriveSwerve_AdvantageKit);

    // Start odometry thread
    PhoenixOdometryThread.getInstance().start();

    // // Configure AutoBuilder for PathPlanner
    // AutoBuilder.configure(
    // this::getPose,
    // this::resetOdometry,
    // this::getChassisSpeeds,
    // this::runVelocity,
    // new PPHolonomicDriveController(
    // new PIDConstants(5.0, 0.0, 0.0), new PIDConstants(5.0, 0.0, 0.0)),
    // PP_CONFIG,
    // () -> DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red,
    // this);
    // Pathfinding.setPathfinder(new LocalADStarAK());
    // PathPlannerLogging.setLogActivePathCallback(
    // (activePath) -> {
    // Logger.recordOutput("Odometry/Trajectory", activePath.toArray(new
    // Pose2d[0]));
    // });
    // PathPlannerLogging.setLogTargetPoseCallback(
    // (targetPose) -> {
    // Logger.recordOutput("Odometry/TrajectorySetpoint", targetPose);
    // });

    buildBline();

    // Configure SysId
    sysId = new SysIdRoutine(
        new SysIdRoutine.Config(
            null, null, null, (state) -> Logger.recordOutput("Drive/SysIdState", state.toString())),
        new SysIdRoutine.Mechanism((voltage) -> runCharacterization(voltage.in(Volts)), null, this));
  }

  // MARK:- BLine

  private void buildBline() {
    // configure BLine
    // BLine:
    // 1. Set global constraints (once, at robot init)
    // Path.DefaultGlobalConstraints = new
    // Path.DefaultGlobalConstraints(kNumConfigAttempts, kNumConfigAttempts,
    // kNumConfigAttempts, m_lastSimTime, kSimLoopPeriod, m_drivetrainId,
    // kNumConfigAttempts);

    // 2. Create a FollowPath builder
    // importent!:
    // https://www.chiefdelphi.com/t/introducing-bline-a-new-rapid-polyline-autonomous-path-planning-suite/509778/89
    // how to mirrior
    pathBuilder = new FollowPath.Builder(
        this,
        this::getPose,
        this::getChassisSpeeds,
        (speeds) -> this.runVelocity(speeds),
        new PIDController(BLine_Constants.tkP, BLine_Constants.tkI, BLine_Constants.tkD),
        new PIDController(BLine_Constants.rkP, BLine_Constants.rkI, BLine_Constants.rkD),
        new PIDController(BLine_Constants.CTkP, BLine_Constants.CTkI, BLine_Constants.CTkD))
        .withDefaultShouldFlip();

    FollowPath.setPoseLoggingConsumer(pair -> {
      Logger.recordOutput(pair.getFirst(), pair.getSecond());
    });

    FollowPath.setTranslationListLoggingConsumer(pair -> {
      Logger.recordOutput(pair.getFirst(), pair.getSecond());
    });
  }



  /**
   * Call this every cycle from Robot.robotPeriodic() before
   * Scheduler.getDefault().run().
   */
  public void periodic() {
    odometryLock.lock();
    try {
      gyroIO.updateInputs(gyroInputs);
      Logger.processInputs("Drive/Gyro", gyroInputs);
      for (var module : modules) {
        module.periodic();
      }
    } finally {
      odometryLock.unlock();
    }

    // Stop moving when disabled
    if (DriverStationBackend.isDisabled()) {
      for (var module : modules) {
        module.stop();
      }
      Logger.recordOutput("SwerveStates/Setpoints", new SwerveModuleVelocity[] {});
      Logger.recordOutput("SwerveStates/SetpointsOptimized", new SwerveModuleVelocity[] {});
    }

    // Update odometry
    double[] sampleTimestamps = modules[0].getOdometryTimestamps();
    int sampleCount = sampleTimestamps.length;
    for (int i = 0; i < sampleCount; i++) {
      SwerveModulePosition[] modulePositions = new SwerveModulePosition[4];
      SwerveModulePosition[] moduleDeltas = new SwerveModulePosition[4];
      for (int moduleIndex = 0; moduleIndex < 4; moduleIndex++) {
        modulePositions[moduleIndex] = modules[moduleIndex].getOdometryPositions()[i];
        moduleDeltas[moduleIndex] = new SwerveModulePosition(
            modulePositions[moduleIndex].distance
                - lastModulePositions[moduleIndex].distance,
            modulePositions[moduleIndex].angle);
        lastModulePositions[moduleIndex] = modulePositions[moduleIndex];
      }

      if (gyroInputs.connected) {
        rawGyroRotation = gyroInputs.odometryYawPositions[i];
      } else {
        Twist2d twist = kinematics.toTwist2d(moduleDeltas);
        rawGyroRotation = rawGyroRotation.plus(new Rotation2d(twist.dtheta));
      }

      poseEstimator.updateWithTime(sampleTimestamps[i], rawGyroRotation, modulePositions);
    }

    gyroDisconnectedAlert.set(!gyroInputs.connected && Constants.currentMode != Mode.SIM);
  }

  public void runVelocity(ChassisVelocities speeds) {
    ChassisVelocities discreteSpeeds = speeds.discretize(0.02);
    SwerveModuleVelocity[] setpointStates = SwerveDriveKinematics.desaturateWheelVelocities(
        kinematics.toSwerveModuleVelocities(discreteSpeeds), TunerConstants.kSpeedAt12Volts);


    Logger.recordOutput("SwerveStates/Setpoints", setpointStates);
    Logger.recordOutput("SwerveChassisSpeeds/Setpoints", discreteSpeeds);

    for (int i = 0; i < 4; i++) {
      modules[i].runSetpoint(setpointStates[i]);
    }

    Logger.recordOutput("SwerveStates/SetpointsOptimized", setpointStates);
  }

  public void runCharacterization(double output) {
    for (int i = 0; i < 4; i++) {
      modules[i].runCharacterization(output);
    }
  }

  public void stop() {
    runVelocity(new ChassisVelocities());
  }

  public void stopWithX() {
    Rotation2d[] headings = new Rotation2d[4];
    for (int i = 0; i < 4; i++) {
      headings[i] = getModuleTranslations()[i].getAngle().get(); // TODO this was angry, because the getangle was
                                                                 // optinal
    }
    kinematics.resetHeadings(headings);
    stop();
  }

  /** Commands v3 factory: locks wheels in an X formation once and exits. */
  public Command stopWithXCommand() {
    return this.run(coroutine -> {
      stopWithX();
      coroutine.yield();
    }).named("Drive.StopWithX");
  }

  /**
   * Commands v3 factory: zeros the field-centric heading without requiring Drive.
   */
  public Command zeroGyroCommand() {
    return Command.noRequirements(
        coroutine -> setPose(
            new Pose2d(
                getPose().getTranslation(),
                MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED
                    ? Rotation2d.PI
                    : Rotation2d.ZERO)))
        .named("Drive.ZeroGyro");
  }

  @AutoLogOutput(key = "SwerveStates/Measured")
  private SwerveModuleVelocity[] getModuleStates() {
    SwerveModuleVelocity[] states = new SwerveModuleVelocity[4];
    for (int i = 0; i < 4; i++) {
      states[i] = modules[i].getState();
    }
    return states;
  }

  private SwerveModulePosition[] getModulePositions() {
    SwerveModulePosition[] states = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      states[i] = modules[i].getPosition();
    }
    return states;
  }

  @AutoLogOutput(key = "SwerveChassisSpeeds/Measured")
  public ChassisVelocities getChassisSpeeds() {
    return kinematics.toChassisVelocities(getModuleStates());
  }

  public double[] getWheelRadiusCharacterizationPositions() {
    double[] values = new double[4];
    for (int i = 0; i < 4; i++) {
      values[i] = modules[i].getWheelRadiusCharacterizationPosition();
    }
    return values;
  }

  public double getFFCharacterizationVelocity() {
    double output = 0.0;
    for (int i = 0; i < 4; i++) {
      output += modules[i].getFFCharacterizationVelocity() / 4.0;
    }
    return output;
  }

  @AutoLogOutput(key = "Odometry/Robot")
  public Pose2d getPose() {
    return poseEstimator.getEstimatedPosition();
  }

  public Rotation2d getRotation() {
    return getPose().getRotation();
  }

  public void setPose(Pose2d pose) {
    poseEstimator.resetPosition(rawGyroRotation, getModulePositions(), pose);
  }

  public void addVisionMeasurement(
      Pose2d visionRobotPoseMeters,
      double timestampSeconds,
      Matrix<org.wpilib.math.numbers.N3, org.wpilib.math.numbers.N1> visionMeasurementStdDevs) {
    poseEstimator.addVisionMeasurement(
        visionRobotPoseMeters, timestampSeconds, visionMeasurementStdDevs);
  }

  public double getMaxLinearSpeedMetersPerSec() {
    return TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
  }

  public double getMaxAngularSpeedRadPerSec() {
    return getMaxLinearSpeedMetersPerSec() / DRIVE_BASE_RADIUS;
  }

  public static Translation2d[] getModuleTranslations() {
    return new Translation2d[] {
        new Translation2d(TunerConstants.FrontLeft.LocationX, TunerConstants.FrontLeft.LocationY),
        new Translation2d(TunerConstants.FrontRight.LocationX, TunerConstants.FrontRight.LocationY),
        new Translation2d(TunerConstants.BackLeft.LocationX, TunerConstants.BackLeft.LocationY),
        new Translation2d(TunerConstants.BackRight.LocationX, TunerConstants.BackRight.LocationY)
    };
  }
}