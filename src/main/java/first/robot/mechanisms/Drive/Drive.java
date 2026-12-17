package first.robot.mechanisms.Drive;

import static org.wpilib.units.Units.*;

import com.pathplanner.lib.config.RobotConfig;
// import org.wpilib.hal.FRCNetComm.tInstances;
// import org.wpilib.hal.FRCNetComm.tResourceType;
// import org.wpilib.hal.HAL;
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
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
// import org.wpilib.math.system.plant.DCMotor;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;
import org.wpilib.driverstation.RobotState;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;

import first.robot.Constants;
// import first.robot.RobotContainer;
import first.robot.Constants.FIELD_CONSTANTS;
import first.robot.Constants.Mode;
import first.robot.mechanisms.Drive.TunerConstants;
import bline.commands.FollowPath;
import bline.following.DriveType;
import bline.path.Path;
import bline.path.Path.PathConstraints;
import first.robot.util.AllianceFlipUtil;
// import first.robot.util.GeneralUtils;
// import first.robot.util.driveUtils.MathedClimbUtils;

import java.util.concurrent.locks.Lock;
import java.util.concurrent.locks.ReentrantLock;
import java.util.function.Consumer;

// import org.ironmaple.simulation.SimulatedArena;
// import org.ironmaple.simulation.drivesims.COTS;
// import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;
// import org.ironmaple.simulation.drivesims.configs.DriveTrainSimulationConfig;
// import org.ironmaple.simulation.drivesims.configs.SwerveModuleSimulationConfig;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class Drive implements Mechanism {
  private static Drive instance = null;

  static final double ODOMETRY_FREQUENCY = TunerConstants.kCANBus.isNetworkFD() ? 250.0 : 100.0;
  public static final double DRIVE_BASE_RADIUS = Math.max(
      Math.max(
          Math.hypot(TunerConstants.FrontLeft.LocationX, TunerConstants.FrontLeft.LocationY),
          Math.hypot(TunerConstants.FrontRight.LocationX, TunerConstants.FrontRight.LocationY)),
      Math.max(
          Math.hypot(TunerConstants.BackLeft.LocationX, TunerConstants.BackLeft.LocationY),
          Math.hypot(TunerConstants.BackRight.LocationX, TunerConstants.BackRight.LocationY)));

  // private static final double ROBOT_MASS_KG =
  // Constants.ROBOT_PROPERTIES.getROBOT_CONFIG().massKG;
  // private static final double WHEEL_COF =
  // Constants.ROBOT_PROPERTIES.getROBOT_CONFIG().moduleConfig.wheelCOF;
  // @SuppressWarnings("unused")
  // private static final RobotConfig PP_CONFIG =
  // Constants.ROBOT_PROPERTIES.getROBOT_CONFIG();

  // public static SwerveDriveSimulation driveSimulation = null;
  // private final Field2d field = new Field2d();
  // private static DriveTrainSimulationConfig mapleSimConfig = null;

  // public static DriveTrainSimulationConfig getMapleSimConfig() {
  // if (mapleSimConfig != null) {
  // return mapleSimConfig;
  // }

  // return mapleSimConfig = DriveTrainSimulationConfig.Default()
  // .withRobotMass(Kilograms.of(ROBOT_MASS_KG))
  // .withCustomModuleTranslations(getModuleTranslations())
  // .withGyro(COTS.ofPigeon2())
  // .withSwerveModule(new SwerveModuleSimulationConfig(
  // DCMotor.getKrakenX60(1),
  // DCMotor.getFalcon500(1),
  // TunerConstants.FrontLeft.DriveMotorGearRatio,
  // TunerConstants.FrontLeft.SteerMotorGearRatio,
  // Volts.of(TunerConstants.FrontLeft.DriveFrictionVoltage),
  // Volts.of(TunerConstants.FrontLeft.SteerFrictionVoltage),
  // Inches.of(2),
  // KilogramSquareMeters.of(0.05),
  // WHEEL_COF));
  // }

  static final Lock odometryLock = new ReentrantLock();
  private final GyroIO gyroIO;
  private final GyroIOInputsAutoLogged gyroInputs = new GyroIOInputsAutoLogged();
  private final Module[] modules = new Module[4]; // FL, FR, BL, BR
  public FollowPath.Builder pathBuilder;
  private final Alert gyroDisconnectedAlert = new Alert("gyroDisconnect",
      "Disconnected gyro, using kinematics as fallback.",
      Level.MEDIUM);

  private final SwerveDriveKinematics kinematics = new SwerveDriveKinematics(getModuleTranslations());
  private Rotation2d rawGyroRotation = Rotation2d.ZERO;
  private final SwerveModulePosition[] lastModulePositions = new SwerveModulePosition[] {
      new SwerveModulePosition(),
      new SwerveModulePosition(),
      new SwerveModulePosition(),
      new SwerveModulePosition()
  };
  private final SwerveDrivePoseEstimator poseEstimator = new SwerveDrivePoseEstimator(
      kinematics, rawGyroRotation, lastModulePositions, Pose2d.ZERO);

  private Consumer<Pose2d> resetSimulationPoseCallBack = new Consumer<Pose2d>() {
    public void accept(Pose2d t) {
    };
  };

  // MARK: getInstance
  public static Drive getInstance() {
    if (instance == null) {
      switch (Constants.currentMode) {
        case REAL:
          instance = new Drive(
              new GyroIOPigeon2(),
              new ModuleIOTalonFX(TunerConstants.FrontLeft),
              new ModuleIOTalonFX(TunerConstants.FrontRight),
              new ModuleIOTalonFX(TunerConstants.BackLeft),
              new ModuleIOTalonFX(TunerConstants.BackRight),
              (robotPose) -> {
              });
          break;
        // case SIM:
        // driveSimulation = new SwerveDriveSimulation(
        // Drive.getMapleSimConfig(),
        // new Pose2d(2, 2, Rotation2d.ZERO));
        // SimulatedArena.getInstance().addDriveTrainSimulation(driveSimulation);
        // instance = new Drive(
        // new GyroIOSim(driveSimulation.getGyroSimulation()),
        // new ModuleIOSim(driveSimulation.getModules()[0]),
        // new ModuleIOSim(driveSimulation.getModules()[1]),
        // new ModuleIOSim(driveSimulation.getModules()[2]),
        // new ModuleIOSim(driveSimulation.getModules()[3]),
        // driveSimulation::setSimulationWorldPose);
        // break;
        default:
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
              },
              (robotPose) -> {
              });
          break;
      }
    }
    return instance;
  }

  // MARK: Drive()
  private Drive(
      GyroIO gyroIO,
      ModuleIO flModuleIO,
      ModuleIO frModuleIO,
      ModuleIO blModuleIO,
      ModuleIO brModuleIO,
      Consumer<Pose2d> resetSimulationPoseCallBack) {
    this.gyroIO = gyroIO;
    this.resetSimulationPoseCallBack = resetSimulationPoseCallBack;
    modules[0] = new Module(flModuleIO, 0, TunerConstants.FrontLeft);
    modules[1] = new Module(frModuleIO, 1, TunerConstants.FrontRight);
    modules[2] = new Module(blModuleIO, 2, TunerConstants.BackLeft);
    modules[3] = new Module(brModuleIO, 3, TunerConstants.BackRight);

    PhoenixOdometryThread.getInstance().start();
    buildBLine();

    // Register periodic loop explicitly in Commands v3
    Scheduler.getDefault().addPeriodic(this::periodic);
  }

  // MARK: Periodic
  public void periodic() {
    odometryLock.lock();
    gyroIO.updateInputs(gyroInputs);
    Logger.recordOutput("auto flip",
        AllianceFlipUtil.applyY(getPose().getY()) > AllianceFlipUtil.applyY(FIELD_CONSTANTS.CENTER_OF_HUB.getY())); // TODO
                                                                                                                    // what
                                                                                                                    // for
                                                                                                                    // and
                                                                                                                    // why
                                                                                                                    // continues/periodicly?
    for (var module : modules) {
      module.periodic();
    }
    odometryLock.unlock();

    if (RobotState.isDisabled()) {
      for (var module : modules) {
        module.stop();
      }
      Logger.recordOutput("SwerveStates/SetPoints", new SwerveModuleVelocity[] {});
      Logger.recordOutput("SwerveStates/SetPointsOptimized", new SwerveModuleVelocity[] {});
    }

    // what is this?
    // logging of optimization
    double[] sampleTimestamps = modules[0].getOdometryTimestamps();
    int sampleCount = sampleTimestamps.length;
    for (int i = 0; i < sampleCount; i++) {
      SwerveModulePosition[] modulePositions = new SwerveModulePosition[4];
      SwerveModulePosition[] moduleDeltas = new SwerveModulePosition[4];
      for (int moduleIndex = 0; moduleIndex < 4; moduleIndex++) {
        modulePositions[moduleIndex] = modules[moduleIndex].getOdometryPositions()[i];
        moduleDeltas[moduleIndex] = new SwerveModulePosition(
            modulePositions[moduleIndex].distance - lastModulePositions[moduleIndex].distance,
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
    return;
  }

  // MARK:- BLine & V3 Command Factories

  private void buildBLine() {
    // TODO may need this try thing
    // try {
      // Put the method or code causing the requireNonNull error here
      pathBuilder = new FollowPath.Builder(DriveType.SWERVE, this, this::getPose, this::resetOdometry,
          this::getChassisSpeeds,
          this::runVelocity,
          new PIDController(BLine_Constants.tkP, BLine_Constants.tkI, BLine_Constants.tkD),
          new PIDController(BLine_Constants.rkP, BLine_Constants.rkI, BLine_Constants.rkD),
          new PIDController(BLine_Constants.CTkP, BLine_Constants.CTkI, BLine_Constants.CTkD)).withDefaultShouldFlip();
    // } catch (NullPointerException e) {
    //   // Program ignores the error and keeps running
    //   System.out.println("Skipping for now: object not ready yet.");
    // }
    // this,
    // this::getPose,
    // this::getChassisSpeeds,
    // this::runVelocity,
    // new PIDController(BLine_Constants.tkP, BLine_Constants.tkI,
    // BLine_Constants.tkD),
    // new PIDController(BLine_Constants.rkP, BLine_Constants.rkI,
    // BLine_Constants.rkD),
    // new PIDController(BLine_Constants.CTkP, BLine_Constants.CTkI,
    // BLine_Constants.CTkD))
    // .withDefaultShouldFlip();

    FollowPath.setPoseLoggingConsumer(pair -> Logger.recordOutput(pair.getFirst(), pair.getSecond()));
    FollowPath.setTranslationListLoggingConsumer(pair -> Logger.recordOutput(pair.getFirst(), pair.getSecond()));
  }

  public Command commandFromPath(Path path) {
    return pathBuilder.build(path);
  }

  public Path changeConstrains(Path path, PathConstraints constraints) {
    path.setPathConstraints(constraints);
    return path;
  }

  /**
   * V3 replacement for DeferredCommand: builds the path lazily when scheduled and
   * awaits it.
   */
  public Command deferredCommandToPose(Pose2d pose) {
    return run(coroutine -> {
      coroutine.await(commandFromPath(pathFromPose(pose)));
    }).named("Drive.DeferredToPose");
  }

  public Path pathFromString(String name) {
    return new Path(name);
  }

  public Path pathFromPose(Pose2d pose) {
    return new Path(new Path.Waypoint(pose));
  }

  // public Command autoPathFromString(String name) {
  // Logger.recordOutput("Autos/flip logic",
  // AllianceFlipUtil.applyY(getPose().getY()) >
  // AllianceFlipUtil.applyY(FIELD_CONSTANTS.CENTER_OF_HUB.getY()));
  // Logger.recordOutput("Autos/robot Y",
  // AllianceFlipUtil.applyY(getPose().getY()));
  // Logger.recordOutput("Autos/hub Y",
  // AllianceFlipUtil.applyY(FIELD_CONSTANTS.CENTER_OF_HUB.getY()));
  // return pathFromStringFlippable(name,
  // Boolean.TRUE.equals(RobotContainer.autoFlipper.getSelected()));
  // }

  public Command pathFromStringFlippable(String name, boolean mirror) {
    Path path = new Path(name);
    path.setMirrored(mirror);
    return commandFromPath(path);
  }

  // public Path autoMirrorPath(Path path) {
  // if (Boolean.TRUE.equals(RobotContainer.autoFlipper.getSelected())) {
  // path.mirror();
  // }
  // return path;
  // }

  public Command pathFlippable(Path path, boolean mirror) {
    path.setMirrored(mirror);
    return commandFromPath(path);
  }

  public Path setHighTolerance(Pose2d pose) {
    Path path = new Path(new Path.Waypoint(pose));
    path.setPathConstraints(
        new PathConstraints()
            .setEndRotationToleranceDeg(BLine_Constants.highTolerenceRot)
            .setEndTranslationToleranceMeters(BLine_Constants.highTolerenceTranlation));
    return path;
  }

  public Path pathFromPoseWithConstraints(Pose2d target, PathConstraints constraints) {
    Path path = new Path(new Path.Waypoint(target));
    path.setPathConstraints(constraints);
    return path;
  }

  /** V3 one-shot command (no coroutine.yield() -> runs once and finishes). */
  public Command resetHerding() {
    return run(coroutine -> resetOdometry(new Pose2d(getPose().getTranslation(), Rotation2d.ZERO)))
        .named("Drive.ResetHerding");
  }

  /**
   * V3 replacement for runEnd: runs velocity repeatedly until
   * canceled/interrupted, then stops.
   */
  // public Command cRunVelocity(ChassisVelocities speeds) {
  // return runRepeatedly(() -> runVelocity(speeds))
  // .whenCanceled(this::stop)
  // .named("Drive.RunVelocity");
  // }

  // MARK:- Drive Control

  public void runVelocity(ChassisVelocities speeds) {
    ChassisVelocities discreteSpeeds = speeds.discretize(0.02);
    SwerveModuleVelocity[] setpointStates = SwerveDriveKinematics.desaturateWheelVelocities(
        kinematics.toSwerveModuleVelocities(discreteSpeeds), TunerConstants.kSpeedAt12Volts);

    Logger.recordOutput("SwerveStates/SetPoints", setpointStates);
    Logger.recordOutput("SwerveChassisSpeeds/SetPoints", discreteSpeeds);

    for (int i = 0; i < 4; i++) {
      modules[i].runSetpoint(setpointStates[i]);
    }

    Logger.recordOutput("SwerveStates/SetPointsOptimized", setpointStates);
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
      headings[i] = getModuleTranslations()[i].getAngle().get();
    }
    kinematics.resetHeadings(headings);
    stop();
  }

  /** V3 Quasistatic characterization (replaces V2 SysIdRoutine). */
  public Command sysIdQuasistatic(double rampRateVoltsPerSec, boolean forward) {
    return run(coroutine -> {
      double sign = forward ? 1.0 : -1.0;
      double elapsed = 0.0;
      try {
        while (elapsed < 1.0) {
          runCharacterization(0.0);
          Logger.recordOutput("Drive/SysIdState", forward ? "quasistatic-forward" : "quasistatic-reverse");
          elapsed += 0.02;
          coroutine.yield();
        }
        double testTime = 0.0;
        while (true) {
          runCharacterization(sign * rampRateVoltsPerSec * testTime);
          testTime += 0.02;
          coroutine.yield();
        }
      } finally {
        runCharacterization(0.0);
        Logger.recordOutput("Drive/SysIdState", "none");
      }
    }).named(forward ? "Drive.SysIdQuasistaticForward" : "Drive.SysIdQuasistaticReverse");
  }

  /** V3 Dynamic characterization (replaces V2 SysIdRoutine). */
  public Command sysIdDynamic(double stepVolts, boolean forward) {
    return run(coroutine -> {
      double sign = forward ? 1.0 : -1.0;
      double elapsed = 0.0;
      try {
        while (elapsed < 1.0) {
          runCharacterization(0.0);
          Logger.recordOutput("Drive/SysIdState", forward ? "dynamic-forward" : "dynamic-reverse");
          elapsed += 0.02;
          coroutine.yield();
        }
        while (true) {
          runCharacterization(sign * stepVolts);
          coroutine.yield();
        }
      } finally {
        runCharacterization(0.0);
        Logger.recordOutput("Drive/SysIdState", "none");
      }
    }).named(forward ? "Drive.SysIdDynamicForward" : "Drive.SysIdDynamicReverse");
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

  public void resetOdometry(Pose2d pose) {
    poseEstimator.resetPosition(rawGyroRotation, getModulePositions(), pose);
  }

  public Command commandResetOdometry(Pose2d pose) {
    return run(coroutine -> poseEstimator.resetPosition(rawGyroRotation, getModulePositions(), pose))
        .named("Drive.ResetOdometry");
  }

  /**
   * used for updating the poseEstimator in the drivetrain with the vision
   * mesurments
   */
  public void addVisionMeasurement(
      Pose2d visionRobotPoseMeters,
      double timestampSeconds,
      Matrix<N3, N1> visionMeasurementStdDevs) {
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