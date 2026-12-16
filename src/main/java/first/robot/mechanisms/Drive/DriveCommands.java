package first.robot.mechanisms.Drive;

import java.text.DecimalFormat;
import java.text.NumberFormat;
import java.util.LinkedList;
import java.util.List;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.button.CommandDualShock4Controller;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.math.util.MathUtil;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.filter.SlewRateLimiter;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.system.Timer;

public class DriveCommands {
  private static final double DEADBAND = 0.1;
  private static final double ANGLE_KP = 5.0;
  private static final double ANGLE_KD = 0.4;
  private static final double ANGLE_MAX_VELOCITY = 8.0;
  private static final double ANGLE_MAX_ACCELERATION = 20.0;
  private static final double FF_START_DELAY = 2.0; // Secs
  private static final double FF_RAMP_RATE = 0.1; // Volts/Sec
  private static final double WHEEL_RADIUS_MAX_VELOCITY = 0.25; // Rad/Sec
  private static final double WHEEL_RADIUS_RAMP_RATE = 0.05; // Rad/Sec^2

  private DriveCommands() {
  }

  private static Translation2d getLinearVelocityFromJoysticks(double x, double y) {
    double linearMagnitude = MathUtil.applyDeadband(Math.hypot(x, y), DEADBAND);
    Rotation2d linearDirection = new Rotation2d(Math.atan2(y, x));
    linearMagnitude = linearMagnitude * linearMagnitude;
    return new Pose2d(Translation2d.ZERO, linearDirection)
        .transformBy(new Transform2d(linearMagnitude, 0.0, Rotation2d.ZERO))
        .getTranslation();
  }

  /**
   * 
   * @param drive
   * @param controler
   * @return
   */
  public static Command myDrive(Drive drive, CommandDualShock4Controller driveController) {
    return joystickDrive(drive, () -> (driveController.getLeftY()),
        () -> (driveController.getLeftX()),
        () -> (driveController.getRightX()));
  }

  /**
   * Field-relative drive command using two joysticks (controlling linear and
   * angular velocities).
   */
  public static Command joystickDrive(
      Drive drive,
      DoubleSupplier xSupplier,
      DoubleSupplier ySupplier,
      DoubleSupplier omegaSupplier) {
    return drive
        .run(
            coroutine -> {
              Translation2d linearVelocity = getLinearVelocityFromJoysticks(xSupplier.getAsDouble(),
                  ySupplier.getAsDouble());

              double omega = MathUtil.applyDeadband(omegaSupplier.getAsDouble(), DEADBAND);
              omega = Math.copySign(omega * omega, omega);

              ChassisVelocities speeds = new ChassisVelocities(
                  linearVelocity.getX() * drive.getMaxLinearSpeedMetersPerSec(),
                  linearVelocity.getY() * drive.getMaxLinearSpeedMetersPerSec(),
                  omega * drive.getMaxAngularSpeedRadPerSec());

              boolean isFlipped = MatchState.getAlliance().isPresent()

                  && MatchState.getAlliance().get() == Alliance.RED;
              drive.runVelocity(
                  speeds.toRobotRelative(isFlipped
                      ? drive.getRotation().plus(Rotation2d.PI)
                      : drive.getRotation()));
            })
        .named("Drive.JoystickDrive");
  }

  /**
   * Field-relative drive command using joystick for linear control and PID for
   * angular control.
   */
  public static Command joystickDriveAtAngle(
      Drive drive,
      DoubleSupplier xSupplier,
      DoubleSupplier ySupplier,
      Supplier<Rotation2d> rotationSupplier) {
    return drive
        .run(
            coroutine -> {
              ProfiledPIDController angleController = new ProfiledPIDController(
                  ANGLE_KP,
                  0.0,
                  ANGLE_KD,
                  new TrapezoidProfile.Constraints(
                      ANGLE_MAX_VELOCITY, ANGLE_MAX_ACCELERATION));
              angleController.enableContinuousInput(-Math.PI, Math.PI);
              angleController.reset(drive.getRotation().getRadians());

              while (true) {
                Translation2d linearVelocity = getLinearVelocityFromJoysticks(
                    xSupplier.getAsDouble(), ySupplier.getAsDouble());

                double omega = angleController.calculate(
                    drive.getRotation().getRadians(), rotationSupplier.get().getRadians());

                ChassisVelocities speeds = new ChassisVelocities(
                    linearVelocity.getX() * drive.getMaxLinearSpeedMetersPerSec(),
                    linearVelocity.getY() * drive.getMaxLinearSpeedMetersPerSec(),
                    omega);

                boolean isFlipped = MatchState.getAlliance().isPresent()
                    && MatchState.getAlliance().get() == Alliance.RED;
                drive.runVelocity(speeds.toRobotRelative(
                    isFlipped
                        ? drive.getRotation().plus(Rotation2d.PI)
                        : drive.getRotation()));

                coroutine.yield();
              }
            })
        .named("Drive.JoystickDriveAtAngle");
  }

  /**
   * Measures the velocity feedforward constants for the drive motors.
   */
  public static Command feedforwardCharacterization(Drive drive) {
    List<Double> velocitySamples = new LinkedList<>();
    List<Double> voltageSamples = new LinkedList<>();
    Timer timer = new Timer();

    return drive
        .run(
            coroutine -> {
              velocitySamples.clear();
              voltageSamples.clear();

              // Step 1: Orient modules forward for FF_START_DELAY seconds
              timer.restart();
              while (!timer.hasElapsed(FF_START_DELAY)) {
                drive.runCharacterization(0.0);
                coroutine.yield();
              }

              // Step 2: Ramp voltage and record samples until canceled
              timer.restart();
              while (true) {
                double voltage = timer.get() * FF_RAMP_RATE;
                drive.runCharacterization(voltage);
                velocitySamples.add(drive.getFFCharacterizationVelocity());
                voltageSamples.add(voltage);
                coroutine.yield();
              }
            })
        .whenCanceled(
            () -> {
              int n = velocitySamples.size();
              if (n < 2)
                return;
              double sumX = 0.0;
              double sumY = 0.0;
              double sumXY = 0.0;
              double sumX2 = 0.0;
              for (int i = 0; i < n; i++) {
                sumX += velocitySamples.get(i);
                sumY += voltageSamples.get(i);
                sumXY += velocitySamples.get(i) * voltageSamples.get(i);
                sumX2 += velocitySamples.get(i) * velocitySamples.get(i);
              }
              double kS = (sumY * sumX2 - sumX * sumXY) / (n * sumX2 - sumX * sumX);
              double kV = (n * sumXY - sumX * sumY) / (n * sumX2 - sumX * sumX);

              NumberFormat formatter = new DecimalFormat("#0.00000");
              System.out.println("********** Drive FF Characterization Results **********");
              System.out.println("\tkS: " + formatter.format(kS));
              System.out.println("\tkV: " + formatter.format(kV));
            })
        .named("Drive.FeedforwardCharacterization");
  }

  /**
   * Measures the robot's wheel radius by spinning in a circle.
   */
  public static Command wheelRadiusCharacterization(Drive drive) {
    SlewRateLimiter limiter = new SlewRateLimiter(WHEEL_RADIUS_RAMP_RATE);
    WheelRadiusCharacterizationState state = new WheelRadiusCharacterizationState();

    return drive
        .run(
            coroutine -> {
              limiter.reset(0.0);

              // Step 1: Orient modules for rotation and settle for 1.0 second
              Timer settleTimer = new Timer();
              settleTimer.restart();
              while (!settleTimer.hasElapsed(1.0)) {
                drive.runCharacterization(0.0);
                coroutine.yield();
              }

              // Step 2: Record initial positions and spin until canceled
              state.positions = drive.getWheelRadiusCharacterizationPositions();
              state.lastAngle = drive.getRotation();
              state.gyroDelta = 0.0;

              while (true) {
                double speed = limiter.calculate(WHEEL_RADIUS_MAX_VELOCITY);
                drive.runCharacterization(speed);

                var rotation = drive.getRotation();
                state.gyroDelta += Math.abs(rotation.minus(state.lastAngle).getRadians());
                state.lastAngle = rotation;

                coroutine.yield();
              }
            })
        .whenCanceled(
            () -> {
              double[] positions = drive.getWheelRadiusCharacterizationPositions();
              double wheelDelta = 0.0;
              for (int i = 0; i < 4; i++) {
                wheelDelta += Math.abs(positions[i] - state.positions[i]) / 4.0;
              }
              if (wheelDelta == 0.0)
                return;
              double wheelRadius = (state.gyroDelta * Drive.DRIVE_BASE_RADIUS) / wheelDelta;

              NumberFormat formatter = new DecimalFormat("#0.000");
              System.out.println("********** Wheel Radius Characterization Results **********");
              System.out.println("\tWheel Delta: " + formatter.format(wheelDelta) + " radians");
              System.out.println("\tGyro Delta: " + formatter.format(state.gyroDelta) + " radians");
              System.out.println(
                  "\tWheel Radius: "
                      + formatter.format(wheelRadius)
                      + " meters, " + formatter.format(org.wpilib.math.util.Units.metersToInches(wheelRadius))
                      + " inches");
            })
        .named("Drive.WheelRadiusCharacterization");
  }

  private static class WheelRadiusCharacterizationState {
    double[] positions = new double[4];
    Rotation2d lastAngle = Rotation2d.ZERO;
    double gyroDelta = 0.0;
  }
}