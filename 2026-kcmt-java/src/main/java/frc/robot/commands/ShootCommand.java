package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.FieldConstants;
import frc.robot.Constants.ShooterConstants;
import frc.robot.subsystems.ConveyorSubsystem;
import frc.robot.subsystems.IntakePivotSubsystem;
import frc.robot.subsystems.ShooterSubsystem;
import frc.robot.subsystems.drive.Drive;
import org.littletonrobotics.junction.Logger;

/** Spins the shooter and feeds once the flywheel reaches its target speed. */
public class ShootCommand extends Command {
  private final Drive drive;
  private final ShooterSubsystem shooter;
  private final ConveyorSubsystem conveyor;
  private final IntakePivotSubsystem intake;
  private final double feedDurationSeconds;
  private final double readyTimeoutSeconds;
  private final boolean finishWhenHopperEmpty;
  private final Timer conveyorTimer = new Timer();
  private final Timer readyTimer = new Timer();
  private final Timer fuelQuietTimer = new Timer();
  private final PIDController aimController =
      new PIDController(ShooterConstants.kAimKp, 0.0, ShooterConstants.kAimKd);
  private boolean clearingIntake;
  private boolean intakeCleared;
  private boolean intakeRaised;
  private boolean feeding;
  private boolean sawFuelDisturbance;
  private final double[] fuelErrorHistory =
      new double[ShooterConstants.kFuelDisturbanceWindowSamples];
  private int fuelErrorHistoryIndex;
  private int fuelErrorHistoryCount;
  private double fuelErrorRiseRps;
  private boolean xModeLatched;
  private Rotation2d previousTargetHeading = Rotation2d.kZero;
  private Translation2d previousPoseTranslation = Translation2d.kZero;

  public ShootCommand(
      Drive drive,
      ShooterSubsystem shooter,
      ConveyorSubsystem conveyor,
      IntakePivotSubsystem intake) {
    this(drive, shooter, conveyor, intake, -1.0, -1.0, false);
  }

  public ShootCommand(
      Drive drive,
      ShooterSubsystem shooter,
      ConveyorSubsystem conveyor,
      IntakePivotSubsystem intake,
      double feedDurationSeconds) {
    this(drive, shooter, conveyor, intake, feedDurationSeconds, -1.0, false);
  }

  /**
   * Creates a shooting command with optional feed and readiness timeouts.
   *
   * @param feedDurationSeconds seconds to feed after becoming ready, or negative to run until
   *     interrupted
   * @param readyTimeoutSeconds seconds to wait for aim and shooter readiness, or negative to wait
   *     indefinitely
   */
  public ShootCommand(
      Drive drive,
      ShooterSubsystem shooter,
      ConveyorSubsystem conveyor,
      IntakePivotSubsystem intake,
      double feedDurationSeconds,
      double readyTimeoutSeconds) {
    this(
        drive,
        shooter,
        conveyor,
        intake,
        feedDurationSeconds,
        readyTimeoutSeconds,
        false);
  }

  public ShootCommand(
      Drive drive,
      ShooterSubsystem shooter,
      ConveyorSubsystem conveyor,
      IntakePivotSubsystem intake,
      double feedDurationSeconds,
      double readyTimeoutSeconds,
      boolean finishWhenHopperEmpty) {
    this.drive = drive;
    this.shooter = shooter;
    this.conveyor = conveyor;
    this.intake = intake;
    this.feedDurationSeconds = feedDurationSeconds;
    this.readyTimeoutSeconds = readyTimeoutSeconds;
    this.finishWhenHopperEmpty = finishWhenHopperEmpty;

    aimController.enableContinuousInput(-Math.PI, Math.PI);
    aimController.setTolerance(
        Units.degreesToRadians(ShooterConstants.kMaximumAimErrorDegrees));
    addRequirements(drive, shooter, conveyor, intake);
  }

  @Override
  public void initialize() {
    aimController.reset();
    shooter.runShooter();
    conveyor.stopConveyor();
    conveyorTimer.stop();
    conveyorTimer.reset();
    readyTimer.restart();
    fuelQuietTimer.stop();
    fuelQuietTimer.reset();
    clearingIntake = false;
    intakeCleared = false;
    intakeRaised = false;
    feeding = false;
    sawFuelDisturbance = false;
    fuelErrorHistoryIndex = 0;
    fuelErrorHistoryCount = 0;
    fuelErrorRiseRps = 0.0;
    xModeLatched = false;
    previousTargetHeading = drive.getPose().getRotation();
    previousPoseTranslation = drive.getPose().getTranslation();
  }

  @Override
  public void execute() {
    if (clearingIntake && intake.isRetracted()) {
      intake.extendIntake();
      clearingIntake = false;
      intakeCleared = true;
    } else {
      if (!intakeRaised
          && conveyorTimer.hasElapsed(ShooterConstants.kIntakeRaiseDelaySeconds)) {
        intake.raiseIntakeForAgitation();
        intakeRaised = true;
      }
      if (!intakeCleared
          && !clearingIntake
          && conveyorTimer.hasElapsed(ShooterConstants.kIntakeClearDelaySeconds)) {
        intake.retractIntake();
        clearingIntake = true;
      }
    }

    Pose2d robotPose = drive.getPose();
    Translation2d hubCenter = getAllianceHubCenter();
    Translation2d robotToHub = hubCenter.minus(robotPose.getTranslation());
    Rotation2d hubBearing = robotToHub.getAngle();
    Rotation2d targetHeading = hubBearing.plus(Rotation2d.kPi);
    double angularVelocity =
        aimController.calculate(
            robotPose.getRotation().getRadians(), targetHeading.getRadians());
    angularVelocity =
        MathUtil.clamp(
            angularVelocity,
            -drive.getMaxAngularSpeedRadPerSec(),
            drive.getMaxAngularSpeedRadPerSec());
    double angleErrorRadians =
        MathUtil.angleModulus(targetHeading.getRadians() - robotPose.getRotation().getRadians());
    double absoluteAngleErrorDegrees =
        Math.abs(Units.radiansToDegrees(angleErrorRadians));
    if (!xModeLatched
        && absoluteAngleErrorDegrees <= ShooterConstants.kAimXModeEnterErrorDegrees) {
      xModeLatched = true;
    } else if (xModeLatched
        && absoluteAngleErrorDegrees >= ShooterConstants.kAimXModeExitErrorDegrees) {
      xModeLatched = false;
    }
    boolean angleReady = xModeLatched;
    boolean feedAngleReady =
        absoluteAngleErrorDegrees <= ShooterConstants.kMaximumAimErrorDegrees;
    double targetHeadingChangeDegrees = targetHeading.minus(previousTargetHeading).getDegrees();
    double poseTranslationChangeMeters =
        robotPose.getTranslation().getDistance(previousPoseTranslation);

    if (angleReady) {
      drive.stopWithX();
    } else {
      drive.runVelocity(new ChassisSpeeds(0.0, 0.0, angularVelocity));
    }

    boolean shooterReady = shooter.isAtTargetSpeed();

    if (shooterReady && feedAngleReady) {
      feeding = true;
    }

    if (feeding) {
      conveyor.runConveyor();
      conveyorTimer.start();
      double velocityErrorRps = shooter.getVelocityErrorRps();
      boolean historyReady = fuelErrorHistoryCount == fuelErrorHistory.length;
      fuelErrorRiseRps =
          historyReady ? velocityErrorRps - fuelErrorHistory[fuelErrorHistoryIndex] : 0.0;
      fuelErrorHistory[fuelErrorHistoryIndex] = velocityErrorRps;
      fuelErrorHistoryIndex = (fuelErrorHistoryIndex + 1) % fuelErrorHistory.length;
      fuelErrorHistoryCount = Math.min(fuelErrorHistoryCount + 1, fuelErrorHistory.length);
      boolean fuelDisturbance =
          historyReady
              && fuelErrorRiseRps >= ShooterConstants.kFuelDisturbanceErrorRiseRps;
      if (fuelDisturbance) {
        sawFuelDisturbance = true;
        fuelQuietTimer.stop();
        fuelQuietTimer.reset();
      } else if (sawFuelDisturbance) {
        fuelQuietTimer.start();
      }
    } else {
      conveyor.stopConveyor();
      conveyorTimer.stop();
    }

    SmartDashboard.putNumber("Shooting/Hub X Meters", hubCenter.getX());
    SmartDashboard.putNumber("Shooting/Hub Y Meters", hubCenter.getY());
    SmartDashboard.putNumber("Shooting/Hub Distance Meters", robotToHub.getNorm());
    SmartDashboard.putNumber("Shooting/Hub Bearing Degrees", hubBearing.getDegrees());
    SmartDashboard.putNumber("Shooting/Target Heading Degrees", targetHeading.getDegrees());
    SmartDashboard.putNumber(
        "Shooting/Aim Error Degrees", Units.radiansToDegrees(angleErrorRadians));
    SmartDashboard.putBoolean("Shooting/Angle Ready", angleReady);
    SmartDashboard.putBoolean("Shooting/Shooter Ready", shooterReady);
    SmartDashboard.putBoolean("Shooting/Ready To Feed", shooterReady && feedAngleReady);
    SmartDashboard.putBoolean("Shooting/FeedingLatched", feeding);
    Logger.recordOutput("Shooting/ConveyorRunTimeSeconds", conveyorTimer.get());
    Logger.recordOutput("Shooting/FuelVelocityErrorRPS", shooter.getVelocityErrorRps());
    Logger.recordOutput("Shooting/FuelErrorRiseRPS", fuelErrorRiseRps);
    Logger.recordOutput("Shooting/SawFuelDisturbance", sawFuelDisturbance);
    Logger.recordOutput("Shooting/FuelQuietTimeSeconds", fuelQuietTimer.get());
    Logger.recordOutput("Shooting/ReadyWaitTimeSeconds", readyTimer.get());
    Logger.recordOutput(
        "Shooting/ReadyWaitTimedOut",
        !feeding && readyTimeoutSeconds >= 0.0 && readyTimer.hasElapsed(readyTimeoutSeconds));
    Logger.recordOutput("Shooting/IntakeClearing", clearingIntake);
    Logger.recordOutput("Shooting/IntakeClearComplete", intakeCleared);
    Logger.recordOutput("Shooting/IntakeRaised", intakeRaised);
    Logger.recordOutput("Shooting/HubBearingDegrees", hubBearing.getDegrees());
    Logger.recordOutput("Shooting/TargetHeadingDegrees", targetHeading.getDegrees());
    Logger.recordOutput("Shooting/RobotHeadingDegrees", robotPose.getRotation().getDegrees());
    Logger.recordOutput("Shooting/AimErrorDegrees", Units.radiansToDegrees(angleErrorRadians));
    Logger.recordOutput("Shooting/CommandedOmegaRadPerSec", angularVelocity);
    Logger.recordOutput("Shooting/AngleReady", angleReady);
    Logger.recordOutput("Shooting/FeedAngleReady", feedAngleReady);
    Logger.recordOutput("Shooting/TargetHeadingChangeDegrees", targetHeadingChangeDegrees);
    Logger.recordOutput("Shooting/PoseTranslationChangeMeters", poseTranslationChangeMeters);
    Logger.recordOutput("Shooting/ControlState", angleReady ? "STOP_WITH_X" : "ROTATING");
    previousTargetHeading = targetHeading;
    previousPoseTranslation = robotPose.getTranslation();
  }

  @Override
  public void end(boolean interrupted) {
    conveyorTimer.stop();
    readyTimer.stop();
    fuelQuietTimer.stop();
    conveyor.stopConveyor();
    shooter.stopShooter();
    intake.extendIntake();
    drive.stop();
  }

  @Override
  public boolean isFinished() {
    if (feedDurationSeconds < 0.0) {
      return false;
    }
    if (feeding) {
      boolean hopperEmpty =
          finishWhenHopperEmpty
              && sawFuelDisturbance
              && conveyorTimer.hasElapsed(
                  ShooterConstants.kMinimumEmptyDetectionFeedSeconds)
              && fuelQuietTimer.hasElapsed(ShooterConstants.kFuelEmptyQuietSeconds);
      if (hopperEmpty) {
        return true;
      }
      return conveyorTimer.hasElapsed(feedDurationSeconds);
    }
    return readyTimeoutSeconds >= 0.0 && readyTimer.hasElapsed(readyTimeoutSeconds);
  }

  private Translation2d getAllianceHubCenter() {
    return DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red
        ? FieldConstants.kRedHubCenter
        : FieldConstants.kBlueHubCenter;
  }
}
