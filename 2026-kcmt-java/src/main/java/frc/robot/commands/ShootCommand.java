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
import frc.robot.Constants;
import frc.robot.Constants.FieldConstants;
import frc.robot.Constants.PassConstants;
import frc.robot.Constants.ShooterConstants;
import frc.robot.HubShotMap;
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
  private final Timer conveyorTimer = new Timer();
  private final Timer readyTimer = new Timer();
  private final PIDController aimController =
      new PIDController(ShooterConstants.kAimKp, ShooterConstants.kAimKi, ShooterConstants.kAimKd);
  private boolean clearingIntake;
  private boolean intakeCleared;
  private boolean feeding;
  private boolean xModeLatched;
  private Rotation2d previousTargetHeading = Rotation2d.kZero;
  private Translation2d previousPoseTranslation = Translation2d.kZero;

  public ShootCommand(
      Drive drive,
      ShooterSubsystem shooter,
      ConveyorSubsystem conveyor,
      IntakePivotSubsystem intake) {
    this(drive, shooter, conveyor, intake, -1.0, -1.0);
  }

  public ShootCommand(
      Drive drive,
      ShooterSubsystem shooter,
      ConveyorSubsystem conveyor,
      IntakePivotSubsystem intake,
      double feedDurationSeconds) {
    this(drive, shooter, conveyor, intake, feedDurationSeconds, -1.0);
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
    this.drive = drive;
    this.shooter = shooter;
    this.conveyor = conveyor;
    this.intake = intake;
    this.feedDurationSeconds = feedDurationSeconds;
    this.readyTimeoutSeconds = readyTimeoutSeconds;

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
    clearingIntake = false;
    intakeCleared = false;
    feeding = false;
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
      if (!intakeCleared
          && !clearingIntake
          && conveyorTimer.hasElapsed(ShooterConstants.kIntakeClearDelaySeconds)) {
        intake.retractIntake();
        clearingIntake = true;
      }
    }

    Pose2d robotPose = drive.getPose();
    Alliance alliance = DriverStation.getAlliance().orElse(Alliance.Blue);
    boolean passing = shouldPass(robotPose.getX(), alliance);
    Translation2d target = passing ? getPassTarget(robotPose, alliance) : getAllianceHubCenter();
    Translation2d robotToTarget = target.minus(robotPose.getTranslation());
    double targetDistanceMeters = robotToTarget.getNorm();
    Rotation2d targetBearing = robotToTarget.getAngle();
    Rotation2d targetHeading = targetBearing.plus(Rotation2d.kPi);
    if (passing) shooter.runShooter(getPassRps(targetDistanceMeters));
    else shooter.runShooter(HubShotMap.getMotorRps(targetDistanceMeters));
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

    if (!feeding && shooterReady && feedAngleReady) {
      feeding = true;
    }

    if (feeding) {
      conveyor.runConveyor();
      conveyorTimer.start();
    } else {
      conveyor.stopConveyor();
      conveyorTimer.stop();
    }

    SmartDashboard.putBoolean("Shooting/Passing", passing);
    SmartDashboard.putNumber("Shooting/Target X Meters", target.getX());
    SmartDashboard.putNumber("Shooting/Target Y Meters", target.getY());
    SmartDashboard.putNumber("Shooting/Target Distance Meters", targetDistanceMeters);
    SmartDashboard.putNumber("Shooting/Target Heading Degrees", targetHeading.getDegrees());
    SmartDashboard.putNumber(
        "Shooting/Aim Error Degrees", Units.radiansToDegrees(angleErrorRadians));
    SmartDashboard.putBoolean("Shooting/Angle Ready", angleReady);
    SmartDashboard.putBoolean("Shooting/Shooter Ready", shooterReady);
    SmartDashboard.putBoolean("Shooting/Ready To Feed", shooterReady && feedAngleReady);
    SmartDashboard.putBoolean("Shooting/FeedingLatched", feeding);
    Logger.recordOutput("Shooting/ConveyorRunTimeSeconds", conveyorTimer.get());
    Logger.recordOutput("Shooting/FuelVelocityErrorRPS", shooter.getVelocityErrorRps());
    Logger.recordOutput("Shooting/ReadyWaitTimeSeconds", readyTimer.get());
    Logger.recordOutput(
        "Shooting/ReadyWaitTimedOut",
        !feeding && readyTimeoutSeconds >= 0.0 && readyTimer.hasElapsed(readyTimeoutSeconds));
    Logger.recordOutput("Shooting/IntakeClearing", clearingIntake);
    Logger.recordOutput("Shooting/IntakeClearComplete", intakeCleared);
    Logger.recordOutput("Shooting/Passing", passing);
    Logger.recordOutput("Shooting/TargetBearingDegrees", targetBearing.getDegrees());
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
      return conveyorTimer.hasElapsed(feedDurationSeconds);
    }
    return readyTimeoutSeconds >= 0.0 && readyTimer.hasElapsed(readyTimeoutSeconds);
  }

  private Translation2d getAllianceHubCenter() {
    return DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red
        ? FieldConstants.kRedHubCenter
        : FieldConstants.kBlueHubCenter;
  }

  private boolean shouldPass(double robotX, Alliance alliance) {
    int nearTag = alliance == Alliance.Red
        ? PassConstants.kRedTrenchTagNear : PassConstants.kBlueTrenchTagNear;
    int farTag = alliance == Alliance.Red
        ? PassConstants.kRedTrenchTagFar : PassConstants.kBlueTrenchTagFar;
    double trenchX = (getTagX(nearTag) + getTagX(farTag)) / 2.0;
    return alliance == Alliance.Red ? robotX < trenchX : robotX > trenchX;
  }

  private double getTagX(int id) {
    return Constants.VisionConstants.APRIL_TAG_LAYOUT.getTagPose(id).orElseThrow().getX();
  }

  private Translation2d getPassTarget(Pose2d pose, Alliance alliance) {
    double offset = PassConstants.kCornerOffsetMeters;
    double x = alliance == Alliance.Red ? FieldConstants.kFieldLengthMeters - offset : offset;
    double y = pose.getY() < FieldConstants.kFieldWidthMeters / 2.0
        ? offset : FieldConstants.kFieldWidthMeters - offset;
    return new Translation2d(x, y);
  }

  private double getPassRps(double distanceMeters) {
    double t = MathUtil.clamp(
        MathUtil.inverseInterpolate(
            PassConstants.kMinDistanceMeters,
            PassConstants.kMaxDistanceMeters,
            distanceMeters),
        0.0,
        1.0);
    double rps = MathUtil.interpolate(
        PassConstants.kMinShooterRps, PassConstants.kMaxShooterRps, t);
    return Math.copySign(rps, ShooterConstants.kShooterVelocityRps);
  }
}
