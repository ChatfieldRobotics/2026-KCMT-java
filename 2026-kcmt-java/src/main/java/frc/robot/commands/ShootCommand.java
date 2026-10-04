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
  private enum IntakeSequence {
    WAITING,
    AGITATING,
    RETURNING_FROM_AGITATION,
    RETRACTING,
    RETURNING_FROM_RETRACTION,
    COMPLETE
  }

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
  private IntakeSequence intakeSequence;
  private boolean feeding;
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
    conveyor.stopConveyor();
    conveyorTimer.stop();
    conveyorTimer.reset();
    readyTimer.restart();
    intakeSequence = IntakeSequence.WAITING;
    feeding = false;
    previousTargetHeading = drive.getPose().getRotation();
    previousPoseTranslation = drive.getPose().getTranslation();
  }

  @Override
  public void execute() {
    switch (intakeSequence) {
      case WAITING -> {
        if (conveyorTimer.hasElapsed(ShooterConstants.kIntakeAgitationDelaySeconds)) {
          intake.agitateIntake();
          intakeSequence = IntakeSequence.AGITATING;
        }
      }
      case AGITATING -> {
        if (intake.isAtTargetPosition()) {
          intake.extendIntake();
          intakeSequence = IntakeSequence.RETURNING_FROM_AGITATION;
        }
      }
      case RETURNING_FROM_AGITATION -> {
        if (intake.isAtTargetPosition()
            && conveyorTimer.hasElapsed(ShooterConstants.kIntakeClearDelaySeconds)) {
          intake.retractIntake();
          intakeSequence = IntakeSequence.RETRACTING;
        }
      }
      case RETRACTING -> {
        if (intake.isAtTargetPosition()) {
          intake.extendIntake();
          intakeSequence = IntakeSequence.RETURNING_FROM_RETRACTION;
        }
      }
      case RETURNING_FROM_RETRACTION -> {
        if (intake.isAtTargetPosition()) intakeSequence = IntakeSequence.COMPLETE;
      }
      case COMPLETE -> {}
    }

    Pose2d robotPose = drive.getPose();
    Alliance alliance = DriverStation.getAlliance().orElse(Alliance.Blue);
    boolean passing = shouldPass(robotPose.getX(), alliance);
    Translation2d target = passing ? getPassTarget(robotPose, alliance) : getAllianceHubCenter();
    Translation2d robotToTarget = target.minus(robotPose.getTranslation());
    double targetDistanceMeters = robotToTarget.getNorm();
    Rotation2d targetBearing = robotToTarget.getAngle();
    Rotation2d targetHeading = targetBearing.plus(Rotation2d.kPi);
    // Lock the speed that passed readiness for the remainder of the feed. Pose/vision updates can
    // continue steering, but cannot move the drum setpoint while fuel is entering the shooter.
    if (!feeding) {
      if (passing) shooter.runShooter(getPassRps(targetDistanceMeters));
      else shooter.runShooter(HubShotMap.getMotorRps(targetDistanceMeters));
    }
    double angleErrorRadians =
        MathUtil.angleModulus(targetHeading.getRadians() - robotPose.getRotation().getRadians());
    double aimFeedbackRadPerSec =
        aimController.calculate(
            robotPose.getRotation().getRadians(), targetHeading.getRadians());
    ChassisSpeeds fieldRelativeSpeeds =
        ChassisSpeeds.fromRobotRelativeSpeeds(
            drive.getChassisSpeeds(), robotPose.getRotation());
    double targetTrackingFeedforwardRadPerSec =
        targetDistanceMeters > 1e-6
            ? (robotToTarget.getY() * fieldRelativeSpeeds.vxMetersPerSecond
                    - robotToTarget.getX() * fieldRelativeSpeeds.vyMetersPerSecond)
                / (targetDistanceMeters * targetDistanceMeters)
            : 0.0;
    double staticFeedforwardRadPerSec =
        Math.abs(Units.radiansToDegrees(angleErrorRadians))
                > ShooterConstants.kAimMinimumFeedforwardErrorDegrees
            ? Math.copySign(ShooterConstants.kAimMinimumOmegaRadPerSec, angleErrorRadians)
            : 0.0;
    double angularVelocity =
        aimFeedbackRadPerSec
            + targetTrackingFeedforwardRadPerSec
            + staticFeedforwardRadPerSec;
    angularVelocity =
        MathUtil.clamp(
            angularVelocity,
            -drive.getMaxAngularSpeedRadPerSec(),
            drive.getMaxAngularSpeedRadPerSec());
    double absoluteAngleErrorDegrees =
        Math.abs(Units.radiansToDegrees(angleErrorRadians));
    boolean feedAngleReady =
        absoluteAngleErrorDegrees <= ShooterConstants.kMaximumAimErrorDegrees;
    double targetHeadingChangeDegrees = targetHeading.minus(previousTargetHeading).getDegrees();
    double poseTranslationChangeMeters =
        robotPose.getTranslation().getDistance(previousPoseTranslation);

    drive.runVelocity(new ChassisSpeeds(0.0, 0.0, angularVelocity));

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

    Logger.recordOutput("Shooting/ConveyorRunTimeSeconds", conveyorTimer.get());
    Logger.recordOutput("Shooting/FuelVelocityErrorRPS", shooter.getVelocityErrorRps());
    Logger.recordOutput("Shooting/ReadyWaitTimeSeconds", readyTimer.get());
    Logger.recordOutput(
        "Shooting/ReadyWaitTimedOut",
        !feeding && readyTimeoutSeconds >= 0.0 && readyTimer.hasElapsed(readyTimeoutSeconds));
    Logger.recordOutput("Shooting/IntakeSequence", intakeSequence.toString());
    Logger.recordOutput("Shooting/Passing", passing);
    Logger.recordOutput("Shooting/DistanceToTargetMeters", targetDistanceMeters);
    Logger.recordOutput("Shooting/TargetBearingDegrees", targetBearing.getDegrees());
    Logger.recordOutput("Shooting/TargetHeadingDegrees", targetHeading.getDegrees());
    Logger.recordOutput("Shooting/RobotHeadingDegrees", robotPose.getRotation().getDegrees());
    Logger.recordOutput("Shooting/AimErrorDegrees", Units.radiansToDegrees(angleErrorRadians));
    Logger.recordOutput("Shooting/AimFeedbackRadPerSec", aimFeedbackRadPerSec);
    Logger.recordOutput(
        "Shooting/TargetTrackingFeedforwardRadPerSec", targetTrackingFeedforwardRadPerSec);
    Logger.recordOutput("Shooting/StaticFeedforwardRadPerSec", staticFeedforwardRadPerSec);
    Logger.recordOutput("Shooting/CommandedOmegaRadPerSec", angularVelocity);
    Logger.recordOutput("Shooting/AngleReady", feedAngleReady);
    Logger.recordOutput("Shooting/FeedAngleReady", feedAngleReady);
    Logger.recordOutput("Shooting/TargetHeadingChangeDegrees", targetHeadingChangeDegrees);
    Logger.recordOutput("Shooting/PoseTranslationChangeMeters", poseTranslationChangeMeters);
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
    return -rps;
  }
}
