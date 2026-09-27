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
  private final Timer conveyorTimer = new Timer();
  private final PIDController aimController =
      new PIDController(ShooterConstants.kAimKp, 0.0, ShooterConstants.kAimKd);
  private boolean clearingIntake;
  private boolean intakeCleared;
  private boolean feeding;

  public ShootCommand(
      Drive drive,
      ShooterSubsystem shooter,
      ConveyorSubsystem conveyor,
      IntakePivotSubsystem intake) {
    this(drive, shooter, conveyor, intake, -1.0);
  }

  public ShootCommand(
      Drive drive,
      ShooterSubsystem shooter,
      ConveyorSubsystem conveyor,
      IntakePivotSubsystem intake,
      double feedDurationSeconds) {
    this.drive = drive;
    this.shooter = shooter;
    this.conveyor = conveyor;
    this.intake = intake;
    this.feedDurationSeconds = feedDurationSeconds;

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
    clearingIntake = false;
    intakeCleared = false;
    feeding = false;
  }

  @Override
  public void execute() {
    if (clearingIntake && intake.isRetracted()) {
      intake.extendIntake();
      clearingIntake = false;
      intakeCleared = true;
    } else if (!intakeCleared
        && !clearingIntake
        && conveyorTimer.hasElapsed(ShooterConstants.kIntakeClearDelaySeconds)) {
      intake.retractIntake();
      clearingIntake = true;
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
    boolean angleReady =
        Math.abs(angleErrorRadians)
            <= Units.degreesToRadians(ShooterConstants.kMaximumAimErrorDegrees);

    if (angleReady) {
      drive.stopWithX();
    } else {
      drive.runVelocity(new ChassisSpeeds(0.0, 0.0, angularVelocity));
    }

    boolean shooterReady = shooter.isAtTargetSpeed();

    if (shooterReady && angleReady) {
      feeding = true;
    }

    if (feeding) {
      conveyor.runConveyor();
      conveyorTimer.start();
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
    SmartDashboard.putBoolean("Shooting/Ready To Feed", shooterReady && angleReady);
    SmartDashboard.putBoolean("Shooting/FeedingLatched", feeding);
    Logger.recordOutput("Shooting/ConveyorRunTimeSeconds", conveyorTimer.get());
    Logger.recordOutput("Shooting/IntakeClearing", clearingIntake);
    Logger.recordOutput("Shooting/IntakeClearComplete", intakeCleared);
  }

  @Override
  public void end(boolean interrupted) {
    conveyorTimer.stop();
    conveyor.stopConveyor();
    shooter.stopShooter();
    intake.extendIntake();
    drive.stop();
  }

  @Override
  public boolean isFinished() {
    return feedDurationSeconds >= 0.0
        && feeding
        && conveyorTimer.hasElapsed(feedDurationSeconds);
  }

  private Translation2d getAllianceHubCenter() {
    return DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red
        ? FieldConstants.kRedHubCenter
        : FieldConstants.kBlueHubCenter;
  }
}
