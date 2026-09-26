package frc.robot.commands;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.ConveyorSubsystem;
import frc.robot.subsystems.ShooterSubsystem;
import frc.robot.subsystems.drive.Drive;

/** Spins the shooter and feeds once the flywheel reaches its target speed. */
public class ShootCommand extends Command {
  private final ShooterSubsystem shooter;
  private final ConveyorSubsystem conveyor;

  public ShootCommand(Drive drive, ShooterSubsystem shooter, ConveyorSubsystem conveyor) {
    this.shooter = shooter;
    this.conveyor = conveyor;

    // Auto-align is temporarily disabled. Do not require the drivetrain so the driver retains
    // manual translation and rotation control while shooting.
    // aimController.enableContinuousInput(-Math.PI, Math.PI);
    // aimController.setTolerance(
    //     Units.degreesToRadians(ShooterConstants.kMaximumAimErrorDegrees));
    addRequirements(shooter, conveyor);
  }

  @Override
  public void initialize() {
    // aimController.reset();
    shooter.runShooter();
  }

  @Override
  public void execute() {
    // Auto-align disabled:
    // Pose2d robotPose = drive.getPose();
    // Translation2d hubCenter = getAllianceHubCenter();
    // Translation2d robotToHub = hubCenter.minus(robotPose.getTranslation());
    // Rotation2d hubBearing = robotToHub.getAngle();
    // Rotation2d targetHeading = hubBearing.plus(Rotation2d.kPi);
    // double angularVelocity =
    //     aimController.calculate(
    //         robotPose.getRotation().getRadians(), targetHeading.getRadians());
    // angularVelocity =
    //     MathUtil.clamp(
    //         angularVelocity,
    //         -drive.getMaxAngularSpeedRadPerSec(),
    //         drive.getMaxAngularSpeedRadPerSec());
    // drive.runVelocity(new ChassisSpeeds(0.0, 0.0, angularVelocity));
    // double angleErrorRadians =
    //     MathUtil.angleModulus(
    //         targetHeading.getRadians() - robotPose.getRotation().getRadians());
    // boolean angleReady =
    //     Math.abs(angleErrorRadians)
    //         <= Units.degreesToRadians(ShooterConstants.kMaximumAimErrorDegrees);

    boolean shooterReady = shooter.isAtTargetSpeed();

    if (shooterReady) {
      conveyor.runConveyor();
    }

    // SmartDashboard.putNumber("Shooting/Hub X Meters", hubCenter.getX());
    // SmartDashboard.putNumber("Shooting/Hub Y Meters", hubCenter.getY());
    // SmartDashboard.putNumber("Shooting/Hub Distance Meters", robotToHub.getNorm());
    // SmartDashboard.putNumber("Shooting/Hub Bearing Degrees", hubBearing.getDegrees());
    // SmartDashboard.putNumber("Shooting/Target Heading Degrees", targetHeading.getDegrees());
    // SmartDashboard.putNumber(
    //     "Shooting/Aim Error Degrees", Units.radiansToDegrees(angleErrorRadians));
    // SmartDashboard.putBoolean("Shooting/Angle Ready", angleReady);
    SmartDashboard.putBoolean("Shooting/Shooter Ready", shooterReady);
    SmartDashboard.putBoolean("Shooting/Ready To Feed", shooterReady);
  }

  @Override
  public void end(boolean interrupted) {
    conveyor.stopConveyor();
    shooter.stopShooter();
    // drive.stop();
  }

  @Override
  public boolean isFinished() {
    return false;
  }

  // private Translation2d getAllianceHubCenter() {
  //   return DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red
  //       ? FieldConstants.kRedHubCenter
  //       : FieldConstants.kBlueHubCenter;
  // }
}
