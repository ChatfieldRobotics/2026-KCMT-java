package frc.robot.commands;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.ShooterConstants;
import frc.robot.lib.BLine.BLineCommands;
import frc.robot.lib.BLine.FollowPath;
import frc.robot.lib.BLine.Path;
import frc.robot.subsystems.ConveyorSubsystem;
import frc.robot.subsystems.IntakePivotSubsystem;
import frc.robot.subsystems.ShooterSubsystem;
import frc.robot.subsystems.drive.Drive;
import org.littletonrobotics.junction.Logger;

/** BLine autonomous routine factories. */
public final class BLineAutos {
  private static final String FIRST_PATH = "left-two-cycle-first";
  private static final String SECOND_PATH = "left-two-cycle-second";
  private static final String THIRD_PATH = "left-two-cycle-third";
  private static final double SHOOT_READY_TIMEOUT_SECONDS = 2.0;
  private static final double SHOOTER_SPINUP_DISTANCE_METERS = 2.0;
  private static final double AUTO_MAX_LINEAR_SPEED_METERS_PER_SECOND = 2.0;

  private BLineAutos() {}

  /**
   * Runs two left-authored paths with a three-second shooting phase after each path.
   *
   * <p>The paths are loaded when autonomous starts, so the chooser can be constructed before the
   * path files have been authored. Set {@code mirrored} to reflect both paths across the field
   * centerline for the right-side routine.
   */
  public static Command twoCycle(
      Drive drive,
      ShooterSubsystem shooter,
      ConveyorSubsystem conveyor,
      IntakePivotSubsystem intake,
      boolean mirrored) {
    // Do not give this startup action an intake requirement. A composed parent retains all of its
    // requirements for its entire lifetime, which would conflict with the proxied ShootCommands
    // when they acquire the intake and cancel the remaining autonomous sequence.
    return Commands.runOnce(
            () -> {
              intake.extendIntake();
              intake.runRollers();
            })
        .andThen(
            Commands.deferredProxy(
                () -> buildTwoCycle(drive, shooter, conveyor, intake, mirrored)))
        .finallyDo(interrupted -> intake.stopRollers());
  }

  private static Command buildTwoCycle(
      Drive drive,
      ShooterSubsystem shooter,
      ConveyorSubsystem conveyor,
      IntakePivotSubsystem intake,
      boolean mirrored) {
    Path firstPath = new Path(FIRST_PATH);
    Path secondPath = new Path(SECOND_PATH);
    Path thirdPath = new Path(THIRD_PATH);

    FollowPath.Builder builder =
        new FollowPath.Builder(
                drive,
                drive::getPose,
                drive::getChassisSpeeds,
                speeds -> drive.runVelocity(limitAutoLinearSpeed(speeds)),
                new PIDController(5.0, 0.0, 0.0),
                new PIDController(3.0, 0.0, 0.0),
                new PIDController(2.0, 0.0, 0.0))
            .withDefaultShouldFlip()
            .withShouldMirror(() -> mirrored)
            .withTRatioBasedTranslationHandoffs(true);

    FollowPath firstCommand = builder.withPoseReset(drive::setPose).build(firstPath);
    builder.withPoseReset(ignored -> {});
    FollowPath secondCommand = builder.build(secondPath);
    FollowPath thirdCommand = builder.build(thirdPath);

    return BLineCommands.sequence(
        phase("FIRST_PATH"),
        withShooterSpinup(firstCommand, shooter),
        phase("FIRST_SHOT"),
        new ShootCommand(
            drive,
            shooter,
            conveyor,
            intake,
            ShooterConstants.kAutoShootSeconds,
            SHOOT_READY_TIMEOUT_SECONDS),
        phase("SECOND_PATH"),
        Commands.parallel(
            withShooterSpinup(secondCommand, shooter),
            continueFeeding(
                shooter, conveyor, intake, ShooterConstants.kMovingFeedTailSeconds)),
        phase("SECOND_SHOT"),
        new ShootCommand(
            drive,
            shooter,
            conveyor,
            intake,
            ShooterConstants.kAutoShootSeconds,
            SHOOT_READY_TIMEOUT_SECONDS),
        phase("THIRD_PATH"),
        Commands.parallel(
            thirdCommand,
            continueFeeding(
                shooter, conveyor, intake, ShooterConstants.kMovingFeedTailSeconds)),
        phase("COMPLETE"));
  }

  /** Caps autonomous translation for testing without affecting teleop or angular velocity. */
  static ChassisSpeeds limitAutoLinearSpeed(ChassisSpeeds speeds) {
    double linearSpeed = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
    if (linearSpeed <= AUTO_MAX_LINEAR_SPEED_METERS_PER_SECOND) {
      return speeds;
    }

    double scale = AUTO_MAX_LINEAR_SPEED_METERS_PER_SECOND / linearSpeed;
    return new ChassisSpeeds(
        speeds.vxMetersPerSecond * scale,
        speeds.vyMetersPerSecond * scale,
        speeds.omegaRadiansPerSecond);
  }

  private static Command phase(String name) {
    return Commands.runOnce(() -> Logger.recordOutput("Auto/TwoCyclePhase", name));
  }

  /** Continues feeding briefly while the drivetrain begins the next path. */
  private static Command continueFeeding(
      ShooterSubsystem shooter,
      ConveyorSubsystem conveyor,
      IntakePivotSubsystem intake,
      double durationSeconds) {
    return Commands.startEnd(
            () -> {
              shooter.runShooter();
              conveyor.runConveyor();
            },
            () -> {
              conveyor.stopConveyor();
              shooter.stopShooter();
              intake.extendIntake();
            },
            shooter,
            conveyor,
            intake)
        .withTimeout(durationSeconds);
  }

  /** Starts the shooter when the path has reached the configured remaining distance. */
  private static Command withShooterSpinup(
      FollowPath pathCommand, ShooterSubsystem shooter) {
    Command spinupTrigger =
        Commands.waitUntil(
                () ->
                    pathCommand.getRemainingPathDistanceMeters()
                        <= SHOOTER_SPINUP_DISTANCE_METERS)
            // This instant action intentionally has no subsystem requirement. Holding the shooter
            // requirement for the whole path would prevent the moving feed tail from overlapping
            // the beginning of path two.
            .andThen(Commands.runOnce(shooter::runShooter));

    return Commands.deadline(pathCommand, spinupTrigger);
  }
}
