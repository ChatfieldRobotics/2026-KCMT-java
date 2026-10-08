package frc.robot.commands;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.FieldConstants;
import frc.robot.Constants.ShooterConstants;
import frc.robot.HubShotMap;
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
  private static final double INTAKE_DEPLOY_DISTANCE_METERS = 0.25;
  private static final double SHOOTER_SPINUP_DISTANCE_METERS = 2.0;

  private BLineAutos() {}

  /**
   * Runs two left-authored paths with a three-second shooting phase after each path.
   *
   * <p>The paths are loaded while the robot container is constructed so file loading does not delay
   * the drivetrain when autonomous starts. Set {@code mirrored} to reflect both paths across the
   * field centerline for the right-side routine.
   */
  public static Command twoCycle(
      Drive drive,
      ShooterSubsystem shooter,
      ConveyorSubsystem conveyor,
      IntakePivotSubsystem intake,
      boolean mirrored) {
    return buildTwoCycle(drive, shooter, conveyor, intake, mirrored)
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
                drive::runVelocity,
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
        Commands.deadline(
            withShooterSpinup(firstCommand, drive, shooter),
            deployIntakeAfterTravel(drive, intake)),
        phase("FIRST_SHOT"),
        new ShootCommand(
            drive,
            shooter,
            conveyor,
            intake,
            ShooterConstants.kFirstAutoShootSeconds),
        phase("SECOND_PATH"),
        Commands.parallel(
            withShooterSpinup(secondCommand, drive, shooter),
            continueFeeding(
                shooter, conveyor, intake, ShooterConstants.kMovingFeedTailSeconds)),
        phase("SECOND_SHOT"),
        new ShootCommand(
            drive,
            shooter,
            conveyor,
            intake,
            ShooterConstants.kAutoShootSeconds),
        phase("THIRD_PATH"),
        Commands.parallel(
            thirdCommand,
            continueFeeding(
                shooter, conveyor, intake, ShooterConstants.kMovingFeedTailSeconds)),
        phase("COMPLETE"));
  }

  /** Deploys the intake after autonomous motion is underway without delaying the path command. */
  private static Command deployIntakeAfterTravel(Drive drive, IntakePivotSubsystem intake) {
    Translation2d[] startingTranslation = new Translation2d[1];
    return Commands.runOnce(() -> startingTranslation[0] = drive.getPose().getTranslation())
        .andThen(
            Commands.waitUntil(
                () ->
                    drive.getPose().getTranslation().getDistance(startingTranslation[0])
                        >= INTAKE_DEPLOY_DISTANCE_METERS))
        // Intentionally omit the intake requirement so it is not retained by the full auto group.
        .andThen(
            Commands.runOnce(
                () -> {
                  intake.extendIntake();
                  intake.runRollers();
                }));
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
              shooter.resumeShooter();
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
      FollowPath pathCommand, Drive drive, ShooterSubsystem shooter) {
    Command spinupTrigger =
        Commands.waitUntil(
                () ->
                    pathCommand.getRemainingPathDistanceMeters()
                        <= SHOOTER_SPINUP_DISTANCE_METERS)
            // This instant action intentionally has no subsystem requirement. Holding the shooter
            // requirement for the whole path would prevent the moving feed tail from overlapping
            // the beginning of path two.
            .andThen(
                Commands.runOnce(
                    () -> shooter.runShooter(getHubMotorRps(drive))));

    return Commands.deadline(pathCommand, spinupTrigger);
  }

  private static double getHubMotorRps(Drive drive) {
    Translation2d hubCenter =
        DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red
            ? FieldConstants.kRedHubCenter.getTranslation()
            : FieldConstants.kBlueHubCenter.getTranslation();
    double distanceMeters = drive.getPose().getTranslation().getDistance(hubCenter);
    return HubShotMap.getMotorRps(distanceMeters);
  }
}
