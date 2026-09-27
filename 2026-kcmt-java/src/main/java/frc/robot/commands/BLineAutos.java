package frc.robot.commands;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.lib.BLine.BLineCommands;
import frc.robot.lib.BLine.FollowPath;
import frc.robot.lib.BLine.Path;
import frc.robot.subsystems.ConveyorSubsystem;
import frc.robot.subsystems.IntakePivotSubsystem;
import frc.robot.subsystems.ShooterSubsystem;
import frc.robot.subsystems.drive.Drive;

/** BLine autonomous routine factories. */
public final class BLineAutos {
  private static final String FIRST_PATH = "left-two-cycle-first";
  private static final String SECOND_PATH = "left-two-cycle-second";
  private static final double SHOOT_FEED_SECONDS = 2.5;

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
    return Commands.parallel(
            Commands.runOnce(
                () -> {
                  intake.extendIntake();
                  intake.runRollers();
                },
                intake),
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

    Command firstCommand = builder.withPoseReset(drive::setPose).build(firstPath);
    builder.withPoseReset(ignored -> {});
    Command secondCommand = builder.build(secondPath);

    return BLineCommands.sequence(
        firstCommand,
        new ShootCommand(drive, shooter, conveyor, intake, SHOOT_FEED_SECONDS),
        secondCommand,
        new ShootCommand(drive, shooter, conveyor, intake, SHOOT_FEED_SECONDS));
  }
}
