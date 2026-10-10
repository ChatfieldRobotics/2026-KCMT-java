// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import frc.robot.commands.DriveCommands;
import frc.robot.commands.BLineAutos;
import frc.robot.commands.ShootCommand;
import frc.robot.Constants.CurrentLimitConstants;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.ModuleIO;
import frc.robot.subsystems.drive.ModuleIOSim;
import frc.robot.subsystems.drive.ModuleIOTalonFX;
import frc.robot.subsystems.VisionSubsystem;
import frc.robot.subsystems.VisionSubsystem.CameraConfig;
import frc.robot.subsystems.ConveyorSubsystem;
import frc.robot.subsystems.ShooterSubsystem;
import frc.robot.subsystems.ShooterSim;
import frc.robot.subsystems.IntakePivotSubsystem;
import frc.robot.subsystems.IntakePivotSim;

import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;
import org.littletonrobotics.junction.Logger;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation; //this is in fact needed
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
//import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
  // Subsystems
  private final Drive drive;
  @SuppressWarnings({"unused"})
  private final VisionSubsystem vision;
  private final ConveyorSubsystem conveyor = new ConveyorSubsystem();
  private final ShooterSubsystem shooter = new ShooterSubsystem(conveyor::isRunning);
  @SuppressWarnings("unused")
  private final ShooterSim shooterSimulation =
      Constants.currentMode == Constants.Mode.SIM
          ? new ShooterSim(shooter)
          : null;
  private final IntakePivotSubsystem intake = new IntakePivotSubsystem();
  @SuppressWarnings("unused")
  private final IntakePivotSim intakeSimulation =
      Constants.currentMode == Constants.Mode.SIM ? new IntakePivotSim(intake) : null;

  // Controller
  private final CommandXboxController controller = new CommandXboxController(0);
  private boolean snakeModeEnabled = false;

  // Dashboard inputs
  private final LoggedDashboardChooser<Command> autoChooser;

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    switch (Constants.currentMode) {
      case REAL:
        // Real robot, instantiate hardware IO implementations
        // ModuleIOTalonFX is intended for modules with TalonFX drive, TalonFX turn, and
        // a CANcoder
        drive =
            new Drive(
                new GyroIOPigeon2(),
                new ModuleIOTalonFX(TunerConstants.FrontLeft),
                new ModuleIOTalonFX(TunerConstants.FrontRight),
                new ModuleIOTalonFX(TunerConstants.BackLeft),
                new ModuleIOTalonFX(TunerConstants.BackRight));
        vision =
            new VisionSubsystem(
                drive::addVisionMeasurement,
                new CameraConfig(
                    Constants.VisionConstants.SHOOTER_CAMERA_NAME,
                    Constants.VisionConstants.ROBOT_TO_SHOOTER_CAMERA),
                new CameraConfig(
                    Constants.VisionConstants.LEFT_CAMERA_NAME,
                    Constants.VisionConstants.ROBOT_TO_RIGHT_CAMERA),
                new CameraConfig(
                    Constants.VisionConstants.RIGHT_CAMERA_NAME,
                    Constants.VisionConstants.ROBOT_TO_LEFT_CAMERA));
        break;

      case SIM:
        // Sim robot, instantiate physics sim IO implementations
        drive =
            new Drive(
                new GyroIO() {},
                new ModuleIOSim(TunerConstants.FrontLeft),
                new ModuleIOSim(TunerConstants.FrontRight),
                new ModuleIOSim(TunerConstants.BackLeft),
                new ModuleIOSim(TunerConstants.BackRight));
        vision = null;
        break;

      default:
        // Replayed robot, disable IO implementations
        drive =
            new Drive(
                new GyroIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {});
        vision = null;
        break;
    }

    // Set up auto routines
    autoChooser = new LoggedDashboardChooser<>("Auto Choices");
    autoChooser.addOption(
        "BLine Left Two Cycle",
        BLineAutos.twoCycle(drive, shooter, conveyor, intake, false));
    autoChooser.addOption(
        "BLine Right Two Cycle",
        BLineAutos.twoCycle(drive, shooter, conveyor, intake, true));
    
    autoChooser.addOption(
        "BLine Left Two Cycle Copy",
        BLineAutos.twoCycle(drive, shooter, conveyor, intake, false));

    SmartDashboard.putNumber(
        "Auto/Drive Supply Current Limit Amps",
        CurrentLimitConstants.DriveMotor.kAutoSupplyAmps);
    SmartDashboard.putNumber(
        "Auto/Drive Supply Lower Limit Amps",
        CurrentLimitConstants.DriveMotor.kAutoSupplyLowerAmps);
    SmartDashboard.putNumber(
        "Auto/Drive Stator Current Limit Amps",
        CurrentLimitConstants.DriveMotor.kAutoStatorAmps);

    // Set up SysId routines
    
    // Configure the button bindings
    configureButtonBindings();
  }

  /**
   * Use this method to define your button->command mappings. Buttons can be created by
   * instantiating a {@link GenericHID} or one of its subclasses ({@link
   * edu.wpi.first.wpilibj.Joystick} or {@link XboxController}), and then passing it to a {@link
   * edu.wpi.first.wpilibj2.command.button.JoystickButton}.
   */
  private void configureButtonBindings() {
    // Default command, normal field-relative drive
    drive.setDefaultCommand(
        DriveCommands.joystickDriveSnake(
            drive,
            () -> -controller.getLeftY(),
            () -> -controller.getLeftX(),
            () -> -controller.getRightX(),
            () -> snakeModeEnabled));

    // Toggle Snake Mode; it takes over rotation and points +X along the travel direction.
    SmartDashboard.putBoolean("Drive/Snake Mode Enabled", snakeModeEnabled);
    controller
        .rightBumper()
        .onTrue(
            Commands.runOnce(
                () -> {
                  snakeModeEnabled = !snakeModeEnabled;
                  SmartDashboard.putBoolean("Drive/Snake Mode Enabled", snakeModeEnabled);
                }));

    // Lock to 0° when A button is held
    controller
        .a()
        .whileTrue(
            DriveCommands.joystickDriveAtAngle(
                drive,
                () -> -controller.getLeftY(),
                () -> -controller.getLeftX(),
                () -> Rotation2d.kZero));

    // Switch to X pattern when X button is pressed
    controller.x().onTrue(Commands.runOnce(drive::stopWithX, drive));

    // Aim the robot, spin up the shooter, and feed only when both are ready.
    
    controller.rightTrigger().whileTrue(new ShootCommand(drive, shooter, conveyor, intake));
    
    //controller.y().whileTrue(new ShootCommand(drive, shooter, conveyor, intake));
    //Will unjam shooter

    // Deploy or retract the intake.
    controller.leftBumper().onTrue(intake.toggleIntake());

    // Toggle the intake rollers independently of the pivot position.
    //controller.leftTrigger().onTrue(intake.toggleRollers()); //per liam

    

    // Reset gyro to 0° when B button is pressed
    controller
        .b()
        .onTrue(
            Commands.runOnce(
                () -> {
                    snakeModeEnabled = false;
                    SmartDashboard.putBoolean("Drive/Snake Mode Enabled", false);
                    drive.resetDriveDirection();
                }, drive)
                .ignoringDisable(true));
  
  }
  

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    return autoChooser.get();
  }

  /** Prepares higher, dashboard-tunable drive current limits before autonomous begins. */
  public void prepareForAuto() {
    drive.setDriveCurrentLimits(
        SmartDashboard.getNumber(
            "Auto/Drive Supply Current Limit Amps",
            CurrentLimitConstants.DriveMotor.kAutoSupplyAmps),
        SmartDashboard.getNumber(
            "Auto/Drive Supply Lower Limit Amps",
            CurrentLimitConstants.DriveMotor.kAutoSupplyLowerAmps),
        SmartDashboard.getNumber(
            "Auto/Drive Stator Current Limit Amps",
            CurrentLimitConstants.DriveMotor.kAutoStatorAmps));
  }

  /** Restores the normal drivetrain limits outside autonomous. */
  public void restoreNormalDriveCurrentLimits() {
    drive.setDriveCurrentLimits(
        CurrentLimitConstants.DriveMotor.kSupplyAmps,
        CurrentLimitConstants.DriveMotor.kSupplyAmps,
        CurrentLimitConstants.DriveMotor.kStatorAmps);
  }

}
