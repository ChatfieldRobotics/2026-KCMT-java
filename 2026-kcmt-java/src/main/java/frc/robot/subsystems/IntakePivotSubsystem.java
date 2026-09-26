package frc.robot.subsystems;

import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Configs.IntakePivotConfigs;
import frc.robot.Constants.CanConstants;
import frc.robot.Constants.IntakeConstants;

public class IntakePivotSubsystem extends SubsystemBase {
  private final TalonFX intakePivot = new TalonFX(CanConstants.kIntakePivotKraken);
  private final TalonFX leftIntakeRoller = new TalonFX(CanConstants.kLeftIntakeRoller);
  private final TalonFX rightIntakeRoller = new TalonFX(CanConstants.kRightIntakeRoller);

  private final Follower rightRollerFollower =
      new Follower(CanConstants.kLeftIntakeRoller, MotorAlignmentValue.Opposed);

  private boolean intakeExtended = false;

  public IntakePivotSubsystem() {
    intakePivot.setNeutralMode(NeutralModeValue.Coast);
    leftIntakeRoller.setNeutralMode(NeutralModeValue.Coast);
    rightIntakeRoller.setNeutralMode(NeutralModeValue.Coast);

    intakePivot.getConfigurator().apply(IntakePivotConfigs.intakePivotMotorConfig);
    leftIntakeRoller.getConfigurator().apply(IntakePivotConfigs.intakeMotorConfig);
    rightIntakeRoller.getConfigurator().apply(IntakePivotConfigs.intakeMotorConfig);

    // The intake is physically at its zero position whenever the robot powers on.
    intakePivot.setPosition(IntakeConstants.kRetractedPositionRotations);
    rightIntakeRoller.setControl(rightRollerFollower);
  }

  /** Toggles between retracted/stopped and extended/intaking. */
  public Command toggleIntake() {
    return Commands.runOnce(
        () -> {
          intakeExtended = !intakeExtended;

          if (intakeExtended) {
            intakePivot.setControl(
                new MotionMagicTorqueCurrentFOC(IntakeConstants.kExtendedPositionRotations));
            leftIntakeRoller.setControl(new VelocityVoltage(IntakeConstants.kRollerSpeedRps));
          } else {
            intakePivot.setControl(
                new MotionMagicTorqueCurrentFOC(IntakeConstants.kRetractedPositionRotations));
            leftIntakeRoller.stopMotor();
          }
        },
        this);
  }
}
