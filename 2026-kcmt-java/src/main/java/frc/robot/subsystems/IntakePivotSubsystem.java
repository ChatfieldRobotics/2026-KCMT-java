package frc.robot.subsystems;

import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Configs.IntakePivotConfigs;
import frc.robot.Constants.CANConstants;
import frc.robot.Constants.IntakeConstants;
import org.littletonrobotics.junction.Logger;

/** Controls the intake's retracted/extended pivot positions and paired rollers. */
public class IntakePivotSubsystem extends SubsystemBase {
  private enum Position { RETRACTED, AGITATING, EXTENDED }

  private final TalonFX pivot = new TalonFX(CANConstants.kIntakePivotKraken);
  private final TalonFX leftRoller = new TalonFX(CANConstants.kLeftIntakeRoller);
  private final TalonFX rightRoller = new TalonFX(CANConstants.kRightIntakeRoller);
  private final MotionMagicTorqueCurrentFOC positionRequest = new MotionMagicTorqueCurrentFOC(0.0);
  private Position targetPosition;
  private double rollerVolts;

  public IntakePivotSubsystem() {
    pivot.getConfigurator().apply(IntakePivotConfigs.intakePivotMotorConfig);
    leftRoller.getConfigurator().apply(IntakePivotConfigs.intakeMotorConfig);
    rightRoller.getConfigurator().apply(IntakePivotConfigs.intakeMotorConfig);
    pivot.setNeutralMode(NeutralModeValue.Coast);
    leftRoller.setNeutralMode(NeutralModeValue.Coast);
    rightRoller.setNeutralMode(NeutralModeValue.Coast);
    rightRoller.setControl(
        new Follower(CANConstants.kLeftIntakeRoller, MotorAlignmentValue.Opposed));

    double position = getPivotPosition();
    targetPosition =
        Math.abs(position - IntakeConstants.kExtendedPositionRotations)
                < Math.abs(position - IntakeConstants.kRetractedPositionRotations)
        ? Position.EXTENDED
        : Position.RETRACTED;
  }

  public Command toggleIntake() {
    return Commands.runOnce(
        () -> setPosition(targetPosition == Position.EXTENDED
            ? Position.RETRACTED : Position.EXTENDED),
        this);
  }

  public void extendIntake() {
    setPosition(Position.EXTENDED);
  }

  public void retractIntake() {
    setPosition(Position.RETRACTED);
  }

  public Command toggleRollers() {
    return Commands.runOnce(
        () -> {
          if (rollerVolts == 0.0) {
            runRollers();
          } else {
            stopRollers();
          }
        },
        this);
  }

  public void agitateIntake() {
    setPosition(Position.AGITATING);
  }

  private void setPosition(Position position) {
    targetPosition = position;
    commandPivot();
    synchronizeRollersWithPosition();
  }

  public void runRollers() {
    rollerVolts = IntakeConstants.kRollerVoltage;
    leftRoller.setControl(new VoltageOut(rollerVolts).withEnableFOC(true));
  }

  public void stopRollers() {
    rollerVolts = 0.0;
    leftRoller.stopMotor();
  }

  public boolean isAtTargetPosition() {
    return Math.abs(getPivotPosition() - getTargetPosition())
        <= IntakeConstants.kPivotPositionToleranceRotations;
  }

  @Override
  public void periodic() {
    commandPivot();
    double target = getTargetPosition();
    logState(target);
  }

  private void synchronizeRollersWithPosition() {
    if (targetPosition == Position.EXTENDED && rollerVolts == 0.0) {
      runRollers();
    } else if (targetPosition == Position.RETRACTED && rollerVolts != 0.0) {
      stopRollers();
    }
  }

  private void commandPivot() {
    pivot.setControl(positionRequest.withPosition(getTargetPosition()));
  }

  double getTargetPosition() {
    return switch (targetPosition) {
      case RETRACTED -> IntakeConstants.kRetractedPositionRotations;
      case AGITATING -> IntakeConstants.kAgitationPositionRotations;
      case EXTENDED -> IntakeConstants.kExtendedPositionRotations;
    };
  }

  private double getPivotPosition() {
    return pivot.getPosition().getValueAsDouble();
  }

  TalonFX getPivotMotor() {
    return pivot;
  }

  double getCruiseVelocity() {
    return IntakePivotConfigs.motionMagicConfigs.MotionMagicCruiseVelocity;
  }

  double getAcceleration() {
    return IntakePivotConfigs.motionMagicConfigs.MotionMagicAcceleration;
  }

  double getJerk() {
    return IntakePivotConfigs.motionMagicConfigs.MotionMagicJerk;
  }

  private void logState(double target) {
    double position = getPivotPosition();
    Logger.recordOutput("Intake/Extended", targetPosition == Position.EXTENDED);
    Logger.recordOutput("Intake/PivotPositionRotations", position);
    Logger.recordOutput("Intake/PivotTargetRotations", target);
    Logger.recordOutput("Intake/RollerLeftCommandedVolts", rollerVolts);
    Logger.recordOutput("Intake/RollerRightCommandedVolts", -rollerVolts);

    double assetAngle =
        (position - IntakeConstants.kExtendedPositionRotations) * 2.0 * Math.PI;
    Logger.recordOutput(
        "Mechanisms/ComponentPoses",
        new Pose3d[] {
          new Pose3d(
              IntakeConstants.kAssetPivotXMeters,
              IntakeConstants.kAssetPivotYMeters,
              IntakeConstants.kAssetPivotZMeters,
              new Rotation3d(0.0, assetAngle, 0.0)),
          Pose3d.kZero
        });
  }
}
