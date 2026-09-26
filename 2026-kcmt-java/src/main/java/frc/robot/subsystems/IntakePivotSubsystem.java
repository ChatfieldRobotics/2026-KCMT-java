package frc.robot.subsystems;

import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Configs.IntakePivotConfigs;
import frc.robot.Constants.CanConstants;
import frc.robot.Constants.IntakeConstants;
import org.littletonrobotics.junction.Logger;

public class IntakePivotSubsystem extends SubsystemBase {
  private final TalonFX intakePivot = new TalonFX(CanConstants.kIntakePivotKraken);
  private final TalonFX leftIntakeRoller = new TalonFX(CanConstants.kLeftIntakeRoller);
  private final TalonFX rightIntakeRoller = new TalonFX(CanConstants.kRightIntakeRoller);

  private final Follower rightRollerFollower =
      new Follower(CanConstants.kLeftIntakeRoller, MotorAlignmentValue.Opposed);

  private boolean intakeExtended = false;
  private double pivotTargetRotations = IntakeConstants.kRetractedPositionRotations;
  private double simulatedPivotPositionRotations = IntakeConstants.kRetractedPositionRotations;
  private double rollerCommandedVolts = 0.0;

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
          if (intakeExtended) {
            retractIntake();
          } else {
            extendIntake();
          }
        },
        this);
  }

  /** Extends the intake and runs its rollers. */
  public void extendIntake() {
    intakeExtended = true;
    pivotTargetRotations = IntakeConstants.kExtendedPositionRotations;
    rollerCommandedVolts = IntakeConstants.kRollerVoltage;
    intakePivot.setControl(
        new MotionMagicTorqueCurrentFOC(pivotTargetRotations));
    leftIntakeRoller.setControl(new VoltageOut(rollerCommandedVolts));
  }

  /** Retracts the intake and stops its rollers. */
  public void retractIntake() {
    intakeExtended = false;
    pivotTargetRotations = IntakeConstants.kRetractedPositionRotations;
    rollerCommandedVolts = 0.0;
    intakePivot.setControl(
        new MotionMagicTorqueCurrentFOC(pivotTargetRotations));
    leftIntakeRoller.stopMotor();
  }

  /** Returns whether the pivot has reached its retracted position. */
  public boolean isRetracted() {
    return Math.abs(getPivotPositionRotations() - IntakeConstants.kRetractedPositionRotations)
        <= IntakeConstants.kPivotPositionToleranceRotations;
  }

  @Override
  public void periodic() {
    if (RobotBase.isSimulation()) {
      double maximumStep = IntakeConstants.kSimPivotVelocityRotationsPerSecond * 0.02;
      simulatedPivotPositionRotations +=
          MathUtil.clamp(
              pivotTargetRotations - simulatedPivotPositionRotations,
              -maximumStep,
              maximumStep);
    }

    double pivotPositionRotations = getPivotPositionRotations();
    Logger.recordOutput("Intake/Extended", intakeExtended);
    Logger.recordOutput("Intake/PivotPositionRotations", pivotPositionRotations);
    Logger.recordOutput("Intake/PivotTargetRotations", pivotTargetRotations);
    Logger.recordOutput("Intake/RollerLeftCommandedVolts", rollerCommandedVolts);
    Logger.recordOutput("Intake/RollerRightCommandedVolts", -rollerCommandedVolts);

    // The component model was exported with the intake extended, so zero rotation represents the
    // extended state. Component 1 is fixed and remains at the robot origin.
    double intakeAngleFromAssetDefaultRadians =
        (pivotPositionRotations - IntakeConstants.kExtendedPositionRotations)
            * 2.0
            * Math.PI;
    Logger.recordOutput(
        "Mechanisms/ComponentPoses",
        new Pose3d[] {
          new Pose3d(
              IntakeConstants.kAssetPivotXMeters,
              IntakeConstants.kAssetPivotYMeters,
              IntakeConstants.kAssetPivotZMeters,
              new Rotation3d(0.0, intakeAngleFromAssetDefaultRadians, 0.0)),
          Pose3d.kZero
        });
  }

  private double getPivotPositionRotations() {
    return RobotBase.isSimulation()
        ? simulatedPivotPositionRotations
        : intakePivot.getPosition().getValueAsDouble();
  }
}
