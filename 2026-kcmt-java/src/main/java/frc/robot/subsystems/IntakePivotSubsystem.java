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
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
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

  private boolean intakeExtended;
  private double pivotTargetRotations;
  private double simulatedPivotPositionRotations = IntakeConstants.kRetractedPositionRotations;
  private double rollerCommandedVolts = 0.0;
  private double kG = IntakePivotConfigs.intakePivotSlot0.kG;
  private double kS = IntakePivotConfigs.intakePivotSlot0.kS;
  private double kV = IntakePivotConfigs.intakePivotSlot0.kV;
  private double kA = IntakePivotConfigs.intakePivotSlot0.kA;
  private double kP = IntakePivotConfigs.intakePivotSlot0.kP;
  private double kI = IntakePivotConfigs.intakePivotSlot0.kI;
  private double kD = IntakePivotConfigs.intakePivotSlot0.kD;

  public IntakePivotSubsystem() {
    intakePivot.setNeutralMode(NeutralModeValue.Coast);
    leftIntakeRoller.setNeutralMode(NeutralModeValue.Coast);
    rightIntakeRoller.setNeutralMode(NeutralModeValue.Coast);

    intakePivot.getConfigurator().apply(IntakePivotConfigs.intakePivotMotorConfig);
    leftIntakeRoller.getConfigurator().apply(IntakePivotConfigs.intakeMotorConfig);
    rightIntakeRoller.getConfigurator().apply(IntakePivotConfigs.intakeMotorConfig);

    // The TalonFX integrated sensor retains its position across code deploys and enable/disable.
    // It resets when the motor controller loses power, so do not overwrite it during startup.
    double rememberedPosition = getPivotPositionRotations();
    pivotTargetRotations = rememberedPosition;
    intakeExtended =
        Math.abs(rememberedPosition - IntakeConstants.kExtendedPositionRotations)
            < Math.abs(rememberedPosition - IntakeConstants.kRetractedPositionRotations);
    rightIntakeRoller.setControl(rightRollerFollower);

    SmartDashboard.putNumber("Intake/Pivot/kG", kG);
    SmartDashboard.putNumber("Intake/Pivot/kS", kS);
    SmartDashboard.putNumber("Intake/Pivot/kV", kV);
    SmartDashboard.putNumber("Intake/Pivot/kA", kA);
    SmartDashboard.putNumber("Intake/Pivot/kP", kP);
    SmartDashboard.putNumber("Intake/Pivot/kI", kI);
    SmartDashboard.putNumber("Intake/Pivot/kD", kD);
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

  /** Toggles the intake rollers on or off. */
  public Command toggleRollers() {
    return Commands.runOnce(
        () -> {
          if (rollerCommandedVolts == 0.0) {
            runRollers();
          } else {
            stopRollers();
          }
        },
        this);
  }

  /** Extends the intake pivot. */
  public void extendIntake() {
    intakeExtended = true;
    pivotTargetRotations = IntakeConstants.kExtendedPositionRotations;
    intakePivot.setControl(
        new MotionMagicTorqueCurrentFOC(pivotTargetRotations));
  }

  /** Retracts the intake pivot. */
  public void retractIntake() {
    intakeExtended = false;
    pivotTargetRotations = IntakeConstants.kRetractedPositionRotations;
    intakePivot.setControl(
        new MotionMagicTorqueCurrentFOC(pivotTargetRotations));
  }

  /** Raises the intake to 45 degrees as the first stage of hopper agitation. */
  public void raiseIntakeForAgitation() {
    intakeExtended = false;
    pivotTargetRotations = IntakeConstants.kAgitationPositionRotations;
    intakePivot.setControl(
        new MotionMagicTorqueCurrentFOC(pivotTargetRotations));
  }

  public void runRollers() {
    rollerCommandedVolts = IntakeConstants.kRollerVoltage;
    leftIntakeRoller.setControl(new VoltageOut(rollerCommandedVolts).withEnableFOC(true));
  }

  public void stopRollers() {
    rollerCommandedVolts = 0.0;
    leftIntakeRoller.stopMotor();
  }

  /** Returns whether the pivot has reached its retracted position. */
  public boolean isRetracted() {
    return Math.abs(getPivotPositionRotations() - IntakeConstants.kRetractedPositionRotations)
        <= IntakeConstants.kPivotPositionToleranceRotations;
  }

  @Override
  public void periodic() {
    updatePivotGains();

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
    Logger.recordOutput("Intake/Pivot/MeasuredPositionRotations", pivotPositionRotations);
    Logger.recordOutput("Intake/Pivot/RequestedPositionRotations", pivotTargetRotations);
    Logger.recordOutput("Intake/Pivot/Gains/kG", kG);
    Logger.recordOutput("Intake/Pivot/Gains/kS", kS);
    Logger.recordOutput("Intake/Pivot/Gains/kV", kV);
    Logger.recordOutput("Intake/Pivot/Gains/kA", kA);
    Logger.recordOutput("Intake/Pivot/Gains/kP", kP);
    Logger.recordOutput("Intake/Pivot/Gains/kI", kI);
    Logger.recordOutput("Intake/Pivot/Gains/kD", kD);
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

  private void updatePivotGains() {
    double newKG = SmartDashboard.getNumber("Intake/Pivot/kG", kG);
    double newKS = SmartDashboard.getNumber("Intake/Pivot/kS", kS);
    double newKV = SmartDashboard.getNumber("Intake/Pivot/kV", kV);
    double newKA = SmartDashboard.getNumber("Intake/Pivot/kA", kA);
    double newKP = SmartDashboard.getNumber("Intake/Pivot/kP", kP);
    double newKI = SmartDashboard.getNumber("Intake/Pivot/kI", kI);
    double newKD = SmartDashboard.getNumber("Intake/Pivot/kD", kD);

    if (newKG != kG
        || newKS != kS
        || newKV != kV
        || newKA != kA
        || newKP != kP
        || newKI != kI
        || newKD != kD) {
      kG = newKG;
      kS = newKS;
      kV = newKV;
      kA = newKA;
      kP = newKP;
      kI = newKI;
      kD = newKD;

      IntakePivotConfigs.intakePivotSlot0.kG = kG;
      IntakePivotConfigs.intakePivotSlot0.kS = kS;
      IntakePivotConfigs.intakePivotSlot0.kV = kV;
      IntakePivotConfigs.intakePivotSlot0.kA = kA;
      IntakePivotConfigs.intakePivotSlot0.kP = kP;
      IntakePivotConfigs.intakePivotSlot0.kI = kI;
      IntakePivotConfigs.intakePivotSlot0.kD = kD;
      intakePivot.getConfigurator().apply(IntakePivotConfigs.intakePivotSlot0);

      // Republish the accepted values so NT clients show exactly what is active.
      SmartDashboard.putNumber("Intake/Pivot/kG", kG);
      SmartDashboard.putNumber("Intake/Pivot/kS", kS);
      SmartDashboard.putNumber("Intake/Pivot/kV", kV);
      SmartDashboard.putNumber("Intake/Pivot/kA", kA);
      SmartDashboard.putNumber("Intake/Pivot/kP", kP);
      SmartDashboard.putNumber("Intake/Pivot/kI", kI);
      SmartDashboard.putNumber("Intake/Pivot/kD", kD);
    }
  }

  private double getPivotPositionRotations() {
    return RobotBase.isSimulation()
        ? simulatedPivotPositionRotations
        : intakePivot.getPosition().getValueAsDouble();
  }
}
