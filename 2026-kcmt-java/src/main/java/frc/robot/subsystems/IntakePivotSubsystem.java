package frc.robot.subsystems;

import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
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
import frc.robot.Constants.CanConstants;
import frc.robot.Constants.IntakeConstants;
import frc.robot.util.TunableNumber;
import org.littletonrobotics.junction.Logger;

/** Controls the intake's retracted/extended pivot positions and paired rollers. */
public class IntakePivotSubsystem extends SubsystemBase {
  private enum Position { RETRACTED, EXTENDED }

  private final TalonFX pivot = new TalonFX(CanConstants.kIntakePivotKraken);
  private final TalonFX leftRoller = new TalonFX(CanConstants.kLeftIntakeRoller);
  private final TalonFX rightRoller = new TalonFX(CanConstants.kRightIntakeRoller);
  private final MotionMagicTorqueCurrentFOC positionRequest = new MotionMagicTorqueCurrentFOC(0.0);
  private final Slot0Configs gains = IntakePivotConfigs.intakePivotSlot0;
  private final MotionMagicConfigs motion = IntakePivotConfigs.motionMagicConfigs;

  private final TunableNumber kG = tune("kG", gains.kG);
  private final TunableNumber kS = tune("kS", gains.kS);
  private final TunableNumber kV = tune("kV", gains.kV);
  private final TunableNumber kA = tune("kA", gains.kA);
  private final TunableNumber kP = tune("kP", gains.kP);
  private final TunableNumber kI = tune("kI", gains.kI);
  private final TunableNumber kD = tune("kD", gains.kD);
  private final TunableNumber retracted = tune(
      "Retracted Position Rotations", IntakeConstants.kRetractedPositionRotations);
  private final TunableNumber extended = tune(
      "Extended Position Rotations", IntakeConstants.kExtendedPositionRotations);
  private final TunableNumber cruiseVelocity = tune(
      "MotionMagic Cruise Velocity RPS", motion.MotionMagicCruiseVelocity);
  private final TunableNumber acceleration = tune(
      "MotionMagic Acceleration RPS2", motion.MotionMagicAcceleration);
  private final TunableNumber jerk = tune("MotionMagic Jerk RPS3", motion.MotionMagicJerk);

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
        new Follower(CanConstants.kLeftIntakeRoller, MotorAlignmentValue.Opposed));

    double position = getPivotPosition();
    targetPosition = Math.abs(position - extended.get()) < Math.abs(position - retracted.get())
        ? Position.EXTENDED
        : Position.RETRACTED;
  }

  private TunableNumber tune(String name, double value) {
    return new TunableNumber("Intake/Pivot/" + name, value);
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

  public boolean isRetracted() {
    return Math.abs(getPivotPosition() - retracted.get())
        <= IntakeConstants.kPivotPositionToleranceRotations;
  }

  @Override
  public void periodic() {
    updateTuning();
    commandPivot();
    synchronizeRollersWithPosition();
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

  private void updateTuning() {
    TunableNumber.ifChanged(() -> {
      gains.kG = kG.get(); gains.kS = kS.get(); gains.kV = kV.get(); gains.kA = kA.get();
      gains.kP = kP.get(); gains.kI = kI.get(); gains.kD = kD.get();
      pivot.getConfigurator().apply(gains);
    }, kG, kS, kV, kA, kP, kI, kD);

    TunableNumber.ifChanged(() -> {
      gains.GravityArmPositionOffset = 0.5 - extended.get();
      pivot.getConfigurator().apply(gains);
    }, extended);

    TunableNumber.ifChanged(() -> {
      motion.MotionMagicCruiseVelocity = cruiseVelocity.get();
      motion.MotionMagicAcceleration = acceleration.get();
      motion.MotionMagicJerk = jerk.get();
      pivot.getConfigurator().apply(motion);
    }, cruiseVelocity, acceleration, jerk);
  }

  private void commandPivot() {
    pivot.setControl(positionRequest.withPosition(getTargetPosition()));
  }

  double getTargetPosition() {
    return targetPosition == Position.EXTENDED ? extended.get() : retracted.get();
  }

  private double getPivotPosition() {
    return pivot.getPosition().getValueAsDouble();
  }

  TalonFX getPivotMotor() {
    return pivot;
  }

  double getCruiseVelocity() {
    return cruiseVelocity.get();
  }

  double getAcceleration() {
    return acceleration.get();
  }

  double getJerk() {
    return jerk.get();
  }

  private void logState(double target) {
    double position = getPivotPosition();
    Logger.recordOutput("Intake/Extended", targetPosition == Position.EXTENDED);
    Logger.recordOutput("Intake/PivotPositionRotations", position);
    Logger.recordOutput("Intake/PivotTargetRotations", target);
    Logger.recordOutput("Intake/RollerLeftCommandedVolts", rollerVolts);
    Logger.recordOutput("Intake/RollerRightCommandedVolts", -rollerVolts);

    double assetAngle = (position - extended.get()) * 2.0 * Math.PI;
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
