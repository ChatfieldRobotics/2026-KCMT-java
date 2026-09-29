package frc.robot.subsystems;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Configs.ShooterConfigs;
import frc.robot.Constants.CANConstants;
import frc.robot.Constants.ShooterConstants;
import frc.robot.util.TunableNumber;
import org.littletonrobotics.junction.Logger;

/** Controls the four shooter motors as one velocity-controlled flywheel. */
public class ShooterSubsystem extends SubsystemBase {
  private final TalonFX leader = new TalonFX(CANConstants.kShooterTopLeft);
  private final TalonFX[] motors = {
    leader,
    new TalonFX(CANConstants.kShooterBottomLeft),
    new TalonFX(CANConstants.kShooterBottomRight),
    new TalonFX(CANConstants.kShooterTopRight)
  };
  private final VelocityTorqueCurrentFOC velocityRequest = new VelocityTorqueCurrentFOC(0.0);
  private final Slot0Configs gains = ShooterConfigs.shooterSlot0;
  private final CurrentLimitsConfigs limits = ShooterConfigs.rollerConfig.CurrentLimits;

  private final TunableNumber targetRps = tune("Target RPS", ShooterConstants.kShooterVelocityRps);
  private final TunableNumber kS = tune("TorqueCurrentFOC/kS", gains.kS);
  private final TunableNumber kV = tune("TorqueCurrentFOC/kV", gains.kV);
  private final TunableNumber kP = tune("TorqueCurrentFOC/kP", gains.kP);
  private final TunableNumber kI = tune("TorqueCurrentFOC/kI", gains.kI);
  private final TunableNumber kD = tune("TorqueCurrentFOC/kD", gains.kD);
  private final TunableNumber readyTolerance = tune(
      "Ready Tolerance RPS", ShooterConstants.kMinimumAcceptableClosedLoopErrorRps);
  private final TunableNumber statorLimit = tune("Current Limits/Stator Amps", limits.StatorCurrentLimit);
  private final TunableNumber supplyLimit = tune("Current Limits/Supply Amps", limits.SupplyCurrentLimit);
  private final TunableNumber supplyLowerLimit = tune(
      "Current Limits/Supply Lower Amps", limits.SupplyCurrentLowerLimit);
  private final TunableNumber supplyLowerTime = tune(
      "Current Limits/Supply Lower Time Seconds", limits.SupplyCurrentLowerTime);

  private boolean running;

  public ShooterSubsystem() {
    for (TalonFX motor : motors) {
      motor.getConfigurator().apply(ShooterConfigs.rollerConfig);
      motor.setNeutralMode(NeutralModeValue.Coast);
    }
    motors[1].setControl(new Follower(leader.getDeviceID(), MotorAlignmentValue.Aligned));
    motors[2].setControl(new Follower(leader.getDeviceID(), MotorAlignmentValue.Opposed));
    motors[3].setControl(new Follower(leader.getDeviceID(), MotorAlignmentValue.Opposed));
  }

  private TunableNumber tune(String name, double value) {
    return new TunableNumber("Shooter/" + name, value);
  }

  public void runShooter() {
    running = true;
    commandVelocity();
  }

  public void stopShooter() {
    running = false;
    leader.stopMotor();
  }

  public boolean isAtTargetSpeed() {
    return running && Math.abs(getVelocityRps() - targetRps.get()) <= readyTolerance.get();
  }

  public double getVelocityRps() {
    return leader.getVelocity().getValueAsDouble();
  }

  public double getVelocityErrorRps() {
    return Math.abs(getVelocityRps() - targetRps.get());
  }

  @Override
  public void periodic() {
    updateTuning();
    if (running) commandVelocity();

    double velocity = getVelocityRps();
    SmartDashboard.putNumber("Shooter/Leader Velocity RPS", velocity);
    SmartDashboard.putNumber("Shooter/Drum Velocity RPS", velocity / ShooterConstants.kMotorToDrumRatio);
    Logger.recordOutput("Shooter/Running", running);
    Logger.recordOutput("Shooter/TargetRPS", targetRps.get());
    Logger.recordOutput("Shooter/LeaderVelocityRPS", velocity);
    Logger.recordOutput("Shooter/DrumVelocityRPS", velocity / ShooterConstants.kMotorToDrumRatio);
    Logger.recordOutput("Shooter/AtTargetSpeed", isAtTargetSpeed());
  }

  private void commandVelocity() {
    leader.setControl(velocityRequest.withVelocity(targetRps.get()));
  }

  private void updateTuning() {
    TunableNumber.ifChanged(() -> {
      gains.kS = kS.get(); gains.kV = kV.get(); gains.kP = kP.get();
      gains.kI = kI.get(); gains.kD = kD.get();
      applyToAll(gains);
    }, kS, kV, kP, kI, kD);

    TunableNumber.ifChanged(() -> {
      limits.StatorCurrentLimit = statorLimit.get();
      limits.SupplyCurrentLimit = supplyLimit.get();
      limits.SupplyCurrentLowerLimit = supplyLowerLimit.get();
      limits.SupplyCurrentLowerTime = supplyLowerTime.get();
      applyToAll(limits);
    }, statorLimit, supplyLimit, supplyLowerLimit, supplyLowerTime);
  }

  private void applyToAll(Slot0Configs config) {
    for (TalonFX motor : motors) motor.getConfigurator().apply(config);
  }

  private void applyToAll(CurrentLimitsConfigs config) {
    for (TalonFX motor : motors) motor.getConfigurator().apply(config);
  }

  record ModelInputs(
      boolean running, double target, double kS, double kV, double kP, double kI, double kD,
      double statorLimit, double supplyLimit, double supplyLowerLimit, double supplyLowerTime) {}

  TalonFX getLeaderMotor() { return leader; }
  ModelInputs getModelInputs() {
    return new ModelInputs(
        running, targetRps.get(), kS.get(), kV.get(), kP.get(), kI.get(), kD.get(),
        statorLimit.get(), supplyLimit.get(), supplyLowerLimit.get(), supplyLowerTime.get());
  }
}
