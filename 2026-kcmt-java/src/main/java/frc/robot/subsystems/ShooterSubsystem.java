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
  private static final String[] MOTOR_NAMES = {"TopLeft", "BottomLeft", "BottomRight", "TopRight"};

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

  private final TunableNumber targetRps =
      new TunableNumber("Shooting/Tuning/Shooter RPS", ShooterConstants.kShooterVelocityRps);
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
  private double commandedRps = ShooterConstants.kShooterVelocityRps;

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
    runShooter(targetRps.get());
  }

  public void runShooter(double velocityRps) {
    running = true;
    commandedRps = velocityRps;
    commandVelocity();
  }

  public void stopShooter() {
    running = false;
    leader.stopMotor();
  }

  public boolean isAtTargetSpeed() {
    return running && Math.abs(getVelocityRps() - commandedRps) <= readyTolerance.get();
  }

  public double getVelocityRps() {
    return leader.getVelocity().getValueAsDouble();
  }

  public double getVelocityErrorRps() {
    return Math.abs(getVelocityRps() - commandedRps);
  }

  /** Returns the active motor-speed setpoint for tuning and logging. */
  public double getCommandedRps() {
    return commandedRps;
  }

  /** Returns the live dashboard value used to tune hub shots. */
  public double getTuningTargetRps() {
    return targetRps.get();
  }

  @Override
  public void periodic() {
    updateTuning();
    if (running) commandVelocity();

    double velocity = getVelocityRps();
    SmartDashboard.putNumber("Shooter/Leader Velocity RPS", velocity);
    SmartDashboard.putNumber("Shooter/Drum Velocity RPS", velocity / ShooterConstants.kMotorToDrumRatio);
    SmartDashboard.putNumber("Shooter/Commanded RPS", commandedRps);
    Logger.recordOutput("Shooter/Running", running);
    Logger.recordOutput("Shooter/TargetRPS", commandedRps);
    Logger.recordOutput("Shooter/LeaderVelocityRPS", velocity);
    Logger.recordOutput("Shooter/DrumVelocityRPS", velocity / ShooterConstants.kMotorToDrumRatio);
    Logger.recordOutput("Shooter/AtTargetSpeed", isAtTargetSpeed());

    double totalStatorCurrentAmps = 0.0;
    double totalSupplyCurrentAmps = 0.0;
    for (int i = 0; i < motors.length; i++) {
      double statorCurrentAmps = motors[i].getStatorCurrent().getValueAsDouble();
      double supplyCurrentAmps = motors[i].getSupplyCurrent().getValueAsDouble();
      Logger.recordOutput(
          "Shooter/Current/" + MOTOR_NAMES[i] + "/StatorAmps", statorCurrentAmps);
      Logger.recordOutput(
          "Shooter/Current/" + MOTOR_NAMES[i] + "/SupplyAmps", supplyCurrentAmps);
      totalStatorCurrentAmps += statorCurrentAmps;
      totalSupplyCurrentAmps += supplyCurrentAmps;
    }
    Logger.recordOutput("Shooter/Current/TotalStatorAmps", totalStatorCurrentAmps);
    Logger.recordOutput("Shooter/Current/TotalSupplyAmps", totalSupplyCurrentAmps);
  }

  private void commandVelocity() {
    leader.setControl(velocityRequest.withVelocity(commandedRps));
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

  record ModelInputs(boolean running, double target) {}

  TalonFX getLeaderMotor() { return leader; }
  ModelInputs getModelInputs() {
    return new ModelInputs(running, commandedRps);
  }
}
