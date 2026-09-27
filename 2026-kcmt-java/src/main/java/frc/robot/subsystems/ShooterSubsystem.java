package frc.robot.subsystems;

import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Configs.ShooterConfigs;
import frc.robot.Constants.CanConstants;
import frc.robot.Constants.ShooterConstants;
import org.littletonrobotics.junction.Logger;

/** Controls the four Kraken X60 shooter motors as one flywheel group. */
public class ShooterSubsystem extends SubsystemBase {
  private final TalonFX shooterTopLeft = new TalonFX(CanConstants.kShooterTopLeft);
  private final TalonFX shooterBottomLeft = new TalonFX(CanConstants.kShooterBottomLeft);
  private final TalonFX shooterBottomRight = new TalonFX(CanConstants.kShooterBottomRight);
  private final TalonFX shooterTopRight = new TalonFX(CanConstants.kShooterTopRight);

  private final VelocityTorqueCurrentFOC velocityRequest =
      new VelocityTorqueCurrentFOC(ShooterConstants.kShooterVelocityRps);
  private final Follower leftFollowerRequest =
      new Follower(CanConstants.kShooterTopLeft, MotorAlignmentValue.Aligned);
  private final Follower rightFollowerRequest =
      new Follower(CanConstants.kShooterTopLeft, MotorAlignmentValue.Opposed);
  private double targetRps = ShooterConstants.kShooterVelocityRps;
  private double kS = ShooterConfigs.shooterSlot0.kS;
  private double kV = ShooterConfigs.shooterSlot0.kV;
  private double kP = ShooterConfigs.shooterSlot0.kP;
  private double kI = ShooterConfigs.shooterSlot0.kI;
  private double kD = ShooterConfigs.shooterSlot0.kD;
  private boolean running = false;
  private double simulatedVelocityRps = 0.0;

  public ShooterSubsystem() {
    configureMotor(shooterTopLeft);
    configureMotor(shooterBottomLeft);
    configureMotor(shooterBottomRight);
    configureMotor(shooterTopRight);

    shooterBottomLeft.setControl(leftFollowerRequest);
    shooterBottomRight.setControl(rightFollowerRequest);
    shooterTopRight.setControl(rightFollowerRequest);

    publishConstants();
  }

  private void configureMotor(TalonFX motor) {
    motor.getConfigurator().apply(ShooterConfigs.rollerConfig);
    motor.setNeutralMode(NeutralModeValue.Coast);
  }

  private void publishConstants() {
    SmartDashboard.putNumber("Shooter/Target RPS", ShooterConstants.kShooterVelocityRps);
    SmartDashboard.putNumber("Shooter/TorqueCurrentFOC/kS", ShooterConfigs.shooterSlot0.kS);
    SmartDashboard.putNumber("Shooter/TorqueCurrentFOC/kV", ShooterConfigs.shooterSlot0.kV);
    SmartDashboard.putNumber("Shooter/TorqueCurrentFOC/kP", ShooterConfigs.shooterSlot0.kP);
    SmartDashboard.putNumber("Shooter/TorqueCurrentFOC/kI", ShooterConfigs.shooterSlot0.kI);
    SmartDashboard.putNumber("Shooter/TorqueCurrentFOC/kD", ShooterConfigs.shooterSlot0.kD);
  }

  /** Starts the top-left leader at -85 RPS. The other three motors follow it. */
  public void runShooter() {
    running = true;
    shooterTopLeft.setControl(velocityRequest.withVelocity(targetRps));
  }

  public void stopShooter() {
    running = false;
    shooterTopLeft.stopMotor();
  }

  public boolean isAtTargetSpeed() {
    return running
        && Math.abs(getVelocityRps() - targetRps)
        <= ShooterConstants.kMinimumAcceptableClosedLoopErrorRps;
  }

  public Command startShooter() {
    return Commands.runOnce(this::runShooter, this);
  }

  public Command disableShooter() {
    return Commands.runOnce(this::stopShooter, this);
  }

  @Override
  public void periodic() {
    targetRps = SmartDashboard.getNumber("Shooter/Target RPS", targetRps);

    double newKS = SmartDashboard.getNumber("Shooter/TorqueCurrentFOC/kS", kS);
    double newKV = SmartDashboard.getNumber("Shooter/TorqueCurrentFOC/kV", kV);
    double newKP = SmartDashboard.getNumber("Shooter/TorqueCurrentFOC/kP", kP);
    double newKI = SmartDashboard.getNumber("Shooter/TorqueCurrentFOC/kI", kI);
    double newKD = SmartDashboard.getNumber("Shooter/TorqueCurrentFOC/kD", kD);
    if (newKS != kS || newKV != kV || newKP != kP || newKI != kI || newKD != kD) {
      kS = newKS;
      kV = newKV;
      kP = newKP;
      kI = newKI;
      kD = newKD;
      ShooterConfigs.shooterSlot0.kS = kS;
      ShooterConfigs.shooterSlot0.kV = kV;
      ShooterConfigs.shooterSlot0.kP = kP;
      ShooterConfigs.shooterSlot0.kI = kI;
      ShooterConfigs.shooterSlot0.kD = kD;
      shooterTopLeft.getConfigurator().apply(ShooterConfigs.shooterSlot0);
      shooterBottomLeft.getConfigurator().apply(ShooterConfigs.shooterSlot0);
      shooterBottomRight.getConfigurator().apply(ShooterConfigs.shooterSlot0);
      shooterTopRight.getConfigurator().apply(ShooterConfigs.shooterSlot0);
    }

    if (running) {
      shooterTopLeft.setControl(velocityRequest.withVelocity(targetRps));
    }

    if (RobotBase.isSimulation()) {
      double simulatedTargetRps = running ? targetRps : 0.0;
      double maximumStep = ShooterConstants.kSimShooterAccelerationRpsPerSecond * 0.02;
      simulatedVelocityRps +=
          MathUtil.clamp(
              simulatedTargetRps - simulatedVelocityRps, -maximumStep, maximumStep);
    }

    double velocityRps = getVelocityRps();
    boolean ready = isAtTargetSpeed();
    SmartDashboard.putNumber("Shooter/Leader Velocity RPS", velocityRps);
    Logger.recordOutput("Shooter/Running", running);
    Logger.recordOutput("Shooter/TargetRPS", targetRps);
    Logger.recordOutput("Shooter/LeaderVelocityRPS", velocityRps);
    Logger.recordOutput("Shooter/AtTargetSpeed", ready);
  }

  /** Returns the measured (or simulated) leader velocity in rotations per second. */
  public double getVelocityRps() {
    return RobotBase.isSimulation()
        ? simulatedVelocityRps
        : shooterTopLeft.getVelocity().getValueAsDouble();
  }

  /** Returns the absolute closed-loop velocity error in rotations per second. */
  public double getVelocityErrorRps() {
    return Math.abs(getVelocityRps() - targetRps);
  }
}
