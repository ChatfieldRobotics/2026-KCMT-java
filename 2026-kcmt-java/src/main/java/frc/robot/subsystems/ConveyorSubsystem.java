package frc.robot.subsystems;

import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Configs.ConveyorConfigs;
import frc.robot.Constants.CanConstants;
import frc.robot.Constants.ConveyorConstants;

/** Controls the four Falcon 500 conveyor motors. */
public class ConveyorSubsystem extends SubsystemBase {
  private final TalonFX frontLeftFalcon = new TalonFX(CanConstants.kFrontLeftFalcon);
  private final TalonFX backLeftFalcon = new TalonFX(CanConstants.kBackLeftFalcon);
  private final TalonFX frontRightFalcon = new TalonFX(CanConstants.kFrontRightFalcon);
  private final TalonFX backRightFalcon = new TalonFX(CanConstants.kBackRightFalcon);

  private final VelocityVoltage velocityRequest =
      new VelocityVoltage(ConveyorConstants.kConveyorVelocityRps);
  private double targetRps = ConveyorConstants.kConveyorVelocityRps;
  private boolean running = false;

  public ConveyorSubsystem() {
    configureMotor(frontLeftFalcon);
    configureMotor(backLeftFalcon);
    configureMotor(frontRightFalcon);
    configureMotor(backRightFalcon);

    backLeftFalcon.setControl(
        new Follower(CanConstants.kFrontLeftFalcon, MotorAlignmentValue.Aligned));
    frontRightFalcon.setControl(
        new Follower(CanConstants.kFrontLeftFalcon, MotorAlignmentValue.Opposed));
    backRightFalcon.setControl(
        new Follower(CanConstants.kFrontLeftFalcon, MotorAlignmentValue.Opposed));

    SmartDashboard.putNumber("Conveyor/Target RPS", ConveyorConstants.kConveyorVelocityRps);
  }

  public void runConveyor() {
    running = true;
    frontLeftFalcon.setControl(velocityRequest.withVelocity(targetRps));
  }

  public void stopConveyor() {
    if (running) {
      frontLeftFalcon.stopMotor();
      running = false;
    }
  }

  private void configureMotor(TalonFX motor) {
    motor.getConfigurator().apply(ConveyorConfigs.motorConfig);
    motor.setNeutralMode(NeutralModeValue.Coast);
  }

  @Override
  public void periodic() {
    targetRps = SmartDashboard.getNumber("Conveyor/Target RPS", targetRps);
    if (running) {
      frontLeftFalcon.setControl(velocityRequest.withVelocity(targetRps));
    }
    SmartDashboard.putBoolean("Conveyor/Running", running);
    SmartDashboard.putNumber(
        "Conveyor/Leader Velocity RPS", frontLeftFalcon.getVelocity().getValueAsDouble());
  }
}
