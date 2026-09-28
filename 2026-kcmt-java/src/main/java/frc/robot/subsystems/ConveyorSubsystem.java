package frc.robot.subsystems;

import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VoltageOut;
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

  private final VoltageOut voltageRequest =
      new VoltageOut(ConveyorConstants.kConveyorVoltage).withEnableFOC(true);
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
  }

  public void runConveyor() {
    running = true;
    frontLeftFalcon.setControl(voltageRequest);
  }

  public void stopConveyor() {
    frontLeftFalcon.stopMotor();
    running = false;
  }

  public boolean isRunning() {
    return running;
  }

  private void configureMotor(TalonFX motor) {
    motor.getConfigurator().apply(ConveyorConfigs.motorConfig);
    motor.setNeutralMode(NeutralModeValue.Coast);
  }

  @Override
  public void periodic() {
    SmartDashboard.putBoolean("Conveyor/Running", running);
    SmartDashboard.putNumber(
        "Conveyor/Leader Velocity RPS", frontLeftFalcon.getVelocity().getValueAsDouble());
  }
}
