package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.controls.VelocityVoltage;
import frc.robot.Configs.ShooterConfigs;
import frc.robot.Constants.CanConstants;
import frc.robot.Constants.ShooterConstants;

import frc.robot.subsystems.drive.SwerveDriveSubsystem;

public class ShooterSubsystem extends SubsystemBase {
    private final TalonFX upperRollerMotor = new TalonFX(CanConstants.kUpperRollerMotor);
    private final TalonFX lowerRollerMotor = new TalonFX(CanConstants.kLowerRollerMotor);
    private final TalonFX conveyorMotor = new TalonFX(CanConstants.kConveyorMotor);
    private final TalonFX triggerMotor = new TalonFX(CanConstants.kTriggerMotor);
    

    public ShooterSubsystem(SwerveDriveSubsystem robotDrive) {

        super();

        this.robotDrive = robotDrive;

        this.upperRollerMotor.setNeutralMode(NeutralModeValue.Coast);
        this.lowerRollerMotor.setNeutralMode(NeutralModeValue.Coast);
        this.conveyorMotor.setNeutralMode(NeutralModeValue.Coast);
        this.triggerMotor.setNeutralMode(NeutralModeValue.Brake);

        this.upperRollerMotor.getConfigurator().apply(ShooterConfigs.rollerConfig);
        this.upperRollerMotor.getConfigurator().apply(ShooterConfigs.rollerConfig);
        this.upperRollerMotor.getConfigurator().apply(ShooterConfigs.rollerConfig);
        this.upperRollerMotor.getConfigurator().apply(ShooterConfigs.rollerConfig);

    }
    public void periodic() {

    }

    public double getShooterRpsFromDist() {
        
    }

    @State
    public boolean startConveyor() {
    this.conveyorMotor.setControl(new VelocityVoltage(-20));
    return true;
    }

    @State
    public boolean initConveyor() {
    this.upperRollerMotor.setControl(
        new VelocityVoltage(
            this.getShooterRpsFromDist(this.robotDrive.getHubDist)
            )
        );
    this.lowerRollerMotor.setControl(
        new VelocityVoltage(
            -this.getShooterRpsFromDist(this.robotDrive.getHubDist)
            )
        );

    // sleep(1.0); yeah bro idk how to do this help me andrew

    return true;
    }

    

}


