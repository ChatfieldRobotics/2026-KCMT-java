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
    @Override
    public void periodic() {
        super.periodic();
    }

    public double getShooterRpsFromDist(double dist) {
        return 8.5 * Math.pow(dist, 2) - 40.35 * dist + 80.975;
    }

    public boolean startConveyor() {
    this.conveyorMotor.setControl(new VelocityVoltage(-20));
    return true;
    }

    public boolean initConveyor() {
    this.upperRollerMotor.setControl(
        new VelocityVoltage(
            this.getShooterRpsFromDist(this.robotDrive.getHubDist())
            )
        );
    this.lowerRollerMotor.setControl(
        new VelocityVoltage(
            -this.getShooterRpsFromDist(this.robotDrive.getHubDist())
            )
        );

    // sleep(1.0); yeah bro idk how to do this help me andrew

    return true;
    }

    public boolean ensureVelocity() {
        double targetRps = this.getShooterRpsFromDist(this.robotDrive.getHubDist());

        return Math.abs(this.upperRollerMotor.getVelocity().getValueAsDouble() - targetRps)
                < ShooterConstants.kMinimumAcceptableClosedLoopError
            && Math.abs(this.lowerRollerMotor.getVelocity().getValueAsDouble() - targetRps)
                < ShooterConstants.kMinimumAcceptableClosedLoopError;
    }

    public boolean advanceBalls() {
        this.triggerMotor.setControl(new VelocityVoltage(ShooterConstants.kAdvancementMotorRps));

        this.conveyorMotor.setControl(new VelocityVoltage(ShooterConstants.kConveyorMotorRps));

        return true;
    }

    public boolean shoot() {
        double targetRps = this.getShooterRpsFromDist(this.robotDrive.getHubDist());

        this.upperRollerMotor.setControl(new VelocityVoltage(targetRps));
        this.lowerRollerMotor.setControl(new VelocityVoltage(-targetRps));

        if (!(Math.abs(this.upperRollerMotor.getVelocity().getValueAsDouble() - targetRps)
                < ShooterConstants.kMinimumAcceptableClosedLoopError
            && Math.abs(this.lowerRollerMotor.getVelocity().getValueAsDouble() + targetRps)
                < ShooterConstants.kMinimumAcceptableClosedLoopError)) {
                    return false;
                }
        this.setIntakeRollerSpeed();

        return false;

    }

    public void setIntakeRollerSpeed() {
        this.triggerMotor.setControl(new VelocityVoltage(ShooterConstants.kAdvancementMotorRps));
        this.conveyorMotor.setControl(new VelocityVoltage(ShooterConstants.kConveyorMotorRps));
    }

    public void outTake() {
        this.conveyorMotor.setControl(new VelocityVoltage((-ShooterConstants.kConveyorMotorRps)));
    }

    public boolean disableShooter() {
        this.upperRollerMotor.stopMotor();
        this.lowerRollerMotor.stopMotor();
        this.conveyorMotor.stopMotor();
        this.triggerMotor.stopMotor();
        this.clearQueue();
        return true;
    }
}


