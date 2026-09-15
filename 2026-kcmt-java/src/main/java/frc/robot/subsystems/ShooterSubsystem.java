package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.Command;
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
    private final TalonFX drumRollerMotor = new TalonFX(CanConstants.kLowerRollerMotor);
    private final TalonFX conveyorMotor = new TalonFX(CanConstants.kConveyorMotor);
    private final TalonFX triggerMotor = new TalonFX(CanConstants.kTriggerMotor);
    

    public ShooterSubsystem(SwerveDriveSubsystem robotDrive) {

        this.robotDrive = robotDrive;

        drumRollerMotor.setNeutralMode(NeutralModeValue.Coast);
        // triggerMotor.setNeutralMode(NeutralModeValue.Brake);

        drumRollerMotor.getConfigurator().apply(ShooterConfigs.rollerConfig);

    }
    @Override
    public void periodic() {
        
    }

    public boolean ensureVelocity() {
        
    }

    public double getShooterRpsFromDist(double dist) {
        return 8.5 * Math.pow(dist, 2) - 40.35 * dist + 80.975;
    }

    public void stopAll() {
        drumRollerMotor.stopMotor();
    }

    // -------- Commands ---------- //

    public Command Shooter() {
        return Commands.run(() -> {
            double targetRps = getShooterRpsFromDist(robotDrive.getHubDist());
            drumRollerMotor.setControl(new VelocityVoltage(targetRps));

            if (isAtTarg)
        }
    }

    public Command initShooter() {
        return Commands.runOnce(() -> {
            s
        }

    }
    
    public Command disableShooter() {
        return command.runOnce(this::stopAll);
    }
}


