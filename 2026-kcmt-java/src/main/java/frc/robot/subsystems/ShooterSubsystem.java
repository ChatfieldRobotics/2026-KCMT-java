package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.google.flatbuffers.Constants;
import com.ctre.phoenix6.controls.VelocityVoltage;
import frc.robot.Configs.ShooterConfigs;
import frc.robot.Constants.CanConstants;
import frc.robot.Constants.ShooterConstants;

import frc.robot.subsystems.drive.Drive;

public class ShooterSubsystem extends SubsystemBase {
    private final TalonFX upperRollerMotor = new TalonFX(CanConstants.kUpperRollerMotor);
    private final TalonFX lowerRollerMotor = new TalonFX(CanConstants.kLowerRollerMotor); // Idk Evan said that we don't have an upper or lower motort
    private final TalonFX triggerMotor = new TalonFX(CanConstants.kTriggerMotor);
    private final TalonFX conveyorMotor = new TalonFX(CanConstants.kConveyorMotor);
//    private final Drive robotDrive;

    // public ShooterSubsystem(Drive Drive) {

    //     this.robotDrive = robotDrive;

    //     upperRollerMotor.setNeutralMode(NeutralModeValue.Coast);
    //     lowerRollerMotor.setNeutralMode(NeutralModeValue.Coast);
    //     conveyorMotor.setNeutralMode(NeutralModeValue.Coast);
    //     triggerMotor.setNeutralMode(NeutralModeValue.Brake);

    //     upperRollerMotor.getConfigurator().apply(ShooterConfigs.rollerConfig);
    //     lowerRollerMotor.getConfigurator().apply(ShooterConfigs.rollerConfig);
    //     conveyorMotor.getConfigurator().apply(ShooterConfigs.rollerConfig);
    //     triggerMotor.getConfigurator().apply(ShooterConfigs.rollerConfig);

    // }
    @Override
    public void periodic() {
        
    }

    public double getShooterRpsFromDist(double dist) {
        return 8.5 * Math.pow(dist, 2) - 40.35 * dist + 80.975;

    }

    // public boolean ensureVelocity() {
    //     double targetRps = getShooterRpsFromDist(robotDrive.getHubDist());

    //     return Math.abs(upperRollerMotor.getVelocity().getValueAsDouble() - targetRps)
    //             < ShooterConstants.kMinimumAcceptableClosedLoopError
    //             && Math.abs(lowerRollerMotor.getVelocity().getValueAsDouble() - targetRps)
    //             < ShooterConstants.kMinimumAcceptableClosedLoopError;

    // }

    public void setIntakeRollerSpeed() {
        triggerMotor.setControl(new VelocityVoltage(ShooterConstants.kAdvancementMotorRps));
        conveyorMotor.setControl(new VelocityVoltage(ShooterConstants.kConveyorMotorRps));
    }

    public void outTake() {
        conveyorMotor.setControl(new VelocityVoltage(-ShooterConstants.kConveyorMotorRps));
    }

    public void stopAll() {
        upperRollerMotor.stopMotor();
        lowerRollerMotor.stopMotor();
        triggerMotor.stopMotor();
        conveyorMotor.stopMotor();
    }

    // -------- Commands ---------- //


    public Command startConveyor() {
        return Commands.runOnce(() -> {
            conveyorMotor.setControl(new VelocityVoltage(-20));
        }, this);
    }

    // public Command initShooter() {
    //     return Commands.runOnce(() -> {
    //         double targetRps = getShooterRpsFromDist(robotDrive.getHubDist());
    //         upperRollerMotor.setControl(new VelocityVoltage(getShooterRpsFromDist(targetRps)));
    //         lowerRollerMotor.setControl(new VelocityVoltage(getShooterRpsFromDist(-targetRps)));
    //     }, this).andThen(Commands.waitSeconds(1.0));

    // }

    public Command advanceBalls() {
        return Commands.runOnce(() -> {
            triggerMotor.setControl(new VelocityVoltage(ShooterConstants.kAdvancementMotorRps));
            conveyorMotor.setControl(new VelocityVoltage(ShooterConstants.kConveyorMotorRps));
        }, this);
    }


    // public Command Shoot() {
    //     return Commands.run(() -> {
    //         double targetRps = getShooterRpsFromDist(robotDrive.getHubDist());
    //         upperRollerMotor.setControl(new VelocityVoltage(targetRps));
    //         lowerRollerMotor.setControl(new VelocityVoltage(-targetRps));

    //         if (ensureVelocity()) {
    //             setIntakeRollerSpeed();
    //         }
    //     }, this);
    // }

    public Command outTaking() {
        return Commands.runEnd(
            this::outTake,
            () -> conveyorMotor.stopMotor(), this
        );
    }
    
    public Command disableShooter() {
        return Commands.runOnce(this::stopAll, this);
    }
}


