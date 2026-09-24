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
    private final TalonFX shooterTopLeft = new TalonFX(CanConstants.kShooterTopLeft);
    private final TalonFX shooterBottomLeft = new TalonFX(CanConstants.kShooterBottomLeft);
    private final TalonFX shooterBottomRight = new TalonFX(CanConstants.kShooterBottomRight);
    private final TalonFX shooterTopRight = new TalonFX(CanConstants.kShooterTopRight);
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
        shooterBottomRight.setControl(new VelocityVoltage(ShooterConstants.kAdvancementMotorRps));
        shooterTopRight.setControl(new VelocityVoltage(ShooterConstants.kConveyorMotorRps));
    }

    public void outTake() {
        shooterTopRight.setControl(new VelocityVoltage(-ShooterConstants.kConveyorMotorRps));
    }

    public void stopAll() {
        shooterTopLeft.stopMotor();
        shooterBottomLeft.stopMotor();
        shooterBottomRight.stopMotor();
        shooterTopRight.stopMotor();
    }

    // -------- Commands ---------- //


    public Command startConveyor() {
        return Commands.runOnce(() -> {
            shooterTopRight.setControl(new VelocityVoltage(-20));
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
            shooterBottomRight.setControl(new VelocityVoltage(ShooterConstants.kAdvancementMotorRps));
            shooterTopRight.setControl(new VelocityVoltage(ShooterConstants.kConveyorMotorRps));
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
            () -> shooterTopRight.stopMotor(), this
        );
    }
    
    public Command disableShooter() {
        return Commands.runOnce(this::stopAll, this);
    }
}


