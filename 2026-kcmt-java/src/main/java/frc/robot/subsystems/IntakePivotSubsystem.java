package frc.robot.subsystems;

import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Configs.IntakePivotConfigs;
import frc.robot.Constants.CanConstants;
import frc.robot.Constants.intakePivotConstants;

public class IntakePivotSubsystem extends SubsystemBase {

private final TalonFX intakePivot =
    new TalonFX(CanConstants.kIntakePivotKraken);

private final TalonFX rightIntakeRoller =
    new TalonFX(CanConstants.kRightIntakeRoller);

private final TalonFX leftIntakeRoller =
    new TalonFX(CanConstants.kLeftIntakeRoller);

private final Follower intakeRollerFollower =
    new Follower(
        CanConstants.kRightIntakeRoller,
        MotorAlignmentValue.Opposed
    );

private double targetIntakePivotPosition = 0.0;
private boolean intakePivotToggle = false;
private boolean rollerToggle = false;

public IntakePivotSubsystem() {
    applyMotorConfigs();

    // The left roller follows the right roller.
    leftIntakeRoller.setControl(intakeRollerFollower);
}

private void applyMotorConfigs() {
    intakePivot.setNeutralMode(NeutralModeValue.Coast);
    leftIntakeRoller.setNeutralMode(NeutralModeValue.Coast);
    rightIntakeRoller.setNeutralMode(NeutralModeValue.Coast);

    intakePivot.getConfigurator().apply(IntakePivotConfigs.intakePivotMotorConfig);
    //To be writen roller x60s config
    //rightIntakeRoller.getConfigurator().apply(IntakePivotConfigs.);
    //leftIntakeRoller.getConfigurator().apply(IntakePivotConfigs.);

}


public Command toggleIntakePivot() {
    return Commands.runOnce(() -> {
        intakePivotToggle = !intakePivotToggle;

        if (intakePivotToggle) {
            targetIntakePivotPosition =
                intakePivotConstants.kExtendedPosition;
        } else {
            targetIntakePivotPosition =
                intakePivotConstants.kRetractedPosition;
        }

        intakePivot.setControl(
            new MotionMagicVoltage(targetIntakePivotPosition)
        );
    }, this);
}

public Command movePivotTo(double targetPosition) {
    return Commands.runOnce(() -> {
        targetIntakePivotPosition = targetPosition;

        intakePivot.setControl(
            new MotionMagicVoltage(targetPosition)
        );
    }, this);
}


private Command waitForPivotPosition(
    double targetPosition,
    double tolerance
) {
    return Commands.waitUntil(() ->
        Math.abs(
            intakePivot.getPosition().getValueAsDouble()
                - targetPosition
        ) <= tolerance
    );
}

public Command toggleIntakeRoller() {
    return Commands.runOnce(() -> {
        rollerToggle = !rollerToggle;

        if (rollerToggle) {
            rightIntakeRoller.set(
                intakePivotConstants.kIntakeSpeed
            );
        } else {
            rightIntakeRoller.set(0.0);
        }
    }, this);
}


public Command startIntakeRollers() {
    return Commands.runOnce(() -> {
        rollerToggle = true;
        rightIntakeRoller.set(
            intakePivotConstants.kIntakeSpeed
        );
    }, this);
}


public Command stopIntakeRollers() {
    return Commands.runOnce(() -> {
        rollerToggle = false;
        rightIntakeRoller.set(0.0);
    }, this);
}

public Command outtake() {
    return Commands.sequence(
        Commands.runOnce(() -> {
            intakePivotToggle = true;
            rollerToggle = true;
            targetIntakePivotPosition =
                intakePivotConstants.kExtendedPosition;

            intakePivot.setControl(
                new MotionMagicVoltage(
                    targetIntakePivotPosition
                )
            );
        }, this),

        waitForPivotPosition(
            intakePivotConstants.kExtendedPosition,
            0.05
        ),

        Commands.runOnce(() -> {
            rightIntakeRoller.set(
                -intakePivotConstants.kIntakeSpeed
            );
        }, this)
    );
}


@Override
public void periodic() {
}


}
