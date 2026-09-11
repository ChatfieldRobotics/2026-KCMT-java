package frc.robot.subsystems;



import com.ctre.phoenix6.hardware.TalonFX;


import com.ctre.phoenix6.signals.NeutralModeValue;
import com.google.flatbuffers.Constants;
import com.ctre.phoenix6.signals.MotorAlignmentValue;

import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.Follower;

import frc.robot.Configs.IntakePivotConfigs;
import frc.robot.Constants.intakePivotConstants;
import frc.robot.Constants.CanConstants;
import edu.wpi.first.util.datalog.BooleanLogEntry;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;


public class IntakePivotSubsytem extends SubsystemBase {
    //private final TalonFXS intakePivot = new TalonFXS(CanConstants.kIntakePivot);
    private final TalonFX intakePivotMotor = new TalonFX(CanConstants.kIntakePivotMotor);

    private double targetIntakePivotPosition = 0.0;
    private boolean intakePivotToggle = false;
    private boolean rollerToggle = false;

    public void applyMotorConfigs() {

    }

    public void toggleintakePivot() {
        intakePivotToggle = !intakePivotToggle;

        if (intakePivotToggle) {
            targetIntakePivotPosition = intakePivotConstants.kExtendedPosition;
        }
        else {
            targetIntakePivotPosition = intakePivotConstants.kRetractedPosition;
        }
        
        //intakePivotMotor.setControl(targetIntakePivotPosition);

    }


}
