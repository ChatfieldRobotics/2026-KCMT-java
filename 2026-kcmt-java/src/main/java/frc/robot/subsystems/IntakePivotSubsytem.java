package frc.robot.subsystems;



import com.ctre.phoenix6.hardware.TalonFX;


import com.ctre.phoenix6.signals.NeutralModeValue;
import com.google.flatbuffers.Constants;
import com.ctre.phoenix6.signals.MotorAlignmentValue;

import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.Follower;

import frc.robot.Configs.HopperConfigs;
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

    private double targetHopperPosition = 0.0;
    private boolean hopperToggle = false;
    private boolean rollerToggle = false;

    public void toggleHopper() {
        hopperToggle = !hopperToggle;

        if (hopperToggle) {
            targetHopperPosition = intakePivotConstants.kExtendedPosition;
        }
        
    }


}
