package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.CanConstants;

public class ConveyorSubsystem extends SubsystemBase {
    private final TalonFX frontLeftFalcon = new TalonFX(CanConstants.kFrontLeftFalcon);
    private final TalonFX backLeftFalcon = new TalonFX(CanConstants.kBackLeftFalcon);
    private final TalonFX frontRightFalcon = new TalonFX(CanConstants.kFrontRightFalcon);
    private final TalonFX backRightFalcon = new TalonFX(CanConstants.kBackRightFalcon);
}
