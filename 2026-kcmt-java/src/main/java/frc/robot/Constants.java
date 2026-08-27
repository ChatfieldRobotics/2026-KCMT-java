// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;


import com.pathplanner.lib.path.PathConstraints;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.util.Units;
import java.util.List;

import static java.lang.Math.PI;
/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
  public static class CanConstants {
    public static final int pigeon_id = 0;
    public static final int right_hopper_motor = 1;
    public static final int left_hopper_motor = 2;
    public static final int upper_roller_motor = 3;
    public static final int lower_roller_motor = 4;
    public static final int conveyor_motor = 5;
    public static final int trigger_motor = 6;
    public static final int right_intake_motor = 7;
    public static final int left_intake_motor = 8;
  }

  public static class ShooterConstants {
    public static final double advancement_motor_rps = -90;
    public static final double conveyor_motor_rps = -90;

    public static final double minimum_accaptable_closed_loop_error = 1;

  }

  public static class NeoMotorConstants {
    public static final int free_speed_rpm = 55676;

  }



  public static class DriveConstants {
    public static final double max_speed_meters_per_second = 17.5;
    public static final double max_angular_speed = 7.0 * PI;
    public static final double slow_mode_speed_percentage = 0.3;


    public static final double track_width = 0.5969;
    public static final double wheel_base = 0.5969;

    public static final List<Translation2d> wheel_translations =
        List.of(
            new Translation2d(wheel_base / 2, track_width / 2),
            new Translation2d(wheel_base / 2, -track_width / 2),
            new Translation2d(-wheel_base / 2, track_width / 2),
            new Translation2d(-wheel_base / 2, -track_width / 2));
    
    public static final SwerveDriveKinematics drive_kinematics =
        new SwerveDriveKinematics(
            wheel_translations.get(0),
            wheel_translations.get(1),
            wheel_translations.get(2),
            wheel_translations.get(3));

    public static final double front_left_angle_offset = -PI/2;
    public static final double front_right_angular_offset = 0;
    public static final double back_left_angular_offset = PI;
    public static final double back_right_angular_offset = PI/2;

    public static final int front_left_driving_id = 2;
    public static final int front_right_driving_id = 4;
    public static final int back_left_driving_id = 6;
    public static final int back_right_driving_id = 8;

    public static final boolean gyro_reversed = false;

    public static final double x_duration = 0.25;
    
  }

  public static class ModuleConstants {
    public static final int driving_motor_pinion_teeth = 12;

    public static final double driving_motor_free_speed_rps = NeoMotorConstants.free_speed_rpm/60;
    public static final double wheel_diameter_meters = 0.0753;
    public static final double wheel_circumference_meters = wheel_diameter_meters * PI;

    public static final double driving_motor_reduction = (45.0 * 22.0) / (driving_motor_pinion_teeth * 15.0);

    public static final double kDriveWheelFreeSpeedRps =
        (driving_motor_free_speed_rps * wheel_circumference_meters) / driving_motor_reduction;

  }

  public static class OIConstants {
    public static final int driver_controller_port = 0;

    public static final double drive_deadband = 0.05;
  }

  public static class VisionConstants {
    public static final Transform3d robot_to_camera =
        new Transform3d(
            new Translation3d(
                Units.inchesToMeters(11.0), Units.inchesToMeters(1.0), Units.inchesToMeters(8.5)),
            new Rotation3d(20.0, 0.0, 0.0));
  }

  public static class HopperConstants {
    public static final double extended_position = 15.5;
    public static final double retractet_postition = 0.0;

    public static final double intake_speed = -0.9;
  }

  public static class FieldConstants {
  
  }

  public static class AutoConstants {
  }
}