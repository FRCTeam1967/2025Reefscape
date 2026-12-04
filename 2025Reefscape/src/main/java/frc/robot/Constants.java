// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
  public static class OperatorConstants {
    public static final int kDriverControllerPort = 0;
  }

  //paste here >>>
  public static class Xbox { 
    public static final int DRIVER_CONTROLLER_PORT = 0, OPERATOR_CONTROLLER_PORT = 1;
  }

  public static class Swerve {
    //motor/encoder ids
    public static final int FL_POWER = 7, FL_STEER = 8, FL_ENCODER = 4;
    public static final int FR_POWER = 1, FR_STEER = 2, FR_ENCODER = 1;
    public static final int BL_POWER = 5, BL_STEER = 6, BL_ENCODER = 3;
    public static final int BR_POWER = 3, BR_STEER = 4, BR_ENCODER = 2;

    public static final double FL_OFFSET = -132.275390625/360; //-134.560546875/360;
    public static final double FR_OFFSET = 2.197265625/360;//107.40234375/360;
    public static final double BL_OFFSET = 116.630859375/360; //116.630859375/360;
    public static final double BR_OFFSET = -18.544921875/360; //-17.40234375/360;
    public static final int PIGEON_GYRO = 9;

    // public static final double FL_OFFSET = -132.01171875/360; //-134.560546875/360;
    // public static final double FR_OFFSET = 4.39453125/360;//107.40234375/360;
    // public static final double BL_OFFSET = 117.421875/360; //116.630859375/360;
    // public static final double BR_OFFSET = -17.2265625/360; //-17.40234375/360;

    //janky offsets
    // public static final double FL_OFFSET = 171.507813/360;
    // public static final double FR_OFFSET = -59.050391/360;
    // public static final double BL_OFFSET = 119.619141/360;
    // //public static final double BR_OFFSET = (-150.820313-180)/360;
    // public static final double BR_OFFSET = -150.820313/360;

    // public static final double FL_OFFSET = -10.0195/360;
    // public static final double FR_OFFSET = 117.6855/360;
    // public static final double BL_OFFSET = -52.7343/360;
    // public static final double BR_OFFSET = 27.1582/360;


    //pid values
    public static final double POWER_kS = 0.14;//0.14; 
    public static final double POWER_kV = 12/(100/8.14); //1.25; 
    public static final double POWER_kA = 0; 
    public static final double POWER_kP = POWER_kV * 0.8; //0.25;
    public static final double POWER_kI = 0;
    public static final double POWER_kD = 0;

    public static final double STEER_kS = 0; //0.1
    public static final double STEER_kV = 0; //30
    public static final double STEER_kA = 0; // 15
    public static final double STEER_kP = 12; //100
    public static final double STEER_kI = 0;
    public static final double STEER_kD = 0.5;

    //gear ratios + meter conversions
    public static final double STEER_GEAR_RATIO = 150.0/7.0;
    public static final double DRIVE_GEAR_RATIO = 8.14;
    public static final double WHEEL_CIRCUMFERENCE = Units.inchesToMeters(4.0) * Math.PI;
    public static final double MK4I_L1_REV_TO_METERS = WHEEL_CIRCUMFERENCE;
    public static final double RPM_TO_MPS = MK4I_L1_REV_TO_METERS / 60.0;
    public static final double SENSOR_ROTATION_TO_MOTOR_RATIO = STEER_GEAR_RATIO;
    public static final double REVERSE_OFFSET = Units.inchesToMeters(2.0) * Math.PI;
    public static final double METERS_TO_ENC_COUNT = WHEEL_CIRCUMFERENCE / DRIVE_GEAR_RATIO;
    

    //distances/measurements
    public static final double SWERVE_MAX_SPEED = 4.1695; //m/s
    public static final double WIDTH = Units.inchesToMeters(23), LENGTH = Units.inchesToMeters(23);
    public static final double SWERVE_AMP_OFFSET = 0.3083496; //rotations of encoder
    public static final double AMP_REVERSE_JS_INPUT = 0.4; //joystick input

    //max speeds
    public static final double ROTATION_CIRCLE_CIRCUMFERENCE = (WIDTH / Math.sqrt(2.0)) * 2.0 * Math.PI;
    public static final double SWERVE_ROTATION_MAX_SPEED_IN_RAD = (SWERVE_MAX_SPEED / ROTATION_CIRCLE_CIRCUMFERENCE) * 2.0 * Math.PI; 

    //kinematics
    public static Translation2d m_frontLeftLocation = new Translation2d(LENGTH / 2, WIDTH / 2);
    public static Translation2d m_frontRightLocation = new Translation2d(LENGTH / 2, -WIDTH / 2);
    public static Translation2d m_backLeftLocation = new Translation2d(-LENGTH / 2, WIDTH / 2);
    public static Translation2d m_backRightLocation = new Translation2d(-LENGTH / 2, -WIDTH / 2);

    public static final SwerveDriveKinematics SWERVE_DRIVE_KINEMATICS = 
      new SwerveDriveKinematics(
        m_frontLeftLocation, 
        m_frontRightLocation, 
        m_backLeftLocation, 
        m_backRightLocation
      );
    
    public static final double SWERVE_ROTATION_TOLERANCE = 5;

    public static final TrapezoidProfile.Constraints SWERVE_ROTATION_PID_CONSTRAINTS = new TrapezoidProfile.Constraints(36000, 36000);
    public static final TrapezoidProfile.Constraints SWERVE_TRANSLATION_PID_CONSTRAINTS = new TrapezoidProfile.Constraints(15, 3);
  }

  public class CoralPivot {
    public static final int PIVOT_ID = 17;
    public static final int SWITCH_ID = 8;
    //public static final int ENCODER_ID = 15;
    
    //public static final double GEAR_RATIO = 16/1.0;
    //public static final double SPROCKET_PITCH_CIRCUMFERENCE = 3.19;
    public static final double GEAR_RATIO = 27/1.0;
    public static final double CRUISE_VELOCITY = 40.0; //100
    public static final double ACCELERATION = 100.0; //200
    public static final double JERK = 1000.0; //1700

    public static final double CONVERSION_FACTOR = 0.002777777777777778;
    //public static final double INTAKE_SAFE = 0.31666666666666665;
    //public static final double INTAKE_DOWN = 0.02777777777777778;

    public static final double kP = 3;
    public static final double kI = 0.0;
    public static final double kD = 0.0;
    public static final double kS = 0.25;
    public static final double kV = 0.12;
    public static final double kA = 0.01;

    public static final double ERROR_THRESHOLD = 5.0; //in degrees not revolutions
    public static final double FEED_FORWARD = 0.0;


    public static final double L1 = 0.0 * Constants.CoralPivot.DEGREES_TO_REVOLUTIONS;
    public static final double L2L3 = 37.0 * Constants.CoralPivot.DEGREES_TO_REVOLUTIONS; //40
    public static final double L4 = 60.0 * Constants.CoralPivot.DEGREES_TO_REVOLUTIONS; //55  //65 //50 //26.0 //35 works //33 works too
    public static final double LEFT_L4 = 60.0 * Constants.CoralPivot.DEGREES_TO_REVOLUTIONS; //50 //26.0 //35 works //33 works too
    public static final double CORAL_STATION_INTAKE_ANGLE = 120.0 * Constants.CoralPivot.DEGREES_TO_REVOLUTIONS;
    public static final double EJECT_CORAL_POSITION = 124.0 * Constants.CoralPivot.DEGREES_TO_REVOLUTIONS; //check this value before testing!!!!!!!!!!!!!!!!!!!!!!!
    public static final double SAFE = 0.01 * Constants.CoralPivot.DEGREES_TO_REVOLUTIONS;
    public static final double BARGE_POSITION = -0.1 * Constants.CoralPivot.DEGREES_TO_REVOLUTIONS;
    public static final double CORAL_INTAKE = -6.0 * Constants.CoralPivot.DEGREES_TO_REVOLUTIONS;

    public static final double CORAL_REVERSE_INTAKE = 4 * Constants.CoralPivot.DEGREES_TO_REVOLUTIONS;


    public static final double DEGREES_TO_REVOLUTIONS = 1.0/360.0;

    public static final double CURRENT_LIMIT = 40;
  }

  public class CoralIntake {
    public static final int INTAKE_MOTOR_ID = 18;

    public static final double SLOW = 0.2;
    public static final double VELOCITY = 15; //20
    public static final double REVERSE_VELOCITY = -15;

    public static final double HIGH = 1.3; //0.5, .9
    public static final double REVERSE_SLOW = -0.25;
    public static final double REVERSE_HIGH = -0.75;

    public static final int INTAKE_BEAM_ID = 4;
    public static final int TUNNEL_BEAM_ID = 9;

    public static final double INTAKE_ENCODER_STOP_VAL = 3;

    public static final double kP = 0.5; // A position error of 2.5 rotations results in 12 V output
    public static final double kI = 0; // no output for integrated error
    public static final double kD = 0; // A velocity error of 1 rps results in 0.1 V output
    public static final double kG = 0; 
    public static final double kS = 0; 
    public static final double kV = 0; 
    public static final double kA = 0 ;

    public static final double CRUISE_VELOCITY = 65; //80//50;
    public static final double ACCELERATION = 80; //80 //300//150; //200 //100
    public static final double JERK = 110; //120 //150 //600 //1000 //1600 <---how fast the acceleration is reached
    public static final double FEED_FORWARD = 0;

    public static final double ERROR_THRESHOLD = 0.5;

   }

  public static class Vision {
    public static final double LIMELIGHT_HEIGHT_METERS = 0.095 + 1.034; // height from ground
    public static final double LIMELIGHT_PITCH_DEGREES = -43.0;
    public static final double LIMELIGHT_FORWARD_METERS = 0.3556 - 0.3938; // 1/2 chassis length - dist from front
    public static final double LIMELIGHT_RIGHT_METERS = 0.3556 - 0.27178; // 1/2 length of chassis - dist from right //0.0254 + 0.203; prev dist to right
    public static final double ALGAE_RADIUS_METERS = 0.206375;
    public static final double LIMELIGHT_YAW_DEGREES = 0.0;

    // use above for algae pose estimation

    public static final double DEGREE_ERROR = 4.0;

    public static final double LIMELIGHT_ANGLE_DEGREES = 0; //need to verify
    public static final double LIMELIGHT_HEIGHT_INCHES = 25.125; //need to verify
    public static final double TARGET_HEIGHT_INCHES = 54; //need to verify
    public static final double LIMELIGHT_ALIGN_LEFT_OFFSET = -0.156;//-0.125;//11.0812301635 //10.6631250381 //10.234612469perhaps in //-0.1175; // -0.125 //-0.1175; //-0.1256; //-0.1556 /-0.181 //-0.18129 //-0.10509 //-0.0889-0.0762 // -0.1200 //-0.14605
    public static final double LIMELIGHT_ALIGN_RIGHT_OFFSET = 0.2;//0.18; //-11.5789194107 //-11.9671554656/0.15875; //0.17145 //0.1524 //0.1905; //0.18415; //0.1685 //0.1513 //0.2275-0.076 //0.2286, left, -.0658890 // 0.1885 // 0.1905
    public static final double LIMELIGHT_ALIGN_Z_OFFSET = 0.0; //LimelightHelpers.setFiducial3DOffset("limelight", 0.0, 0.0, 0.001);
    public static final double LIMELIGHT_ALIGN_CENTER_OFFSET = -0.1431036;
    public static final double LIMELIGHT_AUTO_LßFT_OFFSET = -0.11;
    public static final double LIMELIGHT_L4_LEFT_OFFSET = -0.1;
    public static final double ALIGNMENT_SPEED = (Math.abs(Math.pow(0.5, 3))> 0 ? Math.pow(0.5, 3) : 0) * Swerve.SWERVE_MAX_SPEED; //0.43 //0.425
    public static final double ALIGNMENT_THRESHOLD = 1.0; //1.0
    public static final double FORWARD_ALIGNMENT_THRESHOLD = 0.5;
    public static final double ALIGNMENT_LEFT_OFFSET = 9.2; //10.54;//10.74;//1.0; //1.1; //9.76; //TODO: test at EPA
    public static final double ALIGNMENT_RIGHT_OFFSET = -9.2;//-11.86;//-0.8; //-1.0; //-1.1; //-13.1; //in LL degrees //TODO: test at EPA
    public static final double ALIGNMENT_FORWARD_OFFSET = 0.0; //TODO: test at EPA //-5.16 center for left branch aligned

    public static final double ALIGNMENT_X_KP = 0.04;  //-0.17 //0.708 // Used for aligning Robot X (forward), which is "ty" in Limelight terms
    public static final double ALIGNMENT_Y_KP = -0.03;  //-0.05 // Used for aligning Robot Y (side-side), which is "tx" in Limelight terms
    public static final double ALIGNMENT_ROT_KP = -0.035; // Used for aligning rotationally using tx
  }

  public static class Auto {
    public static final double PIVOT_INTAKE_TIMEOUT = 1.0, PIVOT_UP_TIMEOUT = 2.0, SHOOT_SPEAKER_TIMEOUT = 3.0; //pivot timeout: 2
    public static final double rkMaxSpeedMetersPerSecond = 0.5;
    public static final double kMaxAccelerationMetersPerSecondSquared = 0.25;
    public static final double kMaxAngularSpeedDegreesPerSecond = 180;
    public static final double kMaxAngularSpeedDegreesPerSecondSquared = 180;

    public static final double APRIL_TAG_HEIGHT_INCHES = 48.125; //need to verify
    public static final double LIMELIGHT_ANGLE_DEGREES = 45.0; //need to measure
    public static final double LIMELIGHT_LENS_HEIGHT_INCHES = 37.0; //need to measure
    public static final double OUTTAKE_TIMEOUT = 0.5; // 2

    public static final double kPXController = 25, kPYController = 30, kPThetaController = 6.5; //7.5

    public static final TrapezoidProfile.Constraints kThetaControllerConstraints =
      new TrapezoidProfile.Constraints(kMaxAngularSpeedDegreesPerSecond, kMaxAngularSpeedDegreesPerSecondSquared);
    public static final double RADIANS_TO_DEGREES = 180.0/Math.PI;
  } 

  public static class Elevator {//need to check all
    public static final int LEFT_MOTOR_IDX = 11;
    public static final int RIGHT_MOTOR_IDX = 10;

    public static final double CRUISE_VELOCITY = 160;//175; //80//50;
    public static final double ACCELERATION = 240;//250; //80 //300//150; //200 //100
    public static final double JERK = 350;//350; //120 //150 //600 //1000 //1600 <---how fast the acceleration is reached
    public static final double FEED_FORWARD = 0;

    public static final int SENSOR_ID = 0;

    public static final double GEAR_RATIO = 7/1;
    public static final double SPROCKET_PITCH_CIRCUMFERENCE = 1.76*Math.PI;
    
    public static final double UP = 26.5; //DO NOT CHANGE---MAX PHYSICAL HEIGHT
    public static final double MIDDLE = 12;

    public static final double SAFE = 0.1; //5 //.3
    public static final double SPIN_HEIGHT = 5;

    public static final double PROCESSOR_HEIGHT = 0.3;
    public static final double CORAL_L2_HEIGHT = 5.5; //5.25 //17 // 6.0
    public static final double CORAL_L3_HEIGHT = 13.75; //21.75; //31.75 // 14.25
    public static final double CORAL_L4_HEIGHT = 26.7; //26.5
    public static final double MAX_HEIGHT = 27;

    public static final double ALGAE_L2_HEIGHT = 14.5; //16.5
    public static final double ALGAE_L3_HEIGHT = 23; //22; //24
    public static final double ALGAE_GROUND_HEIGHT = 2;
    public static final double VISION_HEIGHT = 20.0;
    public static final double BARGE_SCORING_ALMOST_HEIGHT = 24.0;
    public static final double BARGE_SCORING_HEIGHT = 26.75; //TODO test/change value


    public static final double CORAL_STATION = 0.3; //0.1


    //public static final double EXTEND_ROTATIONS = INCHES*(GEAR_RATIO/SPROCKET_PITCH_CIRCUMFERENCE);


    //public static final double SPEED = 25;
    public static final double kP = 6; // A position error of 2.5 rotations results in 12 V output
    public static final double kI = 0; // no output for integrated error
    public static final double kD = 0; // A velocity error of 1 rps results in 0.1 V output
    public static final double kG = 0; 
    public static final double kS = 0; 
    public static final double kV = 0; 
    public static final double kA = 0 ;



    // public static final double GEAR_RATIO = 5; 
    // public static final double FEED_FORWARD = 0.07;
    // public static final double SPROCKET_PITCH_CIRCUMFERENCE = 1.751 * Math.PI; 

    // public static final double ELEVATOR_MAX_HEIGHT = 0.07; 
    // public static final int SLOT_IDX_VALUE = 0; 

    // public static final double CRUISE_VELOCITY = 80; // Target cruise velocity of 80 rps
    // public static final double ACCELERATION = 160; // Target acceleration of 160 rps/s (0.5 seconds)
    // public static final double JERK = 1600; // Target jerk of 1600 rps/s/s (0.1 seconds)

    // //public static final int FALCON_ENCODER_TICKS_PER_REVOLUTION = 2048;

   public static final double ERROR_THRESHOLD = 2;//0.5; 
    // public static final double EXTEND_HEIGHT = 1000; //need to check
  }
  public class Algae {
    //PIVOT CONSTANTS
    public static final int PIVOT_ID = 16;

    //public static final double GEAR_RATIO = 16/1.0;
    //public static final double SPROCKET_PITCH_CIRCUMFERENCE = 3.19;
    public static final double GEAR_RATIO = 28.5/1.0;
    public static final double CRUISE_VELOCITY = 400.0;
    public static final double ACCELERATION = 600.0;
    public static final double JERK = 1600.0;

    public static final double kP = 4.8;
    public static final double kI = 0.0;
    public static final double kD = 0.0;
    public static final double kS = 0.25;
    public static final double kV = 0.12;
    public static final double kA = 0.01;

    public static final double INTAKE_kS = 0.0;
    public static final double INTAKE_kV = 0.0;
    public static final double INTAKE_kA = 0.0;
    public static final double INTAKE_kP = 0.5;
    public static final double INTAKE_kI = 0.0;
    public static final double INTAKE_kD = 0.0;

    public static final double INTAKE_CRUISE_VELOCITY = 100;
    public static final double INTAKE_ACCELERATION = 200;
    public static final double INTAKE_JERK = 300;

    public static final double ERROR_THRESHOLD = 5.0; //in degrees not revolutions
    public static final double FEED_FORWARD = 0.0;

    public static final double GROUND_INTAKE_HEIGHT = 90 * Constants.Algae.DEGREES_TO_REVOLUTIONS; //80
    public static final double ALGAE_DOWN = 80 * Constants.Algae.DEGREES_TO_REVOLUTIONS;
    public static final double PROCESSOR_HEIGHT = 70 * Constants.Algae.DEGREES_TO_REVOLUTIONS;
    public static final double SAFE = 6 * Constants.Algae.DEGREES_TO_REVOLUTIONS;
    public static final double UP_SAFE = 0.3 * Constants.Algae.DEGREES_TO_REVOLUTIONS;

    public static final double CORAL_SCORING_ANGLE = 165* Constants.Algae.DEGREES_TO_REVOLUTIONS;
    public static final double EXTRA_CORAL_SCORING_ANGLE = 168 * Constants.Algae.DEGREES_TO_REVOLUTIONS;

    public static final double BARGE_SCORING_ANGLE = 20 * Constants.Algae.DEGREES_TO_REVOLUTIONS; //30 //TODO test/change value

    public static final double L2L3_CORAL_SCORING_ANGLE = 11 * Constants.Algae.DEGREES_TO_REVOLUTIONS;
    public static final double L4_CORAL_SCORING_ANGLE = 18 * Constants.Algae.DEGREES_TO_REVOLUTIONS; // 10

    public static final double DEGREES_TO_REVOLUTIONS = 1.0/360.0;

    //INTAKE CONSTANTS
    public static final int INTAKE_ID = 15;
    public static final int ENCODER_ID = 14;

    public static final double ALGAE_INTAKE_SPEED = -0.7; //TODO: maybe up the speed
    public static final double ALGAE_OUTTAKE_SPEED = 0.3; //0.425
    public static final double ALGAE_DEFAULT_SPEED = -0.15;
    public static final double ALGAE_BARGE_OUTTAKE = 350.0; //200.0 //100.0 //40.0; //20
    public static final double ALGAE_STOP_SPINNING = 0.0;

    //public static final double INTAKE_SAFE = 0.31666666666666665;
    //public static final double INTAKE_DOWN = 0.02777777777777778;
    //public static final double CORAL_SCORE_SAFE = 25 * Constants.Algae.DEGREES_TO_REVOLUTIONS;

    public static final double CURRENT_LIMIT = 35; //TODO: test later for correct value

  }

  public static final double ROBOT_PERIOD = 0;

  public static final class Logging {
    public static final boolean enabled = true;         // Setting to disabled with make most log calls do nothing.

    public static final boolean captureDS = true;       // Include DriverStation logging such as joystick inputs?
    public static final boolean captureNT = false;      // Include NetworkTable entries?
    public static final boolean captureConsole = false; // Include console messages (println statements)
    public static final boolean capturePDH = false;     // Include current information from the PDP/PDH? Capture extras must be true.
    public static final boolean captureExtras = false;  // Capture "extras" like CAN utilization
  }
  
}
