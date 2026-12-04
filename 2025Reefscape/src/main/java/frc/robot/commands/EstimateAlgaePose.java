// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import com.ctre.phoenix6.swerve.SwerveRequest;

import dev.doglog.DogLog;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.LimelightHelpers;
import frc.robot.Robot;
import frc.robot.RobotContainer;
import frc.robot.LimelightHelpers.LimelightTarget_Classifier;
import frc.robot.commands.AlignAlgae.PIDResult;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.Vision;
import frc.robot.subsystems.VisionUpdate;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class EstimateAlgaePose extends Command {
  private final CommandSwerveDrivetrain drivetrain;
  private final Vision vision;
  private String limelightName = "limelight-front";
  public static Pose2d algaePose = new Pose2d();
  
  private SwerveRequest.ApplyRobotSpeeds request = new SwerveRequest.ApplyRobotSpeeds();
  
  private double maxSpeed = RobotContainer.MaxSpeed;
  private double maxAngularRate = RobotContainer.MaxAngularRate;
  private final double kP_translational = 0.5;
  private final double kP_rotational = 1.2;
  public static double errorRot = 0.0;

  /** Creates a new EstimateAlgaePose. */
  public EstimateAlgaePose(CommandSwerveDrivetrain drivetrain, Vision vision) {
    this.drivetrain = drivetrain;
    this.vision = vision;
    addRequirements(drivetrain);
    addRequirements(vision);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {}

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    DogLog.log("EstimateAlgae/isRunning", true);
    Pose2d robotPose = new Pose2d(); // = new Pose2d(2.0, 3.0, new Rotation2d(0.0));

    if (!(drivetrain.getState().Pose == null)) {
      robotPose = drivetrain.getState().Pose;
    }
    
    DogLog.log("EstimateAlgae/robotPose", robotPose);

    if (robotPose == null) {
      return;
    }

    if ((!(LimelightHelpers.getTV(limelightName) && LimelightHelpers.getDetectorClass(limelightName).equals("algae")))) {
      return;
    }

    double txDeg = LimelightHelpers.getTX(limelightName);
    double tyDeg = LimelightHelpers.getTY(limelightName);

    if (!Double.isFinite(txDeg) || !Double.isFinite(tyDeg) || Math.abs(txDeg) >= 90.0 || Math.abs(tyDeg) >= 90.0) {
      return;
    }

    DogLog.log("EstimateAlgae/offsetsNotNull", true);

    // angle from limelight looking straight forward (negative = looking down this many degrees)
    double totalPitch = (Constants.Vision.LIMELIGHT_PITCH_DEGREES - 90) + tyDeg;

    double pitchRad = Units.degreesToRadians(Constants.Vision.LIMELIGHT_PITCH_DEGREES);
    double totalPitchRad = pitchRad + Units.degreesToRadians(tyDeg);

    if (totalPitchRad >= -0.01 || totalPitchRad <= -Math.PI / 2.0) {
      return;
    }

    double totalYawRad = Units.degreesToRadians(Constants.Vision.LIMELIGHT_YAW_DEGREES - txDeg);
    
    double heightDiff = Constants.Vision.LIMELIGHT_HEIGHT_METERS - Constants.Vision.ALGAE_RADIUS_METERS;
    double diffX = heightDiff / Math.tan(-totalPitchRad);

    double cameraDepth = diffX * Math.cos(pitchRad) - heightDiff * Math.sin(pitchRad);
    double diffY = -cameraDepth * Math.tan(Units.degreesToRadians(txDeg));

    //double cameraDepth = (Math.sqrt(Math.pow(diffX, 2) + Math.pow(heightDiff, 2))) * Math.cos(Units.degreesToRadians(tyDeg));
    //double diffY = diffX * Math.cos(pitchRad) - heightDiff * Math.sin(pitchRad);
    
    DogLog.log("EstimateAlgae/calculationsDone", true);

    if (!Double.isFinite(diffX) || !Double.isFinite(diffY)) {
      return;
    }

    DogLog.log("EstimateAlgae/calculationsNotNull", true);

    Transform2d robotToCamera = new Transform2d(Constants.Vision.LIMELIGHT_FORWARD_METERS, 
                                                -Constants.Vision.LIMELIGHT_RIGHT_METERS, 
                                                new Rotation2d(Units.degreesToRadians(Constants.Vision.LIMELIGHT_YAW_DEGREES)));
    
    Transform2d cameraToAlgae = new Transform2d(diffX, diffY, new Rotation2d(0.0));
    DogLog.log("EstimateAlgae/cameraToAlgae", cameraToAlgae);
    
    // double algaeX = drivetrain.robotPose.getX() + diffX + Constants.Vision.LIMELIGHT_FORWARD_METERS;
    // double algaeY = drivetrain.robotPose.getY() + diffY + Constants.Vision.LIMELIGHT_FORWARD_METERS;

    algaePose = robotPose.plus(robotToCamera).plus(cameraToAlgae);
    DogLog.log("EstimateAlgae/algaePose", algaePose);

    double errorX = algaePose.getX() - robotPose.getX();
    double errorY = algaePose.getY() - robotPose.getY();
    
    double xVelocity = MathUtil.clamp(errorX * kP_translational, -maxSpeed, maxSpeed);
    DogLog.log("EstimateAlgae/xVelocity", xVelocity);

    double yVelocity = MathUtil.clamp(errorY * kP_translational, -maxSpeed, maxSpeed);
    DogLog.log("EstimateAlgae/yVelocity", yVelocity);


    if (Math.hypot(errorX, errorY) > 0.001) {
      double targetHeading = Math.atan2(errorY, errorX);
      errorRot = MathUtil.angleModulus(targetHeading - robotPose.getRotation().getRadians());
    }
    DogLog.log("EstimateAlgae/errorRot", Units.radiansToDegrees(errorRot));

    double rotationalVelocity = MathUtil.clamp(errorRot * kP_rotational, -maxAngularRate, maxAngularRate);
    DogLog.log("EstimateAlgae/rotationalVelocity", rotationalVelocity);

    ChassisSpeeds alignmentSpeed = ChassisSpeeds.fromFieldRelativeSpeeds(xVelocity, yVelocity, rotationalVelocity, robotPose.getRotation());
    DogLog.log("EstimateAlgae/alignmentSpeed", alignmentSpeed);

    drivetrain.setControl(request.withSpeeds(alignmentSpeed));
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {}

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}