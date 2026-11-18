// // Copyright (c) FIRST and other WPILib contributors.
// // Open Source Software; you can modify and/or share it under the terms of
// // the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;
import frc.robot.Constants;

import dev.doglog.DogLog;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
//import frc.robot.Constants;
import frc.robot.LimelightHelpers;
import frc.robot.LimelightHelpers.RawFiducial;

public class VisionUpdate extends SubsystemBase {
  /** Creates a new VisionUpdate. */

  // visibility dataType name;
  private CommandSwerveDrivetrain swerve;

  // number of accepted pose estimates
  // private int frontLLEstimatecount = 0;
  // private int backLLEstimatecount = 0;

  //private static final double AREA_THRESHOLD = 0.1;
  //private static final double DIST_THRESHOLD = 4.572; // 15 ft in meters

  private boolean isTowerPoseSet = false;

  //private int[] validIDs = new int[16];

  //private static final double AREA_THRESHOLD = 0.1;
  //private static final double DIST_THRESHOLD = 4.572; // 15 ft in meters

  // private static final Pose2d RED_TOWER = new Pose2d(15.421048, 3.432656, new Rotation2d(Math.PI));
  // private static final Pose2d BLUE_TOWER = new Pose2d(1.092, 4.61, new Rotation2d(0.0));
  //private static final Vector<N3> VISION_STD_DEVS = VecBuilder.fill(.7, .7, 9999999);

  LimelightHelpers.PoseEstimate mt2_front;
  double frontAmbiguity;
  double deviation;

  // used for timestamp of previous periodic loop
  // double frontTimestamp;
  // double backTimestamp;

  public VisionUpdate(CommandSwerveDrivetrain swerve) {
    this.swerve = swerve;
  }

  /** Current robot pose, including accepted vision measurements and odometry. */
  public Pose2d getRobotPose() {
    return swerve.getState().Pose;
  }

  public boolean rejectUpdate(LimelightHelpers.PoseEstimate estimate) {
    if (estimate == null) {
      DogLog.log("VisabelleUpdate/reject reason", "no PoseEstimate");
        return true;
    }

    if (estimate.tagCount == 0) {
        DogLog.log("VisabelleUpdate/reject reason", "no PoseEstimate tag");
        return true;
    }

    if (estimate.rawFiducials.length >= 1) {
      if (estimate.rawFiducials[0].ambiguity > 0.8) {
        DogLog.log("VisabelleUpdate/reject reason", "ambiguity too high");
        return true;
      }
    }

    // angular velocity
    if (swerve.getPigeon2().getAngularVelocityZWorld().getValueAsDouble() > 360.0) {
    DogLog.log("VisabelleUpdate/reject reason", "angular velocity too high");  
      return true;
    }

    // speed
    ChassisSpeeds speeds = swerve.getState().Speeds;

    double linearVelocity = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);

    if (linearVelocity > 5.0) { // TODO: tune
        DogLog.log("VisabelleUpdate/reject reason", "linear velocity too high"); 
        return true;    
    }

    return false;
  }

  public boolean canSeeATag() { 
    mt2_front = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2("limelight-front");
    return (mt2_front.tagCount > 0);
  }
  
  public void setFirstVisionPose() {
    mt2_front = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2("limelight-front");
    
    if (mt2_front.tagCount > 0) {
      swerve.setVisionMeasurementStdDevs(VecBuilder.fill(0.0,0.0,9999999));

      swerve.addVisionMeasurement(
        mt2_front.pose,
        mt2_front.timestampSeconds);
    }
  }

  // set standard deviations based on ambiguity (the lower the ambiguity, the more we trust it)
  public void setStandardDevs(LimelightHelpers.PoseEstimate estimate) {
    String name = "limelight-front";
    double tagCount = LimelightHelpers.getTargetCount(name);
    double distance = estimate.rawFiducials[0].distToCamera;
    double ambiguity = estimate.rawFiducials[0].ambiguity;

    double deviation = 0.75 * distance * Math.pow(ambiguity, 2);
    DogLog.log("deviation", deviation);
    DogLog.log("LL name", name);

    swerve.setVisionMeasurementStdDevs(VecBuilder.fill(deviation, deviation,9999999));
  }

  public double getDeviation(LimelightHelpers.PoseEstimate estimate) {
      String name = "limelight-front";
      double tagCount = LimelightHelpers.getTargetCount(name);
      double distance = estimate.rawFiducials[0].distToCamera;
      double ambiguity = estimate.rawFiducials[0].ambiguity;

      double deviation = 0.75 * distance * Math.pow(ambiguity, 2);

      return deviation;
  }

  @Override
  public void periodic() {
    LimelightHelpers.SetRobotOrientation("limelight-front", (swerve.getPigeon2().getRotation2d().getDegrees()), 0, 0, 0, 0, 0);
    mt2_front = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2("limelight-front");

    if (mt2_front.rawFiducials.length >= 1) {
      frontAmbiguity = mt2_front.rawFiducials[0].ambiguity;
    } else {
      frontAmbiguity = 9999999;
    }
    
    //LimelightHelpers.PoseEstimate chosenPoseEstimate = null;
    DogLog.log("VisabelleUpdate/front limelight pose", mt2_front.pose);
    DogLog.log("VisabelleUpdate/front ambiguity", frontAmbiguity);

    //logging all the tags we can see
    if (mt2_front != null && mt2_front.tagCount > 0) {
      long tagArray[] = new long[mt2_front.tagCount];
      int idx = 0;
      for (RawFiducial fiducial: mt2_front.rawFiducials) {
        tagArray[idx++] = fiducial.id;
      }
      DogLog.log("Front fiducials", tagArray);
    }
    
    // accept only front
    if (!rejectUpdate(mt2_front)) {
      setStandardDevs(mt2_front);

      swerve.addVisionMeasurement(
        mt2_front.pose,
        mt2_front.timestampSeconds);
    }
  }
}
