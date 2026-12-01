// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import java.util.Optional;

import com.ctre.phoenix6.hardware.Pigeon2;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.PathPlannerPath;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.FieldConstants;
import frc.robot.Constants.PathPlannerConstants;
import frc.robot.Constants.RobotConstants;
import frc.robot.VPose2d;
import frc.robot.util.LimelightHelpers;

public class Drivetrain extends SubsystemBase {
  static double kMaxSpeed = Constants.DriveConstants.kMaxTranslationalVelocity;
  static double kMaxAngularSpeed = Constants.DriveConstants.kMaxRotationalVelocity;
  private final SwerveDriveKinematics m_kinematics = DriveConstants.kDriveKinematics;
  Field2d field = new Field2d();
 
  private LimelightHelpers limelightHelper;
  private String limelight1 = Constants.LimelightConstants.Limelight1;
  private String limelight2 = Constants.LimelightConstants.Limelight2;
  public boolean doRejectUpdate1 = true;
  public boolean doRejectUpdate2 = true;
  LimelightHelpers.PoseEstimate mt2_1, mt2_2, mt1_1, mt1_2; //End


  private final SwerveModule m_frontLeft =
      new SwerveModule(
          "FL",
          Constants.DriveConstants.kFrontLeftDriveMotorPort,
          DriveConstants.kFrontLeftTurningMotorPort,
          DriveConstants.kFrontLeftAbsoluteEncoderPort);
  private final SwerveModule m_frontRight =
      new SwerveModule(
          "FR",
          DriveConstants.kFrontRightDriveMotorPort,
          DriveConstants.kFrontRightTurningMotorPort,
          DriveConstants.kFrontRightAbsoluteEncoderPort);
  private final SwerveModule m_backLeft =
      new SwerveModule(
          "BL",
          DriveConstants.kBackLeftDriveMotorPort,
          DriveConstants.kBackLeftTurningMotorPort,
          DriveConstants.kBackLeftAbsoluteEncoderPort);
  private final SwerveModule m_backRight =
      new SwerveModule(
          "BR",
          DriveConstants.kBackRightDriveMotorPort,
          DriveConstants.kBackRightTurningMotorPort,
          DriveConstants.kBackRightAbsoluteEncoderPort);

  private SwerveModule[] modules = {m_frontLeft, m_frontRight, m_backLeft, m_backRight};
  private final Pigeon2 m_gyro = new Pigeon2(0);
  private final SwerveDriveOdometry m_odometry =
      new SwerveDriveOdometry(
          DriveConstants.kDriveKinematics1,
          m_gyro.getRotation2d(),
          new SwerveModulePosition[] {
            m_frontLeft.getPosition(),
            m_frontRight.getPosition(),
            m_backLeft.getPosition(),
            m_backRight.getPosition()
          });
  
  private final SwerveDrivePoseEstimator m_poseEstimator =
    new SwerveDrivePoseEstimator(
        m_kinematics,
        m_gyro.getRotation2d(),
        new SwerveModulePosition[] {
          m_frontLeft.getPosition(),
          m_frontRight.getPosition(),
          m_backLeft.getPosition(),                                                                 
          m_backRight.getPosition()
         },
        new Pose2d(),
        VecBuilder.fill(0.05, 0.05, Units.degreesToRadians(5)),
        VecBuilder.fill(0.2, 0.2, Units.degreesToRadians(20)));

  /** Creates a new Drivetrain. */
  public Drivetrain() {
    if (Constants.LIMELIGHT_AVALABLE){
    limelightHelper = new LimelightHelpers();
    }
    resetGyro();
    for (SwerveModule module : modules) {
      module.resetDriveEncoder();
      module.initializeRelativeTurningEncoder();

    }
    
    //Pathplanner Autobuilder
    try {
      RobotConfig config = RobotConfig.fromGUISettings();
      // Configure AutoBuilder
      AutoBuilder.configure(
        this::getPoseEstimatorPose, 
        this::resetPoseEstimatorPose, 
        this::getChassisSpeeds, 
        this::drive, 
        new PPHolonomicDriveController(
          DriveConstants.translationConstants,
          DriveConstants.rotationConstants
        ),
        config,
        () -> {
            // Boolean supplier that controls when the path will be mirrored for the red alliance
            // This will flip the path being followed to the red side of the field.
            // THE ORIGIN WILL REMAIN ON THE BLUE SIDE

            var alliance = DriverStation.getAlliance();
            if (alliance.isPresent()) {
                return alliance.get() == DriverStation.Alliance.Red;
            }
            return false;
        },
        this
      );
      //System.out.println("IF I SEE THIS LINE THAT MEANS THAT THE TRY PART OF THE TRY CATCH IS WORKING AND THERE ISN'T AN ERROR INSIDE THE TRY");
    }catch(Exception e){
      DriverStation.reportError("Failed to load PathPlanner config and configure AutoBuilder", e.getStackTrace());
      e.printStackTrace();
    }
    
  
  }
  @Override
  public void periodic() {

    updatePoseEstimator();
    field.setRobotPose(getPoseEstimatorPose());
    SmartDashboard.putData("Field", field);
    SmartDashboard.putNumber("BL drive Current", m_backLeft.getDrivecurrent());
    SmartDashboard.putNumber("FL drive Current", m_frontLeft.getDrivecurrent());
    SmartDashboard.putNumber("BR drive Current", m_backRight.getDrivecurrent());
    SmartDashboard.putNumber("BL steer Current", m_backLeft.getSteerCurrent());
    SmartDashboard.putNumber("FL steer Current", m_frontLeft.getSteerCurrent());
    SmartDashboard.putNumber("BR steer Current", m_backRight.getSteerCurrent());
    //SmartDashboard.putNumber("front Left Velocity", m_frontLeft.getVelocity());
    
    
    // This method will be called once per scheduler run
  }




  public void BreakMode() {
    m_frontLeft.BreakMode();
    m_frontRight.BreakMode();
    m_backLeft.BreakMode();
    m_backRight.BreakMode();
  }

  public void CoastMode() {
    m_frontLeft.CoastMode();
    m_frontRight.CoastMode();
    m_backLeft.CoastMode();
    m_backRight.CoastMode();
  }

  public void resetGyro(){
    m_gyro.reset();
  }
  public void setGyro(double angle){
    m_gyro.setYaw(angle);
  }
  /**angle is where we want driving forward to be. */
  public void setGyroOffset(double angle){
    gyro_offset = m_poseEstimator.getEstimatedPosition().getRotation().getDegrees() - angle;
  }

  public Rotation2d getHeading() {
    return m_gyro.getRotation2d();
  }



  /** return a Rotation2d representing the heading of the robot
     * described in radians clockwise from forward
     */
  public Rotation2d getRotation2d() {
    return Rotation2d.fromDegrees(getHeading().getDegrees()+gyro_offset);
  }

  public ChassisSpeeds getChassisSpeeds() {
    return DriveConstants.kDriveKinematics.toChassisSpeeds(getModuleStates());
  }

  public void drive(ChassisSpeeds chassisSpeeds) {
    var swerveModuleStates =
        DriveConstants.kDriveKinematics.toSwerveModuleStates(
            ChassisSpeeds.discretize(chassisSpeeds, RobotConstants.kPeriod));
    SwerveDriveKinematics.desaturateWheelSpeeds(swerveModuleStates, kMaxSpeed);
    
    setModuleStates(swerveModuleStates);
  }
  
  public void setModuleStates(SwerveModuleState[] desiredStates) {
    for (SwerveModuleState state:desiredStates){
      state.angle= new Rotation2d(-state.angle.getRadians()); //The encoder won't let us invert it 
    }
    SwerveDriveKinematics.desaturateWheelSpeeds(desiredStates, DriveConstants.kPhysicalMaxSpeedMetersPerSecond);
    m_frontLeft.setDesiredState(desiredStates[0]);
    m_frontRight.setDesiredState(desiredStates[1]);
    m_backLeft.setDesiredState(desiredStates[2]);
    m_backRight.setDesiredState(desiredStates[3]);
    //SmartDashboard.putNumber("Module Turnin Target", desiredStates[0].angle.getRotations());
  }

  /**Update the estimate of the robot Pose 
   * based on odometry
   * and any detectable April tags
  */
  int counter=0;
  double gyro_offset;
  public void updatePoseEstimator() {
    m_poseEstimator.update(m_gyro.getRotation2d(),
                          new SwerveModulePosition[] {                                  
                          m_frontLeft.getPosition(),
                          m_frontRight.getPosition(),
                          m_backLeft.getPosition(),
                          m_backRight.getPosition()
    });
    if (Constants.LIMELIGHT_AVALABLE){      //TODO CHRIS'S LIMELIGHT WORK.
      if (counter >=101){
          limelightHelper.SetRobotOrientation(limelight1, m_poseEstimator.getEstimatedPosition().getRotation().getDegrees(), 0, 0, 0, 0, 0);
          mt2_1 = limelightHelper.getBotPoseEstimate_wpiBlue_MegaTag2(limelight1);
        if (mt2_1.tagCount <1){
          doRejectUpdate1 = true;
        } else doRejectUpdate1 = false;
          if(!doRejectUpdate1){
            m_poseEstimator.setVisionMeasurementStdDevs(VecBuilder.fill(0.02, 0.02, Units.degreesToRadians(99999999)));
            m_poseEstimator.addVisionMeasurement(mt2_1.pose, mt2_1.timestampSeconds);
        }

        limelightHelper.SetRobotOrientation(limelight2, m_poseEstimator.getEstimatedPosition().getRotation().getDegrees(), 0, 0, 0, 0, 0);
        mt2_2 = limelightHelper.getBotPoseEstimate_wpiBlue(limelight2);
        if (mt2_2.tagCount <1){
          doRejectUpdate2 = true;
        } else doRejectUpdate2 = false;
        if(!doRejectUpdate2){
          m_poseEstimator.setVisionMeasurementStdDevs(VecBuilder.fill(0.02, 0.02, Units.degreesToRadians(99999999)));
          //m_poseEstimator.addVisionMeasurement(mt2_2.pose, mt2_2.timestampSeconds);
        }
      } else{
          mt1_1 = limelightHelper.getBotPoseEstimate_wpiBlue(limelight1);
        if (mt1_1.tagCount == 0){
          doRejectUpdate1 = true;
        } else doRejectUpdate1 = false;
          if(!doRejectUpdate1){
                          System.out.println("MT1");

            m_poseEstimator.addVisionMeasurement(mt1_1.pose, mt1_1.timestampSeconds);
        }

        mt1_2 = limelightHelper.getBotPoseEstimate_wpiBlue_MegaTag2(limelight2);
        if (mt1_2.tagCount == 0){
          doRejectUpdate2 = true;
        } else doRejectUpdate2 = false;
        if(!doRejectUpdate2){
          m_poseEstimator.addVisionMeasurement(mt1_2.pose, mt1_2.timestampSeconds);
        }
      } 
    }
    if (counter < 105)
    counter ++;
    if(counter == 100){
      setGyroOffset(getHeading().getDegrees());
      //setGyro(m_poseEstimator.getEstimatedPosition().getRotation().getDegrees());
    }
    
    SmartDashboard.putNumber("Robot X Pos", m_poseEstimator.getEstimatedPosition().getX());
    SmartDashboard.putNumber("Robot Y Pos", m_poseEstimator.getEstimatedPosition().getY());
    SmartDashboard.putNumber("Robot Degrees Rotation", m_poseEstimator.getEstimatedPosition().getRotation().getDegrees());
    SmartDashboard.putNumber("Pigeon Reading", getHeading().getDegrees());
  }

  public SwerveModulePosition[] getModulePositions() {
    return new SwerveModulePosition[] {
      m_frontLeft.getPosition(),
      m_frontRight.getPosition(),
      m_backLeft.getPosition(),
      m_backRight.getPosition()
    };
  }
  public SwerveModuleState[] getModuleStates() {
    return new SwerveModuleState[] {
      m_frontLeft.getState(),
      m_frontRight.getState(),
      m_backLeft.getState(),
      m_backRight.getState()
    };
  }
  
  public Pose2d getPoseEstimatorPose() {
    return m_poseEstimator.getEstimatedPosition();
  }
  public void resetPoseEstimatorPose(Pose2d pose) {
    m_poseEstimator.resetPosition(getHeading(), getModulePositions(), pose);
  }

  public VPose2d getVecToHub(Optional<Alliance> alliance){
    VPose2d whereIam = new VPose2d(getPoseEstimatorPose());
    VPose2d diff = new VPose2d(getPoseEstimatorPose());
    if(alliance.get() == Alliance.Red){diff = FieldConstants.VPose2dRedHub.minus(whereIam);}
    if (alliance.get() == Alliance.Blue) {diff = FieldConstants.VPose2dBlueHub.minus(whereIam);}
    return diff;
  }

  VPose2d whereToGo;
  public Pose2d getTorange(Optional<Alliance> alliance, double MaxRange){
    VPose2d whereIam = new VPose2d(getPoseEstimatorPose());
    VPose2d diff = getVecToHub(alliance);
    double dist = diff.norm() - MaxRange;
    whereToGo = whereIam.plus(diff.unit().scalarProd(dist));
    double theta = Units.radiansToDegrees(Math.atan(diff.Y()/diff.X()));
    if (alliance.get()==Alliance.Red) if(theta<0) theta+=180; else theta-=180;
    //if (alliance.get()==Alliance.Red) theta=(theta*-1)+90;
        SmartDashboard.putNumber("theta", theta);

    return new Pose2d(whereToGo.X(), whereToGo.Y(), new Rotation2d(Units.degreesToRadians(theta)));
    
  }

  public double distToGo(){
    VPose2d whereIam = new VPose2d(getPoseEstimatorPose());
    if (whereToGo == null) return 0.;
    return whereToGo.minus(whereIam).norm();
  }


 /**Contructs and runs a path to the given path name avoiding obsticals outlinned in navgrid.json. Uses the
   * normal constraints of the robot as path constraints.
   * @param pathname The name of the path file in the deploy/pathplanner/paths file.
   * Will only print out "FAIL" if the file name does not exist.
  */
  public Command pathfindToPath(String pathname) {
    PathPlannerPath path;
    try{
      path = PathPlannerPath.fromPathFile(pathname);
      return AutoBuilder.pathfindThenFollowPath(path, PathPlannerConstants.pathConstraints);
    } catch(Exception e){
      e.getStackTrace();
      return new InstantCommand(()->System.out.println("FAIL"));
    }
  }
  /**Contructs and runs a path to the given pose avoiding obsticals outlinned in navgrid.json
   * @param x The x cordinate of the target position 
   * @param y The y cordinate of the target position
   * @param rotation the Rotation 2d value of the target position in degrees
   * @param goalEndVelocity The velocity of the robot at the end of the path. 0 is required to stop at the target pose.
   * A value > 0 may be used to keep the robot up to speed for the driver to take over.
   */
  public Command pathfindToPose(double x, double y, double rotation, double goalEndVelocity) {
    Rotation2d rotation2d = new Rotation2d(Units.degreesToRadians(rotation));
    Pose2d targetPose = new Pose2d(x, y, rotation2d);
    return AutoBuilder.pathfindToPose(targetPose, PathPlannerConstants.pathConstraints, goalEndVelocity);
  }

  public Command pathfindToPose(Pose2d targetPose, double goalEndVelocity) {
    return AutoBuilder.pathfindToPose(targetPose, PathPlannerConstants.pathConstraints, goalEndVelocity);
  }

  public Command pathfindToPoseOrPath(Pose2d targetPose, double goalEndVelocity, String pathname){
    if (pathname==FieldConstants.noPath){
      return AutoBuilder.pathfindToPose(targetPose, PathPlannerConstants.pathConstraints, goalEndVelocity);
    } else {
      PathPlannerPath path;
      System.out.println(pathname);

      try{
        path = PathPlannerPath.fromPathFile(pathname);
        return AutoBuilder.pathfindThenFollowPath(path, PathPlannerConstants.pathConstraints);
      } catch(Exception e){
        e.getStackTrace();
        return new InstantCommand(()->System.out.println("FAIL"));
      }
    }
  }

  boolean enabled= false;
    /** In disabledPeriodic or before match starts*/
  public void LimeLightIMUDisableMode(){
    enabled = false;
    LimelightHelpers.SetIMUMode(limelight1, 1); // Seed internal IMU
  }
  /**Complementary filter fuses internal IMU with external yaw from SetRobotOrientation(). This is the recommended mode, as the internal IMU's 1khz update rate is utilized for frame-by-frame motion while the robot's IMU corrects for any drift over time. */
  public void LimeLightIMUEnabledMode(){
    LimelightHelpers.SetIMUMode(limelight1, 4); // Seed internal IMU
    enabled = true;


  }

}
