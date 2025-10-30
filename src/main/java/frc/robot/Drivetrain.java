package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
//import com.ctre.phoenix6.hardware.Pigeon2;
//import frc.robot.SwerveModule;

//import com.revrobotics.spark.SparkLowLevel;
import com.studica.frc.AHRS;


public class Drivetrain {   
    private Translation2d frontLeftLocation = new Translation2d(0.29845, 0.27305);
    private Translation2d frontRightLocation = new Translation2d(0.29845, -0.27305);
    private Translation2d backLeftLocation = new Translation2d(-0.29845, 0.27305);
    private Translation2d backRightLocation = new Translation2d(-0.29845, -0.27304);
    //offsets are in meters from the center of the robot.

    private final SwerveModule m_frontLeft = new SwerveModule(5, 1, 3, false, true, constants.kFrontLeftOffset);
    private final SwerveModule m_frontRight = new SwerveModule(6, 2, 0, false, true, constants.kFrontRightOffset); 
    private final SwerveModule m_backLeft = new SwerveModule(8, 4, 2, false, true, constants.kBackLeftOffset);
    private final SwerveModule m_backRight = new SwerveModule(7, 3, 1, false, true, constants.kBackRightOffset); 

    private final SwerveDriveKinematics m_kinematics = new SwerveDriveKinematics(frontLeftLocation, frontRightLocation, backLeftLocation, backRightLocation);

    private final SwerveDriveOdometry m_odometry;   


    private AHRS navx = new AHRS(AHRS.NavXComType.kMXP_SPI);
    

    //private final Pigeon2 m_gyro = new Pigeon2(13); // not using pigeon

    public double getNavYaw() {
        //System.out.println(-navx.getYaw());
        //System.out.println(navx.getYaw());
        return -navx.getYaw();
        //return navx.getRoll();
    }

    public Drivetrain() {
        navx.reset();

        m_odometry = new SwerveDriveOdometry(
            m_kinematics,
            Rotation2d.fromDegrees(getNavYaw()),
            new SwerveModulePosition[] {
                m_frontLeft.getPosition(),
                m_frontRight.getPosition(),
                m_backLeft.getPosition(),
                m_backRight.getPosition()
            });
        //m_odometry.
    }

    public void drive(double xSpeed, double ySpeed, double rot, boolean fieldRelative, double periodSeconds) {
        var swerveModuleStates =
            m_kinematics.toSwerveModuleStates(
                ChassisSpeeds.discretize(
                    fieldRelative
                        ? ChassisSpeeds.fromFieldRelativeSpeeds(
                            xSpeed, ySpeed, rot, getAngle())
                        : new ChassisSpeeds(xSpeed, ySpeed, rot),
                    periodSeconds));
        SwerveDriveKinematics.desaturateWheelSpeeds(swerveModuleStates, constants.kMaxSpeed);
        SmartDashboard.putNumber("RobotSpeed", Math.abs(xSpeed));
        /*SmartDashboard.putNumber("ySpeed", ySpeed);
        SmartDashboard.putNumber("rotSpeed", rot);*/
        m_frontLeft.setDesiredState(swerveModuleStates[0]);
        m_frontRight.setDesiredState(swerveModuleStates[1]);
        m_backLeft.setDesiredState(swerveModuleStates[2]);
        m_backRight.setDesiredState(swerveModuleStates[3]);
        System.out.print(xSpeed);
        System.out.print(", ");
        System.out.print(ySpeed); //Temporary speed logging (speed i need this)
    }

    public void navReset() {
        navx.reset();
    }

    public void updateOdometry() {
        //System.out.println(getNavYaw());
        m_odometry.update(
            Rotation2d.fromDegrees(getNavYaw()),
            new SwerveModulePosition[] {
                m_frontLeft.getPosition(),
                m_frontRight.getPosition(),
                m_backLeft.getPosition(),
                m_backRight.getPosition()
            });
        SmartDashboard.putNumber("GyroAngle", getNavYaw());
    }

    public SwerveModulePosition[] getModulePositions() {
        return new SwerveModulePosition[] {
                                        m_frontLeft.getPosition(),
                                        m_frontRight.getPosition(),
                                        m_backLeft.getPosition(),
                                        m_backRight.getPosition()};
    }

    public SwerveModuleState[] getModuleStates() {
        return new SwerveModuleState[] {
                                        m_frontLeft.getState(),
                                        m_frontRight.getState(),
                                        m_backLeft.getState(),
                                        m_backRight.getState()};
    }

    public void resetPose(Pose2d pose) {
        m_odometry.resetPosition(Rotation2d.fromDegrees(getNavYaw()), getModulePositions(), pose);
    }

    public Rotation2d getAngle() {
        return m_odometry.getPoseMeters().getRotation();
    }

    public Pose2d getPose() {
        return m_odometry.getPoseMeters();
    }

        
    public double[] getModuleAngles() {
        System.out.println(m_backRight.getAngle());
        return new double[] {
            m_frontLeft.getAngle(),
            m_frontRight.getAngle(),
            m_backLeft.getAngle(),
            m_backRight.getAngle()};
    }

    public double[] getModuleAbsoluteAngles() {
        return new double[] {
            m_frontLeft.getAbsAngle(),
            m_frontRight.getAbsAngle(),
            m_backLeft.getAbsAngle(),
            m_backRight.getAbsAngle()};
    }
}
