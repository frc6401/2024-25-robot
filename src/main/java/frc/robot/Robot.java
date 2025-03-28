// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import java.util.List;

import com.revrobotics.spark.SparkLowLevel;
import com.revrobotics.spark.SparkMax;
import com.studica.frc.AHRS;

import edu.wpi.first.cameraserver.CameraServer;
import edu.wpi.first.cscore.UsbCamera;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.trajectory.Trajectory;
import edu.wpi.first.math.trajectory.TrajectoryConfig;
import edu.wpi.first.math.trajectory.TrajectoryGenerator;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableEntry;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.Timer;
//import frc.robot.Drivetrain;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
//import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.Command;




/**
 * The VM is configured to automatically run this class, and to call the functions corresponding to
 * each mode, as described in the TimedRobot documentation. If you change the name of this class or
 * the package after creating this project, you must also update the build.gradle file in the
 * project.
 */
public class Robot extends TimedRobot {
  /**
   * This function is run when the robot is first started up and should be used for any
   * initialization code.
   */

  //Drivetrain definition
  private final Drivetrain m_drive = new Drivetrain();

  private final Field2d m_field = new Field2d();

  private final TrajectoryConfig config = new TrajectoryConfig(
    Units.feetToMeters(3.0), // Max velocity in meters/sec
    Units.feetToMeters(3.0)  // Max acceleration in meters/sec^2
  );
  
  public double distanceToApril() {
    NetworkTable table = NetworkTableInstance.getDefault().getTable("limelight");
    NetworkTableEntry ty = table.getEntry("ty");
    double targetOffsetAngle_Vertical = ty.getDouble(0.0);

    // how many degrees back is your limelight rotated from perfectly vertical?
    double limelightMountAngleDegrees = 24;

    // distance from the center of the Limelight lens to the floor
    double limelightLensHeightInches = 6.5; 

    // distance from the target to the floor
    double goalHeightInches = 12.25; 

    double angleToGoalDegrees = limelightMountAngleDegrees + targetOffsetAngle_Vertical;
    double angleToGoalRadians = angleToGoalDegrees * (3.14159 / 180.0);

    //calculate distance
    double distanceFromLimelightToGoalInches = (goalHeightInches - limelightLensHeightInches) / Math.tan(angleToGoalRadians);
    return distanceFromLimelightToGoalInches;
  }

  private final Trajectory m_trajectory =
    TrajectoryGenerator.generateTrajectory(
      new Pose2d(0, 0, new Rotation2d(0)),
      List.of(
        new Translation2d(Units.feetToMeters(1), Units.feetToMeters(1)),
        new Translation2d(Units.feetToMeters(2), Units.feetToMeters(-1))
      ),
      new Pose2d(Units.feetToMeters(3), 0, new Rotation2d(0)),
      config
    );
  
  //joystick definitions
  Joystick leftJoy = new Joystick(0);
  Joystick rightJoy = new Joystick(1);
  Joystick operator = new Joystick(2);

  //motor definitions for the rest of the robot
  SparkMax elevatorRight = new SparkMax(11, SparkLowLevel.MotorType.kBrushless);
  SparkMax elevatorLeft = new SparkMax(10, SparkLowLevel.MotorType.kBrushless);
  //SparkMax rightalgae = new SparkMax(12, SparkLowLevel.MotorType.kBrushless);
  //SparkMax leftalgae = new SparkMax(13, SparkLowLevel.MotorType.kBrushless);
  SparkMax coralarm = new SparkMax(16, SparkLowLevel.MotorType.kBrushless);
  SparkMax coralintake = new SparkMax(15, SparkLowLevel.MotorType.kBrushless);
  //SparkMax algaeArm = new SparkMax(14, SparkLowLevel.MotorType.kBrushless);
  SparkMax climberRight = new SparkMax(20, SparkLowLevel.MotorType.kBrushless);
  SparkMax climberLeft = new SparkMax(21, SparkLowLevel.MotorType.kBrushless);
  public double climberInit = climberLeft.getEncoder().getPosition();
  public double elevatorInit = elevatorLeft.getEncoder().getPosition();
  public double coralArmInit = coralarm.getEncoder().getPosition();
  public double desiredElevatorPosition = 0.40476;
  public double desiredCoralArmPosition = -0.07;
  private double[] modeOffsets = new double[5];


  public double limelightDistanceFromGround = (17.0)/(2.54);

  @Override
  public void robotInit() {
    UsbCamera camera1 = CameraServer.startAutomaticCapture(0);
    UsbCamera camera2 = CameraServer.startAutomaticCapture(1);
    NetworkTableEntry cameraSelection = NetworkTableInstance.getDefault().getTable("").getEntry("CameraSelection");
  }

  @Override
  public void robotPeriodic() {
    SmartDashboard.putNumber("distance from bing bong", distanceToApril());
    //System.out.println(coralarm.getEncoder().getPosition());
    double tx = LimelightHelpers.getTX("");  // Horizontal offset from crosshair to target in degrees
     //double ty = LimelightHelpers.getTY("");  // Vertical offset from crosshair to target in degrees
    double ta = LimelightHelpers.getTA("");  // Target area (0% to 100% of image)
    boolean tv = LimelightHelpers.getTV("");  //has a target?
    double dta = 0.0;
    double dtx = 0.0;


    m_drive.updateOdometry();
    m_field.setRobotPose(m_drive.getPose());
    SmartDashboard.putNumber("x pos", m_drive.getPose().getX());
    SmartDashboard.putNumber("y pos", m_drive.getPose().getY());
    SmartDashboard.putNumber("elevator position", elevatorLeft.getEncoder().getPosition());
    SmartDashboard.putNumber("coralarm position", coralarm.getEncoder().getPosition());
    SmartDashboard.putNumber("abs frontLeft", m_drive.getModuleAbsoluteAngles()[0]);
    SmartDashboard.putNumber("abs frontRight", m_drive.getModuleAbsoluteAngles()[1]);
    SmartDashboard.putNumber("abs backLeft", m_drive.getModuleAbsoluteAngles()[2]);
    SmartDashboard.putNumber("abs backRight", m_drive.getModuleAbsoluteAngles()[3]);
    SmartDashboard.putData("Field", m_field); 
    SmartDashboard.putNumber("climber pos", climberLeft.getEncoder().getPosition());
  }

  //variables for movement during autonomous
  public double forward = 0.0;
  public double sideways = 0.0;
  public double rotation = 0.0;
  public Timer clock;
  public int modeNum = -1;
  public double elevatorOffSet = 0;
  //for the coral intake mode
  public double coralIntakeMode = -0.1;
  
  private AHRS navx = new AHRS(AHRS.NavXComType.kMXP_SPI);

  //MODE
  public String mode = "reset";
  public int alignMode = 0;//0-none 1-left 2-right 3-pushing

  @Override
  public void autonomousInit() {
    clock = new Timer();
    clock.start();
    m_field.getObject("trajectory").setTrajectory(m_trajectory);
  }

  public double moveInputAuto = -0.30;

  @Override
  public void autonomousPeriodic() {
    double desiredDistance = 18.5;

    // Parallel execution using Threads
    Runnable driveTask = () -> {
        while (true) {
            double aprilDistance = distanceToApril();
            
            // Stop if too close
            if (aprilDistance < desiredDistance) {
                m_drive.drive(0, 0, 0, true, getPeriod());
                break;
            }

            double moveInputAuto = (desiredDistance - aprilDistance) / 50;

            // Cap driving power
            if (moveInputAuto < -0.3) moveInputAuto = -0.3;
            else if (moveInputAuto > 0.0) moveInputAuto = 0.0;

            SmartDashboard.putNumber("distancediff", moveInputAuto);
            SmartDashboard.putNumber("moveinputAuto", moveInputAuto);

            // Drive continuously with updated speed
            m_drive.drive(
                constants.kMaxSpeed * MathUtil.applyDeadband(moveInputAuto, 0.05),
                constants.kMaxSpeed * MathUtil.applyDeadband(-0.3, 0.05),
                constants.kMaxRotationalSpeed * MathUtil.applyDeadband(0, 0.05),
                true,
                getPeriod()
            );

            try {
                Thread.sleep(50);  // Sleep briefly to prevent overloading
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                break;
            }
        }
    };

    Runnable elevatorTask = () -> {
        while (true) {
            double desiredElevatorPosition = 53.857;
            double currentElevatorPosition = Math.abs(elevatorLeft.getEncoder().getPosition());
            double elevatorDiff = currentElevatorPosition - desiredElevatorPosition;
            double elevatorSpeed = elevatorDiff / 10.0;

            // Cap elevator speed
            if (elevatorSpeed < -0.7) elevatorSpeed = -0.7;
            else if (elevatorSpeed > 0.6) elevatorSpeed = 0.6;

            elevatorLeft.set(-elevatorSpeed);
            elevatorRight.set(elevatorSpeed);

            try {
                Thread.sleep(50);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                break;
            }
        }
    };

    Runnable coralArmTask = () -> {
        while (true) {
            double desiredCoralArmPosition = -16.38093376;
            double currentCoralArmPosition = coralarm.getEncoder().getPosition();
            double coralArmDiff = currentCoralArmPosition - desiredCoralArmPosition;
            double coralArmSpeed = -coralArmDiff / 7.0;

            // Cap coral arm speed
            if (coralArmSpeed > 0.4) coralArmSpeed = 0.4;
            else if (coralArmSpeed < -0.4) coralArmSpeed = -0.4;

            coralarm.set(coralArmSpeed);

            try {
                Thread.sleep(20);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                break;
            }
        }
    };

    Runnable coralIntakeTask = () -> {
        while (true) {
            double aprilDistance = distanceToApril();
            
            if (aprilDistance < desiredDistance) {
                coralintake.set(0);
                break;
            } else {
                coralintake.set(0.3);
            }

            try {
                Thread.sleep(20);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                break;
            }
        }
    };

    // Start tasks in parallel
    new Thread(driveTask).start();
    new Thread(elevatorTask).start();
    new Thread(coralArmTask).start();
    new Thread(coralIntakeTask).start();
}


  @Override
  public void teleopInit() {
    m_drive.navReset();
  }

  @Override
  public void teleopPeriodic() {
    
    //SWERVE DRIVE CODE
    m_drive.drive(
      //constants.kMaxSpeed*MathUtil.applyDeadband(-m_controller.getLeftY(), 0.2),
      constants.kMaxSpeed*MathUtil.applyDeadband(leftJoy.getY()*.5, 0.05),

      //constants.kMaxSpeed*MathUtil.applyDeadband(-m_controller.getLeftX(), 0.2),
      constants.kMaxSpeed*MathUtil.applyDeadband(leftJoy.getX()*.5, 0.05),

      //constants.kMaxRotationalSpeed*MathUtil.applyDeadband(-m_controller.getRightX(), 0.2),
      constants.kMaxRotationalSpeed*MathUtil.applyDeadband(-rightJoy.getX()*.5, 0.05),

      true,
      getPeriod()
    );


    //MODES
    if (operator.getRawButton(11)) {mode = "L1"; modeNum = 1;}
    else if (operator.getRawButton(9)) {mode = "L2"; modeNum = 2;}
    else if (operator.getRawButton(3)) {mode = "intake"; modeNum = 0;}
    else if (operator.getRawButton(7)) {mode = "L3"; modeNum = 3;}
    else if (operator.getRawButton(8)) {mode = "L4"; modeNum = 4;}
    else if (operator.getRawButton(1)) {mode = "reset"; modeNum = -1;}


    if(rightJoy.getRawButton(3)) {
      modeOffsets[modeNum] -= 0.1;
    }  
    if(rightJoy.getRawButton(4)) {
      modeOffsets[modeNum] += 0.1;
    } 
    if(rightJoy.getRawButton(2)) {
      modeOffsets[modeNum] = 0;
    }


    if(leftJoy.getRawButton(3)) {
      elevatorOffSet -= 0.1;
    }  
    if(leftJoy.getRawButton(4)) {
      elevatorOffSet += 0.1;
    } 
    if(leftJoy.getRawButton(2)) {
      elevatorOffSet = 0;
    }


    if (mode.equals("L1")) {desiredElevatorPosition = elevatorOffSet+0.33333; desiredCoralArmPosition = -13.47621822 + modeOffsets[1];;} //trough
    else if (mode.equals("L2")) {desiredElevatorPosition = elevatorOffSet+23.2141; desiredCoralArmPosition = -13.738119125366211 + modeOffsets[2];;} //low
    else if (mode.equals("L3")) {desiredElevatorPosition = elevatorOffSet+53.857; desiredCoralArmPosition = -16.38093376 + modeOffsets[3];;} //mid
    else if (mode.equals("L4")) {desiredElevatorPosition = elevatorOffSet+89.26568603515625; desiredCoralArmPosition = -11.690532684326172 + modeOffsets[4];;}//high    OLD: 84.103, -10.952
    else if (mode.equals("intake")) {desiredElevatorPosition = elevatorOffSet+10.42862; desiredCoralArmPosition = -3.957139 + modeOffsets[0];;} //intake
    else if (mode.equals("reset")) {desiredElevatorPosition = +0.1; desiredCoralArmPosition = -0.1;}//reset
    //System.out.println(desiredElevatorPosition);


    //ELEVATOR
    double currentElevatorPosition = Math.abs(elevatorLeft.getEncoder().getPosition());
    double elevatorSpeed = 0;
    double elevatorDiff = currentElevatorPosition - desiredElevatorPosition;
    
    elevatorSpeed = elevatorDiff/10.0;//set power curve

    if (elevatorSpeed < -0.7) {elevatorSpeed = -0.7;}//cap out powers
    else if (elevatorSpeed > 0.6) {elevatorSpeed = 0.6;}//cap out powers

    elevatorLeft.set(-elevatorSpeed);
    elevatorRight.set(elevatorSpeed);
    
    //CORAL ARM
    double currentCoralArmPosition = coralarm.getEncoder().getPosition();
    double coralArmSpeed = 0;
    double coralArmDiff = currentCoralArmPosition - desiredCoralArmPosition;
    
    coralArmSpeed = -coralArmDiff/7.0;//set power curve

    if (coralArmSpeed > .23) {coralArmSpeed = 0.23;}//cap out powers
    else if (coralArmSpeed < -0.1) {coralArmSpeed = -0.1;}//cap out powers
    coralarm.set(coralArmSpeed);




    /* 
    if (Math.abs(elevatorRight.getEncoder().getPosition()) > 93.5) {
      elevatorLeft.set(0);
      elevatorRight.set(0);
    }
    else{
      if (operator.getY()>0)
      {
        elevatorLeft.set(operator.getY()*.4);
        elevatorRight.set(-operator.getY()*.4);
      }
      else {
        elevatorLeft.set(operator.getY()*.3);
        elevatorRight.set(-operator.getY()*.3);
      }
    }*/
    //System.out.println("---" + elevatorLeft.getEncoder().getPosition());

    
    //CORAL INTAKE
    //0.0 = idle, -0.1=suck
    
    if (leftJoy.getTrigger()) {//in
      coralintake.set(-0.4);
      coralIntakeMode = -0.1;
    } else if (rightJoy.getTrigger()) {//out
      coralintake.set(0.3);
      coralIntakeMode = 0;
    } else { 
      coralintake.set(coralIntakeMode);
    }

    /* 
    //ALGAE INTAKE
    if (operator.getRawButton(5)) {
      rightalgae.set(.5);
      leftalgae.set(-.5);
    } else if (operator.getRawButton(3)) {
      rightalgae.set(-.5);
      leftalgae.set(.5);
    } else {
      rightalgae.set(0);
      leftalgae.set(0);
    }*/

    /*

    //ALGAE ARM    negative goes up
    if (algaeArm.getEncoder().getPosition() <= -2.833331823348999){//if at the top
      algaeArm.set(-.05);
      
    }
    else{
      if (leftJoy.getTrigger()) {
        algaeArm.set(.1);
      } else if (rightJoy.getTrigger()) {
        algaeArm.set(-.5);
      } else {
        algaeArm.set(0);
      }
    }
  */
  
    //CLIMBER for positional testing only.
    /*if(operator.getRawAxis(3) < -0.9) {
      climberRight.set(operator.getY()*0.6);
      climberLeft.set(-operator.getY()*0.6);
    }
    else {
      climberRight.set(0);
      climberLeft.set(0);
    }
  }*/

  double desiredClimberPosition = 0;
  if(operator.getRawAxis(3) < -0.9) {
    desiredClimberPosition = (climberInit - 40);
  }
  else {
    desiredClimberPosition = climberInit;
  }

  double currentClimberPosition = climberLeft.getEncoder().getPosition();
  double climberSpeed = 0;
  double climberArmDiff = currentClimberPosition - desiredClimberPosition;

  climberSpeed = -climberArmDiff/7.0;

  if (climberSpeed > .24) {climberSpeed = 0.24;}
  else if (climberSpeed < -0.24) {climberSpeed = -0.24;}
  climberLeft.set(climberSpeed);
  climberRight.set(-climberSpeed);
  } 
  
  @Override
  public void disabledInit() {}

  @Override
  public void disabledPeriodic() {}

  @Override
  public void testInit() {}

  @Override
  public void testPeriodic() {}

  @Override
  public void simulationInit() {}

  @Override
  public void simulationPeriodic() {}
}
