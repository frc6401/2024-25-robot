package frc.robot;

import com.revrobotics.spark.SparkLowLevel;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.ctre.phoenix6.hardware.CANcoder;
//import com.ctre.phoenix6.hardware.TalonFX;
import com.revrobotics.RelativeEncoder;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
//import frc.robot.constants;

public class SwerveModule {
    private final SparkMax m_driveMotor;
    private final SparkMax m_turningMotor;

    private final RelativeEncoder m_driveEncoder;
    private final RelativeEncoder m_turningEncoder;
    private final CANcoder m_ABSEncoder;

    private final double m_absEncoderOffset;

    private final PIDController m_turningPID = new PIDController(0.1, 0.01, 0.001);
    //private final PIDController m_turningPID = new PIDController(0, 0, 0);

    public SwerveModule(int driveID, int turningID, int absEncoderID, boolean driveIsReversed, boolean turningIsReversed, double absEncoderOffset) {
        m_driveMotor = new SparkMax(driveID, SparkLowLevel.MotorType.kBrushless);
        m_turningMotor = new SparkMax(turningID, SparkLowLevel.MotorType.kBrushless);

        
        SparkMaxConfig driveConfig = new SparkMaxConfig();
        driveConfig.inverted(driveIsReversed); 
        driveConfig
            .encoder
            .positionConversionFactor(constants.kSwerveDriveGearing * Math.PI * constants.kWheelDiameterMeters)
            .velocityConversionFactor(constants.kSwerveDriveGearing * Math.PI * constants.kWheelDiameterMeters / 60.0);
        m_driveMotor.configure(driveConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);


        SparkMaxConfig turningConfig = new SparkMaxConfig();
        turningConfig.inverted(turningIsReversed);
        turningConfig
            .encoder
            .positionConversionFactor(constants.kSwerveTurningGearing * Math.PI * 2.0)
            .velocityConversionFactor(constants.kSwerveTurningGearing * Math.PI * 2.0 / 60.0);
        m_turningMotor.configure(turningConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);


        //m_driveMotor.setInverted(driveIsReversed);
        //m_turningMotor.setInverted(turningIsReversed);

        m_driveEncoder = m_driveMotor.getEncoder();
        //m_driveEncoder.setPositionConversionFactor(constants.kSwerveDriveGearing * Math.PI * constants.kWheelDiameterMeters);
        //m_driveEncoder.setVelocityConversionFactor(constants.kSwerveDriveGearing * Math.PI * constants.kWheelDiameterMeters / 60.0);

        m_turningEncoder = m_turningMotor.getEncoder();
        //m_turningEncoder.setPositionConversionFactor(constants.kSwerveTurningGearing * Math.PI * 2.0);
        //m_turningEncoder.setVelocityConversionFactor(constants.kSwerveTurningGearing * Math.PI * 2.0 / 60.0);

        m_absEncoderOffset = absEncoderOffset;
        m_ABSEncoder = new CANcoder(absEncoderID);

        m_turningEncoder.setPosition(getAbsAngle());

        m_turningPID.enableContinuousInput(-Math.PI, Math.PI);
    }

    public SwerveModuleState getState() {
        return new SwerveModuleState(m_driveEncoder.getVelocity(), getAngleRotation2d());
    }

    public SwerveModulePosition getPosition() {
        return new SwerveModulePosition(m_driveEncoder.getPosition(), getAngleRotation2d());
    }

    public double getAbsAngle() {
        return wrapAngle(Double.valueOf(m_ABSEncoder.getPosition().getValue().toString().replace("R",""))*2*Math.PI-m_absEncoderOffset);
    }

    public double getAngle() {
        return m_turningEncoder.getPosition();
    }

    public Rotation2d getAngleRotation2d() {
        return Rotation2d.fromRadians(getAngle());
    }

    public double wrapAngle(double angle) {
        return (angle+Math.PI)%(2*Math.PI)-Math.PI;
    }

    public void setDesiredState(SwerveModuleState desiredState) {
        desiredState.optimize(getAngleRotation2d());
        
        //state.speedMetersPerSecond *= state.angle.minus(getAngleRotation2d()).getCos();

        m_driveMotor.set(desiredState.speedMetersPerSecond / constants.kMaxSpeed);
        
        m_turningMotor.set(m_turningPID.calculate(getAngle(), desiredState.angle.getRadians()));
    }
}
