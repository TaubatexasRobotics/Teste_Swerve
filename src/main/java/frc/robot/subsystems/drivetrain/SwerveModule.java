package frc.robot.subsystems.drivetrain;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.units.measure.Distance;
import static edu.wpi.first.units.Units.Meters;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.CANcoderConfigurator;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;

public class SwerveModule {
    private static final double kWheelRadius = 0.0508;
    private static final double KgearRatio = 5.27;

    private static final double kModuleMaxAngularVelocity = Math.PI;
    private static final double kModuleMaxAngularAcceleration =  2 * Math.PI; // radians per second squared
    
    private final TalonFX m_driveMotor;
    private final SparkMax m_turningMotor;

    private final  CANcoder m_turningEncoder;

        // Gains are for example purposes only - must be determined for your own robot!
    private final PIDController m_drivePIDController = new PIDController(1, 0, 0);

    // Gains are for example purposes only - must be determined for your own robot!
    private final ProfiledPIDController m_turningPIDController =
        new ProfiledPIDController(
            1,
            0,
            0,
            new TrapezoidProfile.Constraints(
                kModuleMaxAngularVelocity, kModuleMaxAngularAcceleration));
    
    // Gains are for example purposes only - must be determined for your own robot!
    private final SimpleMotorFeedforward m_driveFeedforward = new SimpleMotorFeedforward(1, 3);
    private final SimpleMotorFeedforward m_turnFeedforward = new SimpleMotorFeedforward(1, 0.5);

      /**
   * Constructs a SwerveModule with a drive motor, turning motor, drive encoder and turning encoder.
   *
   * @param driveMotorAndEncoderID ID for the drive motor and drive enocder.
   * @param turningMotorID ID for the turning motor.
   * @param turningEncoderID ID for the turning encoder
   */

   public SwerveModule(
      int driveMotorAndEncoderID,
      int turningMotorID,
      int turningEncoderID) {
    m_driveMotor = new TalonFX(driveMotorAndEncoderID);
    m_turningMotor = new SparkMax(turningMotorID, MotorType.kBrushless);
    m_driveMotor.setPosition(0.0);
    m_turningEncoder = new CANcoder(turningEncoderID);

}
  /**
   * Sets the desired state for the module.
   *
   * @param power The value of Power have to be between -1 and 1.
   */
  public void driveModule(Double power) {
    m_driveMotor.set(power);
  
  }
    /**
     * Absolute Position of the device. The possible range is documented
     * below; however, the exact expected range is determined by the
     * AbsoluteSensorDiscontinuityPoint. This position is affected by the
     * MagnetSensor configs and the user-set position via setPosition().
     */

  public Double getTurningEncoderPosition() {
    return m_turningEncoder.getAbsolutePosition().refresh().getValueAsDouble();
  }
      /**
     * Position of the device in mechanism rotations. This can be the
     * position of a remote sensor and is affected by the
     * RotorToSensorRatio and SensorToMechanismRatio configs, as well as
     * calls to setPosition.
    */
  public Double getDriveEncoderPosition() {
    return m_driveMotor.getPosition().refresh().getValueAsDouble();
  }

  public Distance getMechanismDistance() {
      double motorRotations = m_driveMotor.getPosition().refresh().getValueAsDouble();
      double distanceInMeters = (motorRotations * kWheelRadius * 2 * Math.PI) / KgearRatio;
      
      return Meters.of(distanceInMeters);}

    public Double getMetersPerSec() {
      double motorRotations = m_driveMotor.getVelocity().refresh().getValueAsDouble();
      double distanceInMetersPerSecond = (motorRotations * kWheelRadius * 2 * Math.PI) / KgearRatio;

      return distanceInMetersPerSecond;
    }


  /**
   * Returns the current state of the module.
   *
   * @return The current state of the module.
   */

  public SwerveModuleState getState() {
    return new SwerveModuleState(
        this.getMetersPerSec(), new Rotation2d(m_turningEncoder.getAbsolutePosition().refresh().getValue()));
  }


  /**
   * Returns the current position of the module.
   *
   * @return The current position of the module.
   */

  public SwerveModulePosition getPosition() {
    return new SwerveModulePosition(
    this.getMechanismDistance(), new Rotation2d(m_turningEncoder.getAbsolutePosition().refresh().getValue()));
  }



  /**
   * Sets the desired state for the module.
   *
   * @param desiredState Desired state with speed and angle.
   */
  public void setDesiredState(SwerveModuleState desiredState) {
    Rotation2d encoderRotation = new Rotation2d(m_turningEncoder.getAbsolutePosition().refresh().getValue());
    
    // Optimize the reference state to avoid spinning further than 90 degrees
    desiredState.optimize(encoderRotation);

    // Scale speed by cosine of angle error. This scales down movement perpendicular to the desired
    // direction of travel that can occur when modules change directions. This results in smoother
    // driving.
    desiredState.cosineScale(encoderRotation);

    // Calculate the drive output from the drive PID controller.
    final double driveOutput =
        m_drivePIDController.calculate(this.getMetersPerSec(), desiredState.speedMetersPerSecond);

    final double driveFeedforward = m_driveFeedforward.calculate(desiredState.speedMetersPerSecond);

    // Calculate the turning motor output from the turning PID controller.
    final double turnOutput =
        m_turningPIDController.calculate(
            m_turningEncoder.getAbsolutePosition().refresh().getValueAsDouble() * Math.PI, desiredState.angle.getRadians());

    final double turnFeedforward =
        m_turnFeedforward.calculate(m_turningPIDController.getSetpoint().velocity);

    m_driveMotor.setVoltage(driveOutput + driveFeedforward);
    m_turningMotor.setVoltage(turnOutput + turnFeedforward);
    }
}

