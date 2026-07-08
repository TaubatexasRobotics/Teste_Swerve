package frc.robot.subsystems.drivetrain;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;

import com.ctre.phoenix6.hardware.Pigeon2;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;


public class Drivetrain extends SubsystemBase {

    public static final double kMaxSpeed = 3.0; // 3 meters per second
    public static final double kMaxAngularSpeed = Math.PI; // 1/2 rotation per second
    public static CommandXboxController m_Controller;

    private final Translation2d m_frontLeftLocation = new Translation2d(0.381, 0.381);
    private final Translation2d m_frontRightLocation = new Translation2d(0.381, -0.381);
    private final Translation2d m_backLeftLocation = new Translation2d(-0.381, 0.381);
    private final Translation2d m_backRightLocation = new Translation2d(-0.381, -0.381);

    private final SwerveModule m_frontLeft = new SwerveModule(46, 56, 36);
    private final SwerveModule m_frontRight = new SwerveModule(47, 57, 37);
    private final SwerveModule m_backLeft = new SwerveModule(48, 58, 38);
    private final SwerveModule m_backRight = new SwerveModule(49, 59, 39);

    private static SwerveModuleState frontLeftState = new SwerveModuleState();
    private static SwerveModuleState frontRightState = new SwerveModuleState();
    private static SwerveModuleState backLeftState = new SwerveModuleState();
    private static SwerveModuleState backRightState = new SwerveModuleState();

    private final Pigeon2 m_gyro = new Pigeon2(62);

    private final SwerveDriveKinematics m_kinematics =
      new SwerveDriveKinematics(
            m_frontLeftLocation, m_frontRightLocation, m_backLeftLocation, m_backRightLocation);

      private final SwerveDriveOdometry m_odometry =
      new SwerveDriveOdometry(
          m_kinematics,
          m_gyro.getRotation2d(),
          new SwerveModulePosition[] {
            m_frontLeft.getPosition(),
            m_frontRight.getPosition(),
            m_backLeft.getPosition(),
            m_backRight.getPosition()
          });

    public Drivetrain(CommandXboxController m_Controller) {
      m_gyro.reset();
      setDefaultCommand(this.driveCommand(m_Controller));
    }
    public void driveTest(Double power){
      m_frontLeft.driveModule(power);
      m_frontRight.driveModule(power);
      m_backLeft.driveModule(power);
      m_backRight.driveModule(power);
    }
    
    /**
   * Sets the desired state for the module.
   *
   * @param power The value of Power have to be between -1 and 1.
   */
    public Command driveTestCommand(Double power){
      return run(()-> this.driveTest(power));
    }
    
    public void getSmartDashboard() {
        SmartDashboard.putNumber("Front left turning encoder", m_frontLeft.getTurningEncoderPosition() * Math.PI * 2);
        SmartDashboard.putNumber("Front right turning encoder", m_frontRight.getTurningEncoderPosition() * Math.PI * 2);
        SmartDashboard.putNumber("Back left turning encoder", m_backLeft.getTurningEncoderPosition() * Math.PI * 2);
        SmartDashboard.putNumber("Back right turning encoder", m_backRight.getTurningEncoderPosition() * Math.PI * 2);

        SmartDashboard.putNumber("Front left driver encoder", m_frontLeft.getDriveEncoderPosition());
        SmartDashboard.putNumber("Front right driver encoder", m_frontRight.getDriveEncoderPosition());
        SmartDashboard.putNumber("Back left driver encoder", m_backLeft.getDriveEncoderPosition());
        SmartDashboard.putNumber("Back right driver encoder", m_backRight.getDriveEncoderPosition());

        SmartDashboard.putNumber("setpoint frontleft", frontLeftState.angle.getRadians());
        SmartDashboard.putNumber("setpoint frontright", frontRightState.angle.getRadians());
        SmartDashboard.putNumber("setpoint backleft", backLeftState.angle.getRadians());
        SmartDashboard.putNumber("setpoin backright", backRightState.angle.getRadians());

        SmartDashboard.putNumber("Pidgeon", m_gyro.getYaw().refresh().getValueAsDouble());
      }

    /**
   * Method to drive the robot using joystick info.
   *
   * @param xSpeed Speed of the robot in the x direction (forward).
   * @param ySpeed Speed of the robot in the y direction (sideways).
   * @param rot Angular rate of the robot.
   * @param fieldRelative Whether the provided x and y speeds are relative to the field.
   */

    public void drive(
      double xSpeed, double ySpeed, double rot, boolean fieldRelative, double periodSeconds) {
    var swerveModuleStates =
        m_kinematics.toSwerveModuleStates(
            ChassisSpeeds.discretize(
                fieldRelative
                    ? ChassisSpeeds.fromFieldRelativeSpeeds(
                        xSpeed, ySpeed, rot, m_gyro.getRotation2d())
                    : new ChassisSpeeds(xSpeed, ySpeed, rot),
                periodSeconds));
    SwerveDriveKinematics.desaturateWheelSpeeds(swerveModuleStates, kMaxSpeed);
    m_frontLeft.setDesiredState(swerveModuleStates[0]);
    m_frontRight.setDesiredState(swerveModuleStates[1]);
    m_backLeft.setDesiredState(swerveModuleStates[2]);
    m_backRight.setDesiredState(swerveModuleStates[3]);

    frontLeftState = swerveModuleStates[0];
    frontRightState = swerveModuleStates[1];
    backLeftState = swerveModuleStates[2];
    backRightState = swerveModuleStates[3];

    }

      /** Updates the field relative position of the robot. */
  public void updateOdometry() {
    m_odometry.update(
        m_gyro.getRotation2d(),
        new SwerveModulePosition[] {
          m_frontLeft.getPosition(),
          m_frontRight.getPosition(),
          m_backLeft.getPosition(),
          m_backRight.getPosition()
        });
    }
  
  public Command driveCommand(CommandXboxController controller) {
    return run(() -> this.drive(controller.getLeftY() * -1, controller.getLeftX() * -1, controller.getRightY(), false, 10));
  }
}
