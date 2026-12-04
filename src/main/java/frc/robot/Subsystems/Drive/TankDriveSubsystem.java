package frc.robot.Subsystems.Drive;

// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Volts;

import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;

import edu.wpi.first.units.measure.MutDistance;
import edu.wpi.first.units.measure.MutLinearVelocity;
import edu.wpi.first.units.measure.MutVoltage;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Constants;
import frc.robot.Constants.TankDriveConstants;
import frc.robot.CustomTypes.Helpers;

public class TankDriveSubsystem extends SubsystemBase {

  // ===========================================================================
  // #region MOTORS & CONTROLLERS
  // ===========================================================================
  //TODO: check motor idles, should be kbreak and make sure nothing is inversed in motor configs
  private SparkFlex leftLeaderMotor;
  private SparkFlex rightLeaderMotor;

  @SuppressWarnings("unused")
  private SparkFlex leftFollowerMotor;
  @SuppressWarnings("unused")
  private SparkFlex rightFollowerMotor;

  private SparkClosedLoopController leftMotorController;
  private SparkClosedLoopController rightMotorController;

  // ===========================================================================
  // #region SYSID STATE
  // ===========================================================================

  // Mutable unit objects reused each log cycle (avoids garbage)
  private final MutVoltage m_leftVoltage = Volts.mutable(0);
  private final MutDistance m_leftDistance = Meters.mutable(0);
  private final MutLinearVelocity m_leftVelocity = MetersPerSecond.mutable(0);
  private final MutVoltage m_rightVoltage = Volts.mutable(0);
  private final MutDistance m_rightDistance = Meters.mutable(0);
  private final MutLinearVelocity m_rightVelocity = MetersPerSecond.mutable(0);

  private SysIdRoutine sysIdRoutine;

  // ===========================================================================
  // #region CONSTRUCTOR
  // ===========================================================================

  /** Creates a new TankDriveSubsystem. */
  public TankDriveSubsystem() {
    initMotors();
    initSysId(); // must run after initMotors() so the motors exist
  }

  // ===========================================================================
  // #region INITIALIZATION
  // ===========================================================================

  private void initMotors() {
    //instantaite leaders
    var leftLeader  = Helpers.InstantiateFlex(TankDriveConstants.LEFT_LEADER_DATA);
    var rightLeader = Helpers.InstantiateFlex(TankDriveConstants.RIGHT_LEADER_DATA);
    //set values
    leftLeaderMotor = leftLeader.getMotor();
    leftMotorController = leftLeader.getMotorController();
    rightLeaderMotor = rightLeader.getMotor();
    rightMotorController = rightLeader.getMotorController();
    // instantiate followers
    leftFollowerMotor  = Helpers.InstantiateFollowerFlex(TankDriveConstants.LEFT_FOLLOWER_DATA, leftLeaderMotor, true);
    rightFollowerMotor = Helpers.InstantiateFollowerFlex(TankDriveConstants.RIGHT_FOLLOWER_DATA, rightLeaderMotor, true);

    //make tunable
    TankDriveConstants.DRIVE_PID.tunable("Drive", leftLeaderMotor, rightLeaderMotor);
  }

  /** Builds the SysId routine. */
  private void initSysId() {
    sysIdRoutine = new SysIdRoutine(
        new SysIdRoutine.Config(),
        new SysIdRoutine.Mechanism(
            // apply voltage (sign-corrected so positive = robot forward)
            volts -> {
              leftLeaderMotor.setVoltage(volts.in(Volts) * leftSign());
              rightLeaderMotor.setVoltage(volts.in(Volts) * rightSign());
            },
            // log voltage, position, velocity (sign-corrected so forward = positive)
            log -> {
              //left motor
              log.motor("drive-left")
                  //log voltage
                  .voltage(m_leftVoltage.mut_replace(leftLeaderMotor.getAppliedOutput() * leftLeaderMotor.getBusVoltage() * leftSign(), Volts))
                  //log position
                  .linearPosition(m_leftDistance.mut_replace(getLeftDistanceMeters() * leftSign(), Meters))
                  //log velocity
                  .linearVelocity(m_leftVelocity.mut_replace(getLeftVelocityMetersPerSecond() * leftSign(), MetersPerSecond));
              //right motor
              log.motor("drive-right")
                  //log voltage
                  .voltage(m_rightVoltage.mut_replace(rightLeaderMotor.getAppliedOutput() * rightLeaderMotor.getBusVoltage() * rightSign(), Volts))
                  //log position
                  .linearPosition(m_rightDistance.mut_replace(getRightDistanceMeters() * rightSign(), Meters))
                  //log velocity
                  .linearVelocity(m_rightVelocity.mut_replace(getRightVelocityMetersPerSecond() * rightSign(), MetersPerSecond));
            },
            this));
  }

  // ===========================================================================
  // #region DRIVING
  // ===========================================================================

  /**
   *
   * @param xSpeed
   * meters per second
   * @param zRotation
   * degrees per second, positive is Counter Clockwise
   */
  public void arcadeDrive(double xSpeed, double zRotation) {

    zRotation *= -1; // reverse rotation

    //limit x speeds
    xSpeed = Math.min(xSpeed, Constants.TankDriveConstants.MAX_X_SPEED);
    xSpeed = Math.max(xSpeed, -Constants.TankDriveConstants.MAX_X_SPEED);
    //limit z speeds
    zRotation = Math.min(zRotation, Constants.TankDriveConstants.MAX_Z_ROTATION);
    zRotation = Math.max(zRotation, -Constants.TankDriveConstants.MAX_Z_ROTATION);

    //convert z rotation to meters per second
    double zRotationMetersPerSecond = (Math.toRadians(zRotation) * (Constants.TankDriveConstants.TRACK_WIDTH / 2)) * -1;

    //calculate left and right speeds
    double leftSpeed = xSpeed - zRotationMetersPerSecond;
    double rightSpeed = xSpeed + zRotationMetersPerSecond;

    //saturate speeds if needed
    double greaterInput = Math.max(Math.abs(xSpeed), Math.abs(zRotationMetersPerSecond));
    double lesserInput = Math.min(Math.abs(xSpeed), Math.abs(zRotationMetersPerSecond));
    if (greaterInput == 0.0) {
      leftSpeed = 0;
      rightSpeed = 0;
    } else {
      double saturatedInput = (greaterInput + lesserInput) / greaterInput;
      leftSpeed /= saturatedInput;
      rightSpeed /= saturatedInput;
    }

    //drive the wheels
    wheelDrive(leftSpeed, rightSpeed * -1);
  }

  /**
   * Drives the robot using individual wheel speeds.
   * @param leftSpeed - meters per second
   * @param rightSpeed - meters per second
   */
  private void wheelDrive(double leftSpeed, double rightSpeed) {
    double leftRPM = leftSpeed * TankDriveConstants.CONVERSION_FACTOR;
    double rightRPM = rightSpeed * TankDriveConstants.CONVERSION_FACTOR;

    SmartDashboard.putNumber("right rpm goal", rightRPM);
    SmartDashboard.putNumber("left rpm goal", leftRPM);

    // Clear the I accumulator if both speeds are zero to prevent integral windup
    if (leftSpeed == 0 && rightSpeed == 0) {
      clearIAccum();
    }

    leftMotorController.setSetpoint(leftRPM * TankDriveConstants.FORWARD, ControlType.kVelocity);
    rightMotorController.setSetpoint(rightRPM * TankDriveConstants.FORWARD, ControlType.kVelocity);
  }

  /**
   * Clears the I accumulator for both left and right motor controllers.
   * This is useful to prevent integral windup when changing setpoints or stopping the robot.
   */
  public void clearIAccum() {
    leftMotorController.setIAccum(0);
    rightMotorController.setIAccum(0);
  }

  // ===========================================================================
  // #region SENSOR READINGS
  // ===========================================================================

  // meters = motor rotations / gear ratio * wheel circumference
  public double getLeftDistanceMeters() {
    return leftLeaderMotor.getEncoder().getPosition() / TankDriveConstants.GEAR_RATIO * Math.PI * TankDriveConstants.WHEEL_DIAMETER;
  }

  public double getRightDistanceMeters() {
    return rightLeaderMotor.getEncoder().getPosition() / TankDriveConstants.GEAR_RATIO * Math.PI * TankDriveConstants.WHEEL_DIAMETER;
  }

  // meters/sec = (motor RPM / 60) / gear ratio * wheel circumference
  public double getLeftVelocityMetersPerSecond() {
    return leftLeaderMotor.getEncoder().getVelocity() / 60.0 / TankDriveConstants.GEAR_RATIO * Math.PI * TankDriveConstants.WHEEL_DIAMETER;
  }

  public double getRightVelocityMetersPerSecond() {
    return rightLeaderMotor.getEncoder().getVelocity() / 60.0 / TankDriveConstants.GEAR_RATIO * Math.PI * TankDriveConstants.WHEEL_DIAMETER;
  }

  // ===========================================================================
  // #region SYSID
  // ===========================================================================

  /**
   * Sign each motor needs so that "robot moves forward" is positive.
   * Matches how wheelDrive() commands the motors: the left motor gets
   * FORWARD, the right motor gets -FORWARD (because of the * -1 in arcadeDrive).
   * Assumes FORWARD is +1 or -1.
   */
  private double leftSign() {
    return TankDriveConstants.FORWARD;
  }

  private double rightSign() {
    return -TankDriveConstants.FORWARD;
  }

  // Bind these to buttons in RobotContainer
  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return sysIdRoutine.quasistatic(direction);
  }

  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return sysIdRoutine.dynamic(direction);
  }

  // ===========================================================================
  // #region PERIODIC
  // ===========================================================================

  @Override
  public void periodic() {
    // This method will be called once per scheduler run

    //put motor velo data
    SmartDashboard.putNumber("right rpm", rightLeaderMotor.getEncoder().getVelocity());
    SmartDashboard.putNumber("left rpm", leftLeaderMotor.getEncoder().getVelocity());

    TankDriveConstants.DRIVE_PID.updateLive();
  }

}