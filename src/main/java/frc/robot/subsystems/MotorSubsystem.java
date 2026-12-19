package frc.robot.subsystems;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.motorcontrol.PWMSparkMax;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.MotorConstants;

public class MotorSubsystem extends SubsystemBase {
  private final PWMSparkMax m_motor = new PWMSparkMax(MotorConstants.kMotorPwmPort);

  public MotorSubsystem() {
    // Safety watchdog: if the motor isn't given a new value every 0.1 s, it stops itself.
    m_motor.setSafetyEnabled(true);
    // When no other command is using this subsystem, keep the motor stopped.
    setDefaultCommand(stopCommand());
  }

  /** Sets the motor speed, clamped to the safe limit. */
  public void setSpeed(double speed) {
    m_motor.set(MathUtil.clamp(speed, -MotorConstants.kMaxSpeed, MotorConstants.kMaxSpeed));
  }

  public void forward() {
    setSpeed(MotorConstants.kForwardSpeed);
  }

  public void reverse() {
    setSpeed(MotorConstants.kReverseSpeed);
  }

  public void stop() {
    m_motor.stopMotor();
  }

  public double getSpeed() {
    return m_motor.get();
  }

  // Commands: run() repeats every 20 ms loop. finallyDo() runs when the command ends or is cancelled.
  public Command forwardCommand() {
    return run(this::forward).finallyDo(this::stop);
  }

  public Command reverseCommand() {
    return run(this::reverse).finallyDo(this::stop);
  }

  public Command stopCommand() {
    return run(this::stop);
  }

  @Override
  public void periodic() {
    // Shows the speed on the dashboard / simulator so we can see what the motor is doing.
    SmartDashboard.putNumber("Motor/Speed", getSpeed());
  }
}