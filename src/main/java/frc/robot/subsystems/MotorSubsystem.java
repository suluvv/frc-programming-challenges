package frc.robot.subsystems;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.Encoder;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.motorcontrol.PWMSparkMax;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import edu.wpi.first.wpilibj.simulation.EncoderSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.MotorConstants;

public class MotorSubsystem extends SubsystemBase implements AutoCloseable {
  private final PWMSparkMax m_motor = new PWMSparkMax(MotorConstants.kMotorPwmPort);

  private final Encoder m_encoder =
      new Encoder(MotorConstants.kEncoderChannelA, MotorConstants.kEncoderChannelB);
  private final PIDController m_pid =
      new PIDController(MotorConstants.kP, MotorConstants.kI, MotorConstants.kD);

  // Simulation only: a physics model of a NEO motor through a 10:1 gearbox.
  private final DCMotor m_gearbox = DCMotor.getNEO(1);
  private final DCMotorSim m_motorSim =
      new DCMotorSim(
          LinearSystemId.createDCMotorSystem(m_gearbox, MotorConstants.kSimMOI, MotorConstants.kGearing),
          m_gearbox);
  private final EncoderSim m_encoderSim = new EncoderSim(m_encoder);

  public MotorSubsystem() {
    // Safety watchdog: if the motor isn't given a new value every 0.1 s, it stops itself.
    m_motor.setSafetyEnabled(true);

    m_encoder.setDistancePerPulse(1.0 / MotorConstants.kEncoderCPR); // so getDistance() is in rotations
    m_pid.setTolerance(MotorConstants.kPositionTolerance);

    // When no other command is using this subsystem, keep the motor stopped.
    setDefaultCommand(stopCommand());
  }

  /** Sets the motor speed, clamped to the safe limit, and blocked past the soft limits. */
  public void setSpeed(double speed) {
    double position = getPosition();
    // Soft limits: don't drive further past an end. Moving back toward the safe range is allowed.
    if ((position >= MotorConstants.kMaxPosition && speed > 0)
        || (position <= MotorConstants.kMinPosition && speed < 0)) {
      speed = 0;
    }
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

  public double getPosition() {
    return m_encoder.getDistance(); // rotations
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

  /** Drives the motor to a target position using PID, then stops. */
  public Command goToPositionCommand(double targetRotations) {
    return run(() -> setSpeed(m_pid.calculate(getPosition(), targetRotations)))
        .beforeStarting(m_pid::reset)   // clear old PID memory when starting
        .until(m_pid::atSetpoint)       // end when within tolerance
        .finallyDo(this::stop);         // always stop when done
  }

  @Override
  public void periodic() {
    // Shows the speed on the dashboard / simulator so we can see what the motor is doing.
    SmartDashboard.putNumber("Motor/Speed", getSpeed());
    SmartDashboard.putNumber("Motor/Position", getPosition());
  }

  @Override
  public void simulationPeriodic() {
    // Runs only in simulation, every 20 ms.
    m_motorSim.setInputVoltage(m_motor.get() * RobotController.getBatteryVoltage()); // speed -> volts
    m_motorSim.update(0.020);                                                       // advance physics 20 ms
    m_encoderSim.setDistance(m_motorSim.getAngularPositionRotations());             // feed encoder
  }

  /** Frees the hardware ports (used by unit tests). */
  @Override
  public void close() {
    m_motor.close();
    m_encoder.close();
  }
}