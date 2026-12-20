package frc.robot.subsystems;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.Constants.MotorConstants;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class MotorSubsystemTest {
  private MotorSubsystem m_motor;

  @BeforeEach
  void setUp() {
    assertTrue(HAL.initialize(500, 0));
    SimHooks.pauseTiming(); // we control the clock: time only moves when we step it
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    m_motor = new MotorSubsystem();
  }

  @AfterEach
  void tearDown() {
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().unregisterAllSubsystems();
    m_motor.close();
    SimHooks.resumeTiming();
  }

  /** Runs the robot loop for the given number of seconds of simulated time. */
  private void runFor(double seconds) {
    for (int i = 0; i < (int) (seconds / 0.02); i++) {
      CommandScheduler.getInstance().run();
      SimHooks.stepTiming(0.02);
    }
  }

  @Test
  void goToPositionReachesSetpointAndStops() {
    Command cmd = m_motor.goToPositionCommand(5.0);
    CommandScheduler.getInstance().schedule(cmd);
    runFor(3.0);

    assertFalse(cmd.isScheduled(), "command should end by itself at the setpoint");
    assertEquals(5.0, m_motor.getPosition(), MotorConstants.kPositionTolerance);
    assertEquals(0.0, m_motor.getSpeed(), 1e-9, "motor should be stopped");
  }

  @Test
  void forwardStopsAtSoftLimit() {
    CommandScheduler.getInstance().schedule(m_motor.forwardCommand()); // like holding A forever
    runFor(5.0);

    assertTrue(m_motor.getPosition() < MotorConstants.kMaxPosition + 0.5, "should stop near the soft limit");
    assertEquals(0.0, m_motor.getSpeed(), 1e-9, "motor output should be 0 at the limit");
  }
}