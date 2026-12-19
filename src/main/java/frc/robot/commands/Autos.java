// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import frc.robot.subsystems.ExampleSubsystem;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.MotorSubsystem;

public final class Autos {
  /** Auto: move to 5 rotations, pause, reverse briefly, return to 0, stop. */
  public static Command motorAuto(MotorSubsystem motor) {
    return Commands.sequence(
            motor.goToPositionCommand(5.0).withTimeout(3.0), // step 1: PID to 5 rotations (max 3 s)
            motor.stopCommand().withTimeout(0.5),            // step 2: hold stopped for 0.5 s
            motor.reverseCommand().withTimeout(1.0),         // step 3: reverse at -50% for 1 s
            motor.goToPositionCommand(0.0).withTimeout(3.0), // step 4: PID back to 0 (max 3 s)
            motor.runOnce(motor::stop))                      // step 5: final explicit stop
        .withName("MotorAuto");
  }

  private Autos() {
    throw new UnsupportedOperationException("This is a utility class!");
  }
}
