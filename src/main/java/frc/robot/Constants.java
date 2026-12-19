// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
  public static class OperatorConstants {
    public static final int kDriverControllerPort = 0;
  }
  
  public static class MotorConstants {
    public static final int kMotorPwmPort = 0;      // which PWM port the motor controller is plugged into
    public static final double kForwardSpeed = 0.5; // 50% power forward
    public static final double kReverseSpeed = -0.5; // 50% power reverse
    public static final double kMaxSpeed = 0.8;     // safety limit: never go above 80%
  
    public static final int kEncoderChannelA = 0;    // encoder wires on DIO 0 and 1
    public static final int kEncoderChannelB = 1;
    public static final double kEncoderCPR = 2048;   // encoder counts per rotation
    public static final double kGearing = 10.0;      // 10:1 gearbox (sim)
    public static final double kSimMOI = 0.005;      // how heavy the mechanism feels (sim)
    public static final double kP = 0.5;             // PID gains
    public static final double kI = 0.0;
    public static final double kD = 0.0;
    public static final double kPositionTolerance = 0.05; // "close enough" = within 0.05 rotations
  
    public static final double kMinPosition = -0.5; // soft limits, in rotations
    public static final double kMaxPosition = 10.0;
  }

  
}
