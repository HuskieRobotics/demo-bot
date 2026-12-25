package frc.robot.subsystems.shooter;

import edu.wpi.first.math.util.Units;

public class ShooterConstants {

  public static final String SUBSYSTEM_NAME = "Shooter";

  public static final double COMMAND_WAIT_TIME_SECONDS = 2.0; // fixme: edit value

  // motor id's
  public static final int FLYWHEEL_MOTOR_ID = 1; // FIXME:edit value
  public static final int HOOD_MOTOR_ID = 2; // FIXME:edit value
  public static final int KICKER_MOTOR_ID = 3; // FIXME:edit value

  // flywheel PID/Feedforward constants
  public static final double FLYWHEEL_KP = 0.0; // FIXME:edit value
  public static final double FLYWHEEL_KI = 0.0; // FIXME:edit value
  public static final double FLYWHEEL_KD = 0.0; // FIXME:edit value
  public static final double FLYWHEEL_KS = 0.0; // FIXME:edit value
  public static final double FLYWHEEL_KV = 0.0; // FIXME:edit value
  public static final double FLYWHEEL_KA = 0.0; // FIXME:edit value

  // more flywheel values
  public static final double FLYWHEEL_GEAR_RATIO = 1.0; // FIXME:edit value
  public static final double FLYWHEEL_MOMENT_OF_INERTIA = 1.0; // FIXME:edit value

  // hood PID/Feedforward constants
  public static final double HOOD_KP = 0.0; // FIXME:edit value
  public static final double HOOD_KI = 0.0; // FIXME:edit value
  public static final double HOOD_KD = 0.0; // FIXME:edit value

  // more hood values
  public static final double HOOD_GEAR_RATIO = 1.0; // FIXME:edit value
  public static final double HOOD_LENGTH_METERS = 1.0; // FIXME:edit value
  public static final double HOOD_MASS_KG = 1.0; // FIXME:edit value
  public static final double HOOD_MIN_ANGLE_ROT = 0.0; // FIXME:edit value
  public static final double HOOD_MAX_ANGLE_ROT = 1.0; // FIXME:edit value
  public static final double HOOD_STARTING_ANGLE_ROT = 0.0; // FIXME:edit value
  public static final boolean HOOD_INVERTED = false; // FIXME:edit value

  public static final double HOOD_UPPER_ANGLE_LIMIT_ROT =
      Units.degreesToRotations(21.0); // FIXME: edit value (!!)
  public static final double HOOD_LOWER_ANGLE_LIMIT_ROT =
      Units.degreesToRotations(50.0); // FIXME: edit value (!!)

  public static final double HOOD_CURRENT_TIME_THRESHOLD_SECONDS = 0.0; // FIXME: update value
  public static final double HOOD_CURRENT_THRESHOLD_AMPS = 0.0; // FIXME: update value

  public static final double HOOD_TOLERANCE_ANGLE_ROT =
      Units.degreesToRotations(0.5); // FIXME: edit value

  // kicker PID/Feedforward constants
  public static final double KICKER_KP = 0.0; // FIXME: edit value
  public static final double KICKER_KI = 0.0; // FIXME: edit value
  public static final double KICKER_KD = 0.0; // FIXME: edit value
  public static final double KICKER_KS = 0.0; // FIXME: edit value
  public static final double KICKER_KV = 0.0; // FIXME: edit value
  public static final double KICKER_KA = 0.0; // FIXME: edit value

  // more kicker values
  public static final double KICKER_GEAR_RATIO = 1.0; // FIXME: edit value (definitely not correct)
  public static final double KICKER_MOMENT_OF_INERTIA =
      1.0; // FIXME: edit value (definitely not correct)

  // System check constants
  // FIXME: make sure to change all of these values to something
  // reasonable, these are the same as last year's shooter and probably aren't
  public static final double FLYWHEEL_VELOCITY_SETPOINT_1_RPS = 28.0; // FIXME: edit value
  public static final double FLYWHEEL_VELOCITY_SETPOINT_2_RPS = 36.0; // FIXME: edit value
  public static final double FLYWHEEL_VELOCITY_SETPOINT_3_RPS = 55.0; // FIXME: edit value

  public static final double HOOD_SETPOINT_1_DEGREES = 22.0; // FIXME: edit value
  public static final double HOOD_SETPOINT_2_DEGREES = 28.0; // FIXME: edit value
  public static final double HOOD_SETPOINT_3_DEGREES = 49.0; // FIXME: edit value

  public static final double KICKER_VELOCITY_SETPOINT_1_RPS = 30.0; // FIXME: edit value
  public static final double KICKER_VELOCITY_SETPOINT_2_RPS = 40.0; // FIXME: edit value
  public static final double KICKER_VELOCITY_SETPOINT_3_RPS = 60.0; // FIXME: edit value

  public static final double VELOCITY_TOLERANCE_RPS = 1.0; // FIXME: edit value

  // current limits
  // fixme: all based on last year
  public static final double FLYWHEEL_PEAK_CURRENT_LIMIT = 75.0; // FIXME: edit value
  public static final double FLYWHEEL_SUPPLY_CURRENT_LIMIT = 30.0; // FIXME: edit value

  public static final double HOOD_PEAK_CURRENT_LIMIT = 20.0; // FIXME: edit value
  public static final double HOOD_CONTINUOUS_CURRENT_LIMIT = 15; // FIXME: edit value
  public static final double HOOD_PEAK_CURRENT_DURATION = 0.1; // FIXME: edit value

  public static final double KICKER_PEAK_CURRENT_LIMIT = 60.0; // FIXME: edit value
  public static final double KICKER_SUPPLY_CURRENT_LIMIT = 60.0; // FIXME: edit value
}
