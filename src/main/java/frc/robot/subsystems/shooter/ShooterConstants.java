package frc.robot.subsystems.shooter;

public class ShooterConstants {

  public static final String SUBSYSTEM_NAME = "Shooter";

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

  public static final double HOOD_UPPER_ANGLE_LIMIT_ROT = 1.0; // FIXME: edit value (!!)
  public static final double HOOD_LOWER_ANGLE_LIMIT_ROT = 0.0; // FIXME: edit value (!!)

  public static final double HOOD_CURRENT_TIME_THRESHOLD_SECONDS = 0.0; // FIXME: update value
  public static final double HOOD_CURRENT_THRESHOLD_AMPS = 0.0; // FIXME: update value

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
}
