package frc.robot.subsystems.shooter;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.shooter.ShooterConstants.*;

import com.ctre.phoenix6.SignalLogger;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.lib.team254.CurrentSpikeDetector;
import frc.lib.team3061.util.SysIdRoutineChooser;
import frc.lib.team6328.util.LoggedTunableNumber;

public class Shooter extends SubsystemBase {
  private ShooterIO io;

  private final ShooterIOInputsAutologged inputs = new ShooterIOInputsAutologged();

  private boolean systemTestRunning = false;

  private final LoggedTunableNumber testingMode = new LoggedTunableNumber("Shooter/TestingMode", 0);

  private final LoggedTunableNumber flywheelVelocity =
      new LoggedTunableNumber("Shooter/Flywheel Velocity RPS", 0);
  private final LoggedTunableNumber flywheelCurrent =
      new LoggedTunableNumber("Shooter/Flywheel Current", 0);

  private final LoggedTunableNumber hoodPosition =
      new LoggedTunableNumber("Shooter/Hood Position Degrees", 0);
  private final LoggedTunableNumber hoodVoltage =
      new LoggedTunableNumber("Shooter/Hood Voltage", 0);

  private final LoggedTunableNumber kickerVelocity =
      new LoggedTunableNumber("Shooter/Kicker Velocity RPS", 0);
  private final LoggedTunableNumber kickerCurrent =
      new LoggedTunableNumber("Shooter/Kicker Current", 0);

  private final Debouncer flywheelAtSetpointDebouncer = new Debouncer(0.1);
  private final Debouncer hoodAtSetpointDebouncer = new Debouncer(0.1);
  private final Debouncer kickerAtSetpointDebouncer = new Debouncer(0.1);

  private CurrentSpikeDetector hoodJamDetector =
      new CurrentSpikeDetector(HOOD_CURRENT_THRESHOLD_AMPS, HOOD_CURRENT_TIME_THRESHOLD_SECONDS);

  private final SysIdRoutine flywheelIdRoutine =
      new SysIdRoutine(
          new SysIdRoutine.Config(
              Volts.of(5).per(Second), // will actually be a ramp rate of 5 A/s
              Volts.of(10), // will actually be a step to 10 A
              Seconds.of(10), // override default timeout (10 s)
              // Log state with SignalLogger class
              state -> SignalLogger.writeString("SysIdTranslationCurrent_State", state.toString())),
          new SysIdRoutine.Mechanism(
              output -> io.setFlywheelCurrent(output.in(Volts)),
              null,
              this)); // treat volts as amps

  private final SysIdRoutine kickerIdRoutine =
      new SysIdRoutine(
          new SysIdRoutine.Config(
              Volts.of(5).per(Second), // will actually be a ramp rate of 5 A/s
              Volts.of(10), // will actually be a step to 10 A
              Seconds.of(10), // override default timeout (10 s)
              // Log state with SignalLogger class
              state -> SignalLogger.writeString("SysIdTranslationCurrent_State", state.toString())),
          new SysIdRoutine.Mechanism(
              output -> io.setFlywheelCurrent(output.in(Volts)),
              null,
              this)); // treat volts as amps

  private final SysIdRoutine hoodIdRoutine =
      new SysIdRoutine(
          new SysIdRoutine.Config(
              Volts.of(0.5).per(Second), // override default ramp rate (1 V/s)
              Volts.of(2.0), // override default step voltage (7 V)
              null, // use default timeout (10 s)
              state -> SignalLogger.writeString("SysId_State", state.toString())),
          new SysIdRoutine.Mechanism(output -> io.setHoodVoltage(output.in(Volts)), null, this));

  public Shooter(ShooterIO io) {
    if (io == null) {
      throw new IllegalArgumentException("ShooterIO cannot be null");
    }
    this.io = io;

    SysIdRoutineChooser.getInstance().addOption("Flywheel Current", flywheelIdRoutine);
    SysIdRoutineChooser.getInstance().addOption("Hood Voltage", hoodIdRoutine);
    SysIdRoutineChooser.getInstance().addOption("Kicker Current", kickerIdRoutine);
  }
}
