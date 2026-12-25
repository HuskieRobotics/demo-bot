package frc.robot.subsystems.shooter;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.shooter.ShooterConstants.*;

import com.ctre.phoenix6.SignalLogger;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.lib.team3015.subsystem.FaultReporter;
import frc.lib.team3061.util.MathUtils;
import frc.lib.team3061.util.SysIdRoutineChooser;
import frc.lib.team6328.util.LoggedTracer;
import frc.lib.team6328.util.LoggedTunableNumber;
import org.littletonrobotics.junction.Logger;

public class Shooter extends SubsystemBase {
  private ShooterIO io;

  private final ShooterIOInputsAutoLogged inputs = new ShooterIOInputsAutoLogged();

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
              output -> io.setKickerCurrent(output.in(Volts)), null, this)); // treat volts as amps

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

  @Override
  public void periodic() {
    io.updateInputs(inputs);

    Logger.processInputs(SUBSYSTEM_NAME, inputs);

    if (testingMode.get() == 1) {
      // Flywheel
      if (flywheelVelocity.get() != 0) {
        io.setFlywheelVelocity(flywheelVelocity.get());
      } else if (flywheelCurrent.get() != 0) {
        io.setFlywheelCurrent(flywheelCurrent.get());
      }

      // Kicker
      if (kickerVelocity.get() != 0) {
        io.setKickerVelocity(kickerVelocity.get());
      } else if (kickerCurrent.get() != 0) {
        io.setKickerCurrent(kickerCurrent.get());
      }

      // Hood
      if (hoodPosition.get() != 0) {
        io.setHoodPosition(Units.degreesToRotations(hoodPosition.get()));
      } else if (hoodVoltage.get() != 0) {
        io.setHoodVoltage(hoodVoltage.get());
      }
    }

    LoggedTracer.record("Shooter");
  }

  public boolean isSystemTestRunning() {
    return this.systemTestRunning;
  }

  public Command getShooterSystemCheckCommand() {
    return Commands.sequence(
            Commands.runOnce(() -> this.systemTestRunning = true),
            getTestVelocityCommand(),
            getTestPositionCommand())
        .finallyDo(
            () -> {
              stop();
              systemTestRunning = false;
            });
  }

  public Command getTestVelocityCommand() {
    return Commands.sequence(
        Commands.runOnce(() -> io.setFlywheelVelocity(FLYWHEEL_VELOCITY_SETPOINT_1_RPS), this),
        Commands.runOnce(() -> io.setKickerVelocity(KICKER_VELOCITY_SETPOINT_1_RPS), this),
        Commands.waitSeconds(COMMAND_WAIT_TIME_SECONDS),
        Commands.runOnce(
            () -> checkVelocity(FLYWHEEL_VELOCITY_SETPOINT_1_RPS, KICKER_VELOCITY_SETPOINT_1_RPS),
            this),
        Commands.runOnce(() -> io.setFlywheelVelocity(FLYWHEEL_VELOCITY_SETPOINT_2_RPS), this),
        Commands.runOnce(() -> io.setKickerVelocity(KICKER_VELOCITY_SETPOINT_2_RPS), this),
        Commands.waitSeconds(COMMAND_WAIT_TIME_SECONDS),
        Commands.runOnce(
            () -> checkVelocity(FLYWHEEL_VELOCITY_SETPOINT_2_RPS, KICKER_VELOCITY_SETPOINT_2_RPS),
            this),
        Commands.runOnce(() -> io.setFlywheelVelocity(FLYWHEEL_VELOCITY_SETPOINT_3_RPS), this),
        Commands.runOnce(() -> io.setKickerVelocity(KICKER_VELOCITY_SETPOINT_3_RPS), this),
        Commands.waitSeconds(COMMAND_WAIT_TIME_SECONDS),
        Commands.runOnce(
            () -> checkVelocity(FLYWHEEL_VELOCITY_SETPOINT_3_RPS, KICKER_VELOCITY_SETPOINT_3_RPS),
            this));
  }

  public Command getTestPositionCommand() {
    return Commands.sequence(
        Commands.runOnce(
            () -> io.setHoodPosition(Units.degreesToRotations(HOOD_SETPOINT_1_DEGREES)), this),
        Commands.waitSeconds(COMMAND_WAIT_TIME_SECONDS),
        Commands.runOnce(() -> checkPosition(HOOD_SETPOINT_1_DEGREES), this),
        Commands.runOnce(
            () -> io.setHoodPosition(Units.degreesToRotations(HOOD_SETPOINT_2_DEGREES)), this),
        Commands.waitSeconds(COMMAND_WAIT_TIME_SECONDS),
        Commands.runOnce(() -> checkPosition(HOOD_SETPOINT_2_DEGREES), this),
        Commands.runOnce(
            () -> io.setHoodPosition(Units.degreesToRotations(HOOD_SETPOINT_3_DEGREES)), this),
        Commands.waitSeconds(COMMAND_WAIT_TIME_SECONDS),
        Commands.runOnce(() -> checkPosition(HOOD_SETPOINT_3_DEGREES), this));
  }

  public void checkVelocity(double flywheelTargetRPS, double kickerTargetRPS) {
    if (!MathUtils.isNear(inputs.flywheelVelocity, flywheelTargetRPS, VELOCITY_TOLERANCE_RPS)) {
      FaultReporter.getInstance()
          .addFault(
              SUBSYSTEM_NAME,
              "flywheel is out of tolerance, should be "
                  + flywheelTargetRPS
                  + " RPS but is "
                  + inputs.flywheelVelocity
                  + " RPS");
    }
    if (!MathUtils.isNear(inputs.kickerVelocity, kickerTargetRPS, VELOCITY_TOLERANCE_RPS)) {
      FaultReporter.getInstance()
          .addFault(
              SUBSYSTEM_NAME,
              "kicker is out of tolerance, should be "
                  + kickerTargetRPS
                  + " RPS but is "
                  + inputs.kickerVelocity
                  + " RPS");
    }
  }

  public void checkPosition(double hoodTargetDegrees) {
    if (!MathUtils.isNear(
        inputs.hoodPosition,
        Units.degreesToRotations(hoodTargetDegrees),
        HOOD_TOLERANCE_ANGLE_ROT)) {
      FaultReporter.getInstance()
          .addFault(
              SUBSYSTEM_NAME,
              "Hood position is out of tolerance, should be "
                  + hoodTargetDegrees
                  + " but is "
                  + Units.rotationsToDegrees(inputs.hoodPosition));
    }
  }

  public void setFlywheelVelocity(double velocityRPS) {
    io.setFlywheelVelocity(velocityRPS);
  }

  public void setKickerVelocity(double velocityRPS) {
    io.setKickerVelocity(velocityRPS);
  }

  public void setHoodPosition(double positionRot) {
    io.setHoodPosition(positionRot);
  }

  public void setHoodVoltage(double voltage) {
    io.setHoodVoltage(voltage);
  }

  public void stop() {
    io.setFlywheelVelocity(0);
    io.setKickerVelocity(0);
    io.setHoodVoltage(0);
  }

  public double getFlywheelVelocityRPS() {
    return inputs.flywheelVelocity;
  }

  public double getKickerVelocityRPS() {
    return inputs.kickerVelocity;
  }

  public double getHoodPositionRot() {
    return inputs.hoodPosition;
  }
}
