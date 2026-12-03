// copied from 3061-lib

package frc.robot.subsystems.arm;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.arm.ArmConstants.*;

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

public class Arm extends SubsystemBase {
  // all subsystems receive a reference to their IO implementation when constructed
  private ArmIO io;

  // FIXME: add the instance variables

  private final ArmIOInputsAutoLogged armInputs = new ArmIOInputsAutoLogged();
  // these errors will be resolved when we build the robot object


 // Testable Properties
  private final LoggedTunableNumber testingMode = new LoggedTunableNumber("Arm/TestingMode", 0);
  private final LoggedTunableNumber compliantMotorLeftVelocity =
      new LoggedTunableNumber("Arm/compliantMotorLeftVelocity", 0.0); 
  private final LoggedTunableNumber compliantMotorLeftCurrent =
      new LoggedTunableNumber("Arm/compliantMotorLeftCurrent", 0.0); 
  private final LoggedTunableNumber compliantMotorRightVelocity =
      new LoggedTunableNumber("Arm/compliantMotorRightVelocity", 0.0);  
  private final LoggedTunableNumber compliantMotorRightCurrent =
      new LoggedTunableNumber("Arm/compliantMotorRightCurrent", 0.0);
  private final LoggedTunableNumber rollerMotorVelocity =
      new LoggedTunableNumber("Arm/rollerMotorVelocity", 0.0);
  private final LoggedTunableNumber rollerMotorCurrent =
      new LoggedTunableNumber("Arm/rollerMotorCurrent", 0.0);

  private final Debouncer atSetpointDebouncer = new Debouncer(0.1);
  
  // add debouncers/current spike detectors when we need them - otherwise not decided

  // The SysId routine is used to characterize the mechanism. The ramp rate and step voltage
  // specified in the configuration often needs to be adjusted based on the physical mechanism
  // (e.g., an arm can only pivot so far) to ensure the mechanism can be characterized within
  // its range of motion.
  private final SysIdRoutine compliantLeftIdRoutine =
      new SysIdRoutine(
          new SysIdRoutine.Config(
              Volts.of(0.5).per(Second), // FIXME: determine the ramp rate, answer the question on how we want to configure the motor
              Volts.of(2.0),   
              null, // use default timeout (10 s)
              // Log the state with SignalLogger class
              state -> SignalLogger.writeStrin-*g("SysId_State", state.toString())),
          new SysIdRoutine.Mechanism(
              output -> io.setCompliantLeftVelocity(output.in(Volts)), null, this));

  private final SysIdRoutine compliantRightIdRoutine =
      new SysIdRoutine(
          new SysIdRoutine.Config(
              Volts.of(0.5).per(Second), // FIXME: determine the ramp rate, answer the question on how we want to configure the motor
              Volts.of(2.0),   
              null, // use default timeout (10 s)
              // Log the state with SignalLogger class
              state -> SignalLogger.writeString("SysId_State", state.toString())),
          new SysIdRoutine.Mechanism(
              output -> io.setCompliantRightVelocity(output.in(Volts)), null, this));

  private final SysIdRoutine rollerIdRoutine =
      new SysIdRoutine(
          new SysIdRoutine.Config(
              Volts.of(0.5).per(Second), // FIXME: determine the ramp rate, answer the question on how we want to configure the motor
              Volts.of(2.0),   
              null, // use default timeout (10 s)
              // Log the state with SignalLogger class
              state -> SignalLogger.writeString("SysId_State", state.toString())),
          new SysIdRoutine.Mechanism(
              output -> io.setRollerVoltage(output.in(Volts)), null, this));

  private final SysIdRoutine wristIdRoutine =
      new SysIdRoutine(
          new SysIdRoutine.Config(
              Volts.of(0.5).per(Second), // FIXME: determine the ramp rate, answer the question on how we want to configure the motor
              Volts.of(2.0),   
              null, // use default timeout (10 s)
              // Log the state with SignalLogger class
              state -> SignalLogger.writeString("SysId_State", state.toString())),
          new SysIdRoutine.Mechanism(
              output -> io.setWristMotorVelocity(output.in(Volts)), null, this));
  
  private final SysIdRoutine pivotIdRoutine =
      new SysIdRoutine(
          new SysIdRoutine.Config(
              Volts.of(0.5).per(Second), // FIXME: determine the ramp rate, answer the question on how we want to configure the motor
              Volts.of(2.0),   
              null, // use default timeout (10 s)
              // Log the state with SignalLogger class
              state -> SignalLogger.writeString("SysId_State", state.toString())),
          new SysIdRoutine.Mechanism(
              output -> io.setPivotVoltage(output.in(Volts)), null, this));

  public Arm(ArmIO io) {
    if (io == null) {
      throw new IllegalArgumentException("ArmIO cannot be null");
    }
    this.io = io;

    // Register this subsystem's SysId routine with the SysIdRoutineChooser. This allows
    // the routine to be selected and executed from the dashboard.
    SysIdRoutineChooser.getInstance().addOption("Compliant Left Velocity", compliantLeftIdRoutine);
    SysIdRoutineChooser.getInstance().addOption("Compliant Right Velocity", compliantRightIdRoutine);
    SysIdRoutineChooser.getInstance().addOption("Roller Voltage", rollerIdRoutine);
    SysIdRoutineChooser.getInstance().addOption("Wrist Velocity", wristIdRoutine);
    SysIdRoutineChooser.getInstance().addOption("Pivot Voltage", pivotIdRoutine);
  }

  @Override
  public void periodic() {
    // the first step in periodic is to update the inputs from the IO implementation.
    io.updateInputs(inputs);

    // the next step is to log the inputs to the AdvantageKit logger.
    Logger.processInputs(SUBSYSTEM_NAME, inputs);

    // code from 2026-shooter
    //  if (Constants.getMode() == Constants.Mode.SIM) {
    //   simulatedFuelCounter++;
    //   if (simulatedFuelCounter >= 5) { // every 1/10 second (5 cycles)
    //     fuelCount++;
    //     simulatedFuelCounter = 0;
    //   }
    // }
    // if (shooterInputs.fuelDetectorHasFuel && !previousHasFuel) {
    //   fuelCount++;
    // }
    // previousHasFuel = shooterInputs.fuelDetectorHasFuel;
    // fuelDetectedDebouncer.calculate(shooterInputs.fuelDetectorHasFuel);

    // If the testing mode is enabled, set either the pivot angle (if not zero) or apply the
    // specified voltage (if not zero).\
    


    if (testingMode.get() == 1) {
      // Compliant Left 
      // FIXME: add for the four other motors
      if (compliantMotorLeftVelocity.get() != 0) { // FIXME: are we checking for a tunable number? or an IO input? 
        io.setCompliantLeftVelocity(compliantMotorLeftVelocity.get()); // same as above
      } else if (compliantMotorLeftCurrent.get() != 0) {
        io.setCompliantLeftTorqueCurrent(compliantMotorLeftCurrent.get()); // FIXME: Why doesnt this method work here
      }

    // Log how long this subsystem takes to execute its periodic method.
    // This is useful for debugging performance issues.
    LoggedTracer.record("Arm");
  }

  // While we cannot use subtypes of Measure in the inputs class due to logging limitations, we do
  // strive to use them (e.g., Angle) throughout the rest of the code to mitigate bugs due to unit
  // mismatches.
  public void setAngleRotations(double angleRotations) {
    io.setAngleRotations(angleRotations);
  }

  public boolean isAngleAtSetpoint() {
    // This method uses a debouncer to determine if the arm is at the setpoint angle.
    // The angle is considered at the setpoint if the angle is within tolerance for the period
    // specified when constructing the debouncer (e.g., 0.1 seconds or 5 loop iterations).
    return atSetpointDebouncer.calculate(
        MathUtils.isNear(
            inputs.angleMotorReferenceAngleRotations,
            inputs.positionRotations,
            ANGLE_TOLERANCE_ROTATIONS));
  }

  public Command getSystemCheckCommand() {
    // A subsystem's system check command is used to verify the functionality of the subsystem. It
    // should perform a sequence of commands (usually encapsulated in another method). The command
    // should always be decorated with an `until` condition that checks for faults in the subsystem
    // and an `andThen` condition that sets the subsystem to a safe state. This ensures that if any
    // faults are detected, the test will stop and the subsystem is always left in a safe state.
    return Commands.sequence(
            getPresetCheckCommand(Units.degreesToRotations(20.0)),
            getPresetCheckCommand(Units.degreesToRotations(40.0)),
            getPresetCheckCommand(Units.degreesToRotations(50.0)),
            getPresetCheckCommand(Units.degreesToRotations(70.0)))
        .andThen(Commands.runOnce(() -> io.setAngleRotations(LOWER_ANGLE_LIMIT_ROTATIONS)));
  }

  private Command getPresetCheckCommand(double targetPositionRotations) {
    return Commands.sequence(
        Commands.runOnce(() -> this.setAngleRotations(targetPositionRotations)),
        Commands.waitSeconds(2.0),
        Commands.runOnce(() -> this.checkAngleRotations(targetPositionRotations)));
  }

  private void checkAngleRotations(double targetPositionRotations) {
    if (MathUtils.isNear(
        this.inputs.positionRotations, targetPositionRotations, ANGLE_TOLERANCE_ROTATIONS))
      FaultReporter.getInstance()
          .addFault(
              SUBSYSTEM_NAME,
              "Shooter angle is out of tolerance, should be "
                  + targetPositionRotations
                  + " but is "
                  + this.inputs.positionRotations);
  }
}