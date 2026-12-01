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

  private final ArmIOInputsAutoLogged armInputs = new ArmIOInputsAutoLogged();


 // Testable Properties
  private final LoggedTunableNumber testingMode = new LoggedTunableNumber("Arm/TestingMode", 0);
  private final LoggedTunableNumber compliantMotorLeftVelocity =
      new LoggedTunableNumber("Arm/compliantMotorLeftVelocity", 0.0); //FIXME: What do we set the initial value to?
  private final LoggedTunableNumber compliantMotorLeftCurrent =
      new LoggedTunableNumber("Arm/compliantMotorLeftCurrent", Units.rotationsToDegrees(0.0)); //FIXME: is there a diff between current and velocity when setting the initial value?
  private final LoggedTunableNumber compliantMotorRightVelocity =
      new LoggedTunableNumber("Arm/compliantMotorRightVelocity", Units.rotationsToDegrees(0.0));  
  private final LoggedTunableNumber compliantMotorRightCurrent =
      new LoggedTunableNumber("Arm/compliantMotorRightCurrent", Units.rotationsToDegrees(0.0));
  private final LoggedTunableNumber rollerMotorVelocity =
      new LoggedTunableNumber("Arm/rollerMotorVelocity", Units.rotationsToDegrees(0.0));
  private final LoggedTunableNumber rollerMotorCurrent =
      new LoggedTunableNumber("Arm/rollerMotorCurrent", Units.rotationsToDegrees(0.0));


  private final Debouncer atSetpointDebouncer = new Debouncer(0.1);

  // The SysId routine is used to characterize the mechanism. The ramp rate and step voltage
  // specified in the configuration often needs to be adjusted based on the physical mechanism
  // (e.g., an arm can only pivot so far) to ensure the mechanism can be characterized within
  // its range of motion.
  private final SysIdRoutine sysIdRoutine =
      new SysIdRoutine(
          new SysIdRoutine.Config(
              Volts.of(0.5).per(Second), // override default ramp rate (1 V/s)
              Volts.of(2.0), // override default step voltage (7 V)
              null, // use default timeout (10 s)
              state -> SignalLogger.writeString("SysId_State", state.toString())),
          new SysIdRoutine.Mechanism(
              output -> io.setAngleMotorVoltage(output.in(Volts)), null, this));

  public Arm(ArmIO io) {
    this.io = io;

    // Register this subsystem's SysId routine with the SysIdRoutineChooser. This allows
    // the routine to be selected and executed from the dashboard.
    SysIdRoutineChooser.getInstance().addOption("Arm Voltage", sysIdRoutine);
  }

  @Override
  public void periodic() {
    // the first step in periodic is to update the inputs from the IO implementation.
    io.updateInputs(inputs);

    // the next step is to log the inputs to the AdvantageKit logger.
    Logger.processInputs(SUBSYSTEM_NAME, inputs);

    // If the testing mode is enabled, set either the pivot angle (if not zero) or apply the
    // specified voltage (if not zero).
    if (testingMode.get() == 1) {
      if (pivotAngleDegrees.get() != 0) {
        io.setAngleRotations(Units.degreesToRotations(pivotAngleDegrees.get()));
      } else if (angleManualControlVoltage.get() != 0) {
        io.setAngleMotorVoltage(angleManualControlVoltage.get());
      }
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