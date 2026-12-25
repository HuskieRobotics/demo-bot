package frc.robot.subsystems.shooter;

import static frc.robot.subsystems.shooter.ShooterConstants.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import frc.lib.team254.Phoenix6Util;
import frc.lib.team3015.subsystem.FaultReporter;
import frc.lib.team3061.RobotConfig;
import frc.lib.team3061.sim.ArmSystemSim;
import frc.lib.team3061.sim.FlywheelSystemSim;
import frc.lib.team6328.util.LoggedTunableNumber;
import frc.robot.Constants;

public class ShooterIOTalonFX implements ShooterIO {

  private VelocityTorqueCurrentFOC flywheelVelocityRequest;
  private TorqueCurrentFOC flywheelCurrentRequest;

  private PositionVoltage hoodPositionRequest;
  private VoltageOut hoodVoltageRequest;

  private VelocityTorqueCurrentFOC kickerVelocityRequest;
  private TorqueCurrentFOC kickerCurrentRequest;

  // Flywheel SS
  private StatusSignal<Current> flywheelStatorCurrentStatusSignal;
  private StatusSignal<Current> flywheelSupplyCurrentStatusSignal;
  private StatusSignal<Current> flywheelTorqueCurrentStatusSignal;
  private StatusSignal<AngularVelocity> flywheelVelocityStatusSignal;
  private StatusSignal<Temperature> flywheelTemperatureStatusSignal;

  // Hood SS
  private StatusSignal<Current> hoodStatorCurrentStatusSignal;
  private StatusSignal<Current> hoodSupplyCurrentStatusSignal;
  private StatusSignal<Voltage> hoodVoltageStatusSignal;
  private StatusSignal<Angle> hoodPositionStatusSignal;
  private StatusSignal<Temperature> hoodTemperatureStatusSignal;

  // kicker SS
  private StatusSignal<Current> kickerStatorCurrentStatusSignal;
  private StatusSignal<Current> kickerSupplyCurrentStatusSignal;
  private StatusSignal<Current> kickerTorqueCurrentStatusSignal;
  private StatusSignal<AngularVelocity> kickerVelocityStatusSignal;
  private StatusSignal<Temperature> kickerTemperatureStatusSignal;

  // reference stuff
  private double flywheelReferenceVelocityRPS = 0.0;
  private double hoodReferencePositionRot = 0.0;
  private double kickerReferenceVelocityRPS = 0.0;
  // debouncers
  private final Debouncer flywheelConnectedDebouncer = new Debouncer(0.5);
  private final Debouncer hoodConnectedDebouncer = new Debouncer(0.5);
  private final Debouncer kickerConnectedDebouncer = new Debouncer(0.5);

  // declare TalonFX motor controller variables
  private TalonFX flywheel;
  private TalonFX hood;
  private TalonFX kicker;

  // config alerts
  private Alert flywheelConfigAlert =
      new Alert("Failed to apply configuration for the flywheel motor.", AlertType.kError);
  private Alert hoodConfigAlert =
      new Alert("Failed to apply configuration for hood motor.", AlertType.kError);
  private Alert kickerConfigAlert =
      new Alert("Failed to apply configuration for kicker motor.", AlertType.kError);

  // declare LoggedTunableNumber objects to adjust PID and Feedforward control gains
  private final LoggedTunableNumber flywheelKP =
      new LoggedTunableNumber("Shooter/Flywheel kP", FLYWHEEL_KP);
  private final LoggedTunableNumber flywheelKI =
      new LoggedTunableNumber("Shooter/Flywheel kI", FLYWHEEL_KI);
  private final LoggedTunableNumber flywheelKD =
      new LoggedTunableNumber("Shooter/Flywheel kD", FLYWHEEL_KD);
  private final LoggedTunableNumber flywheelKS =
      new LoggedTunableNumber("Shooter/Flywheel kS", FLYWHEEL_KS);
  private final LoggedTunableNumber flywheelKV =
      new LoggedTunableNumber("Shooter/Flywheel kV", FLYWHEEL_KV);
  private final LoggedTunableNumber flywheelKA =
      new LoggedTunableNumber("Shooter/Flywheel kA", FLYWHEEL_KA);

  private final LoggedTunableNumber hoodKP = new LoggedTunableNumber("Shooter/Hood kP", HOOD_KP);
  private final LoggedTunableNumber hoodKI = new LoggedTunableNumber("Shooter/Hood kI", HOOD_KI);
  private final LoggedTunableNumber hoodKD = new LoggedTunableNumber("Shooter/Hood kD", HOOD_KD);

  private final LoggedTunableNumber kickerKP =
      new LoggedTunableNumber("Shooter/Kicker kP", KICKER_KP);
  private final LoggedTunableNumber kickerKI =
      new LoggedTunableNumber("Shooter/Kicker kI", KICKER_KI);
  private final LoggedTunableNumber kickerKD =
      new LoggedTunableNumber("Shooter/Kicker kD", KICKER_KD);
  private final LoggedTunableNumber kickerKS =
      new LoggedTunableNumber("Shooter/Kicker kS", KICKER_KS);
  private final LoggedTunableNumber kickerKV =
      new LoggedTunableNumber("Shooter/Kicker kV", KICKER_KV);
  private final LoggedTunableNumber kickerKA =
      new LoggedTunableNumber("Shooter/Kicker kA", KICKER_KA);

  // declare simulation models for shooter's mechanisms
  private FlywheelSystemSim flywheelSim;
  private ArmSystemSim hoodSim;
  private FlywheelSystemSim kickerSim;

  public ShooterIOTalonFX() {

    flywheel = new TalonFX(FLYWHEEL_MOTOR_ID, RobotConfig.getInstance().getCANBus());
    hood = new TalonFX(HOOD_MOTOR_ID, RobotConfig.getInstance().getCANBus());
    kicker = new TalonFX(KICKER_MOTOR_ID, RobotConfig.getInstance().getCANBus());

    flywheelVelocityRequest = new VelocityTorqueCurrentFOC(0.0);
    flywheelCurrentRequest = new TorqueCurrentFOC(0.0);

    hoodVoltageRequest = new VoltageOut(0.0);
    hoodPositionRequest = new PositionVoltage(0.0);

    kickerVelocityRequest = new VelocityTorqueCurrentFOC(0.0);
    kickerCurrentRequest = new TorqueCurrentFOC(0.0);

    // assign flywheel SSs

    flywheelSupplyCurrentStatusSignal = flywheel.getSupplyCurrent();
    flywheelTorqueCurrentStatusSignal = flywheel.getTorqueCurrent();
    flywheelVelocityStatusSignal = flywheel.getVelocity();
    flywheelStatorCurrentStatusSignal = flywheel.getStatorCurrent();
    flywheelTemperatureStatusSignal = flywheel.getDeviceTemp();

    // assign hood SSs
    hoodSupplyCurrentStatusSignal = hood.getSupplyCurrent();
    hoodStatorCurrentStatusSignal = hood.getStatorCurrent();
    hoodVoltageStatusSignal = hood.getMotorVoltage();
    hoodTemperatureStatusSignal = hood.getDeviceTemp();
    hoodPositionStatusSignal = hood.getPosition();

    // assign kicker SSs
    kickerSupplyCurrentStatusSignal = kicker.getSupplyCurrent();
    kickerStatorCurrentStatusSignal = kicker.getStatorCurrent();
    kickerTorqueCurrentStatusSignal = kicker.getTorqueCurrent();
    kickerVelocityStatusSignal = kicker.getVelocity();
    kickerTemperatureStatusSignal = kicker.getDeviceTemp();

    Phoenix6Util.registerSignals(
        true,
        // flywheel
        flywheelSupplyCurrentStatusSignal,
        flywheelTorqueCurrentStatusSignal,
        flywheelVelocityStatusSignal,
        flywheelStatorCurrentStatusSignal,
        flywheelTemperatureStatusSignal,

        // hood
        hoodSupplyCurrentStatusSignal,
        hoodStatorCurrentStatusSignal,
        hoodVoltageStatusSignal,
        hoodTemperatureStatusSignal,
        hoodPositionStatusSignal,

        // kicker
        kickerSupplyCurrentStatusSignal,
        kickerStatorCurrentStatusSignal,
        kickerTorqueCurrentStatusSignal,
        kickerVelocityStatusSignal,
        kickerTemperatureStatusSignal);

    // configure all motors
    configFlywheel(flywheel, "flywheel", flywheelConfigAlert);
    configHood(hood, HOOD_INVERTED, "hood", hoodConfigAlert);
    configKicker(kicker, "kicker", kickerConfigAlert);

    // initialize simulation models

    this.flywheelSim =
        new FlywheelSystemSim(
            FLYWHEEL_KV, FLYWHEEL_KA, FLYWHEEL_GEAR_RATIO, FLYWHEEL_MOMENT_OF_INERTIA, flywheel);
    this.hoodSim =
        new ArmSystemSim(
            hood,
            HOOD_INVERTED,
            HOOD_GEAR_RATIO,
            HOOD_LENGTH_METERS,
            HOOD_MASS_KG,
            Units.rotationsToRadians(HOOD_MIN_ANGLE_ROT),
            Units.rotationsToRadians(HOOD_MAX_ANGLE_ROT),
            Units.rotationsToRadians(HOOD_STARTING_ANGLE_ROT),
            false,
            SUBSYSTEM_NAME + " Hood");
    this.kickerSim =
        new FlywheelSystemSim(
            KICKER_KV, KICKER_KA, KICKER_GEAR_RATIO, KICKER_MOMENT_OF_INERTIA, kicker);
  }

  @Override
  public void updateInputs(ShooterIOInputs inputs) {
    inputs.flywheelConnected =
        flywheelConnectedDebouncer.calculate(
            BaseStatusSignal.isAllGood(
                flywheelVelocityStatusSignal,
                flywheelStatorCurrentStatusSignal,
                flywheelSupplyCurrentStatusSignal,
                flywheelTemperatureStatusSignal,
                flywheelTorqueCurrentStatusSignal));
    inputs.hoodConnected =
        hoodConnectedDebouncer.calculate(
            BaseStatusSignal.isAllGood(
                hoodPositionStatusSignal,
                hoodStatorCurrentStatusSignal,
                hoodSupplyCurrentStatusSignal,
                hoodTemperatureStatusSignal,
                hoodVoltageStatusSignal));
    inputs.kickerConnected =
        kickerConnectedDebouncer.calculate(
            BaseStatusSignal.isAllGood(
                kickerVelocityStatusSignal,
                kickerStatorCurrentStatusSignal,
                kickerSupplyCurrentStatusSignal,
                kickerTemperatureStatusSignal,
                kickerTorqueCurrentStatusSignal));

    // update flywheel motor inputs
    inputs.flywheelStatorCurrent = flywheelStatorCurrentStatusSignal.getValueAsDouble();
    inputs.flywheelSupplyCurrent = flywheelSupplyCurrentStatusSignal.getValueAsDouble();
    inputs.flywheelTemperature = flywheelTemperatureStatusSignal.getValueAsDouble();
    inputs.flywheelTorqueCurrent = flywheelTorqueCurrentStatusSignal.getValueAsDouble();
    inputs.flywheelVelocity = flywheelVelocityStatusSignal.getValueAsDouble();
    inputs.flywheelReferenceVelocity = flywheelReferenceVelocityRPS;

    // update hood inputs
    inputs.hoodStatorCurrent = hoodStatorCurrentStatusSignal.getValueAsDouble();
    inputs.hoodSupplyCurrent = hoodSupplyCurrentStatusSignal.getValueAsDouble();
    inputs.hoodTemperature = hoodTemperatureStatusSignal.getValueAsDouble();
    inputs.hoodVoltage = hoodVoltageStatusSignal.getValueAsDouble();
    inputs.hoodPosition = hoodPositionStatusSignal.getValueAsDouble();
    inputs.hoodReferencePosition = this.hoodReferencePositionRot;

    // update kicker inputs
    inputs.kickerStatorCurrent = kickerStatorCurrentStatusSignal.getValueAsDouble();
    inputs.kickerSupplyCurrent = kickerSupplyCurrentStatusSignal.getValueAsDouble();
    inputs.kickerTemperature = kickerTemperatureStatusSignal.getValueAsDouble();
    inputs.kickerTorqueCurrent = kickerTorqueCurrentStatusSignal.getValueAsDouble();
    inputs.kickerVelocity = kickerVelocityStatusSignal.getValueAsDouble();
    inputs.kickerReferenceVelocity = kickerReferenceVelocityRPS;

    if (Constants.TUNING_MODE) {
      // flywheel
      inputs.flywheelClosedLoopReferenceVelocity = flywheel.getClosedLoopReference().getValue();
      inputs.flywheelClosedLoopReferenceError = flywheel.getClosedLoopError().getValue();

      // hood
      inputs.hoodClosedLoopReferencePosition = hood.getClosedLoopReference().getValue();
      inputs.hoodClosedLoopReferenceError = hood.getClosedLoopError().getValue();

      // kicker
      inputs.kickerClosedLoopReferenceVelocity = kicker.getClosedLoopReference().getValue();
      inputs.kickerClosedLoopReferenceError = kicker.getClosedLoopError().getValue();
    }

    LoggedTunableNumber.ifChanged(
        hashCode(),
        pid -> {
          Slot0Configs config = new Slot0Configs();
          flywheel.getConfigurator().refresh(config);
          config.kP = pid[0];
          config.kI = pid[1];
          config.kD = pid[2];
          config.kS = pid[3];
          config.kV = pid[4];
          config.kA = pid[5];
          flywheel.getConfigurator().apply(config);
        },
        flywheelKP,
        flywheelKI,
        flywheelKD,
        flywheelKS,
        flywheelKV,
        flywheelKA);

    LoggedTunableNumber.ifChanged(
        hashCode(),
        pid -> {
          Slot0Configs config = new Slot0Configs();
          hood.getConfigurator().refresh(config);
          config.kP = pid[0];
          config.kI = pid[1];
          config.kD = pid[2];

          hood.getConfigurator().apply(config);
        },
        hoodKP,
        hoodKI,
        hoodKD);

    LoggedTunableNumber.ifChanged(
        hashCode(),
        pid -> {
          Slot0Configs config = new Slot0Configs();
          kicker.getConfigurator().refresh(config);
          config.kP = pid[0];
          config.kI = pid[1];
          config.kD = pid[2];
          config.kS = pid[3];
          config.kV = pid[4];
          config.kA = pid[5];
          kicker.getConfigurator().apply(config);
        },
        kickerKP,
        kickerKI,
        kickerKD,
        kickerKS,
        kickerKV,
        kickerKA);

    if (Constants.getMode() == Constants.Mode.SIM) {
      flywheelSim.updateSim();
      hoodSim.updateSim();
      kickerSim.updateSim();
    }
  }

  @Override
  public void setFlywheelVelocity(double velocityRPS) {
    flywheel.setControl(flywheelVelocityRequest.withVelocity(velocityRPS));

    this.flywheelReferenceVelocityRPS = velocityRPS;
  }

  @Override
  public void setFlywheelCurrent(double amps) {
    flywheel.setControl(flywheelCurrentRequest.withOutput(amps));
  }

  @Override
  public void setHoodPosition(double positionRot) {
    hood.setControl(hoodPositionRequest.withPosition(positionRot));
    this.hoodReferencePositionRot = positionRot;
  }

  @Override
  public void setHoodVoltage(double voltage) {
    hood.setControl(hoodVoltageRequest.withOutput(voltage));
  }

  @Override
  public void setKickerVelocity(double velocityRPS) {
    kicker.setControl(kickerVelocityRequest.withVelocity(velocityRPS));

    this.kickerReferenceVelocityRPS = velocityRPS;
  }

  @Override
  public void setKickerCurrent(double amps) {
    kicker.setControl(kickerCurrentRequest.withOutput(amps));
  }

  private void configFlywheel(TalonFX flywheel, String motorName, Alert configAlert) {

    TalonFXConfiguration flywheelConfig = new TalonFXConfiguration();

    flywheelConfig.Slot0.kP = flywheelKP.get();
    flywheelConfig.Slot0.kI = flywheelKI.get();
    flywheelConfig.Slot0.kD = flywheelKD.get();
    flywheelConfig.Slot0.kS = flywheelKS.get();
    flywheelConfig.Slot0.kV = flywheelKV.get();
    flywheelConfig.Slot0.kA = flywheelKA.get();

    flywheelConfig.Feedback.SensorToMechanismRatio = FLYWHEEL_GEAR_RATIO;

    Phoenix6Util.applyAndCheckConfiguration(flywheel, flywheelConfig, configAlert);

    flywheelConfig.TorqueCurrent.PeakForwardTorqueCurrent = FLYWHEEL_PEAK_CURRENT_LIMIT;
    flywheelConfig.TorqueCurrent.PeakReverseTorqueCurrent = -FLYWHEEL_PEAK_CURRENT_LIMIT;
    flywheelConfig.CurrentLimits.StatorCurrentLimit = FLYWHEEL_PEAK_CURRENT_LIMIT;
    flywheelConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    flywheelConfig.CurrentLimits.SupplyCurrentLimit = FLYWHEEL_SUPPLY_CURRENT_LIMIT;
    flywheelConfig.CurrentLimits.SupplyCurrentLimitEnable = true;

    FaultReporter.getInstance().registerHardware("Shooter", motorName, flywheel);
  }

  private void configHood(TalonFX hood, boolean isInverted, String motorName, Alert configAlert) {
    TalonFXConfiguration hoodConfig = new TalonFXConfiguration();

    hoodConfig.Slot0.kP = hoodKP.get();
    hoodConfig.Slot0.kI = hoodKI.get();
    hoodConfig.Slot0.kD = hoodKD.get();

    hoodConfig.Feedback.SensorToMechanismRatio = HOOD_GEAR_RATIO;

    hoodConfig.MotorOutput.Inverted =
        isInverted ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    hoodConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;

    SoftwareLimitSwitchConfigs hoodLimitSwitches = hoodConfig.SoftwareLimitSwitch;

    hoodLimitSwitches.ForwardSoftLimitEnable = true;
    hoodLimitSwitches.ForwardSoftLimitThreshold = HOOD_UPPER_ANGLE_LIMIT_ROT;
    hoodLimitSwitches.ReverseSoftLimitEnable = true;
    hoodLimitSwitches.ReverseSoftLimitThreshold = HOOD_LOWER_ANGLE_LIMIT_ROT;

    Phoenix6Util.applyAndCheckConfiguration(hood, hoodConfig, configAlert);

    hoodConfig.CurrentLimits.StatorCurrentLimit = HOOD_PEAK_CURRENT_LIMIT;
    hoodConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    hoodConfig.CurrentLimits.SupplyCurrentLimit = HOOD_PEAK_CURRENT_LIMIT;
    hoodConfig.CurrentLimits.SupplyCurrentLowerLimit = HOOD_CONTINUOUS_CURRENT_LIMIT;
    hoodConfig.CurrentLimits.SupplyCurrentLowerTime = HOOD_PEAK_CURRENT_DURATION;
    hoodConfig.CurrentLimits.SupplyCurrentLimitEnable = true;

    hood.setPosition(HOOD_STARTING_ANGLE_ROT);

    FaultReporter.getInstance().registerHardware("Shooter", motorName, hood);
  }

  private void configKicker(TalonFX kicker, String motorName, Alert configAlert) {
    TalonFXConfiguration kickerConfig = new TalonFXConfiguration();

    kickerConfig.Slot0.kP = kickerKP.get();
    kickerConfig.Slot0.kI = kickerKI.get();
    kickerConfig.Slot0.kD = kickerKD.get();
    kickerConfig.Slot0.kS = kickerKS.get();
    kickerConfig.Slot0.kV = kickerKV.get();
    kickerConfig.Slot0.kA = kickerKA.get();

    kickerConfig.Feedback.SensorToMechanismRatio = KICKER_GEAR_RATIO;

    Phoenix6Util.applyAndCheckConfiguration(kicker, kickerConfig, configAlert);

    kickerConfig.TorqueCurrent.PeakForwardTorqueCurrent = KICKER_PEAK_CURRENT_LIMIT;
    kickerConfig.TorqueCurrent.PeakReverseTorqueCurrent = -KICKER_PEAK_CURRENT_LIMIT;
    kickerConfig.CurrentLimits.StatorCurrentLimit = KICKER_PEAK_CURRENT_LIMIT;
    kickerConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    kickerConfig.CurrentLimits.SupplyCurrentLimit = KICKER_SUPPLY_CURRENT_LIMIT;
    kickerConfig.CurrentLimits.SupplyCurrentLimitEnable = true;

    FaultReporter.getInstance().registerHardware("Shooter", motorName, kicker);
  }
}
