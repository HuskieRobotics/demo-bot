package frc.robot.subsystems.shooter;

import static frc.robot.subsystems.shooter.ShooterConstants.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import frc.lib.team3061.sim.ArmSystemSim;
import frc.lib.team3061.sim.FlywheelSystemSim;
import frc.lib.team254.Phoenix6Util;
import frc.lib.team3015.subsystem.FaultReporter;
import frc.lib.team3061.RobotConfig;
import frc.lib.team6328.util.LoggedTunableNumber;
import frc.robot.Constants;

public class ShooterIOTalonFX implements ShooterIO {

    private VelocityTorqueCurrentFOC flywheelVelocityRequest;
    private TorqueCurrentFOC flywheelCurrentRequest;

    private PositionVoltage hoodPositionRequest;
    private VoltageOut hoodVoltageRequest;

    //Flywheel SS
    private StatusSignal<Current> flywheelStatorCurrentStatusSignal;
    private StatusSignal<Current> flywheelSupplyCurrentStatusSignal;
    private StatusSignal<Current> flywheelTorqueCurrentStatusSignal;
    private StatusSignal<AngularVelocity> flywheelVelocityStatusSignal;
    private StatusSignal<Temperature> flywheelTemperatureStatusSignal;

    //Hood SS
    private StatusSignal<Current> hoodStatorCurrentStatusSignal;
    private StatusSignal<Current> hoodSupplyCurrentStatusSignal;
    private StatusSignal<Voltage> hoodVoltageStatusSignal;
    private StatusSignal<Angle> hoodPositionStatusSignal;
    private StatusSignal<Temperature> hoodTemperatureStatusSignal;

    //reference stuff
    private double flywheelReferenceVelocityRPS = 0.0;
    private double hoodReferencePositionRot = 0.0;

    //debouncers
    private final Debouncer flywheelConnectedDebouncer = new Debouncer(0.5);
    private final Debouncer hoodConnectedDebouncer = new Debouncer(0.5);

    //declare TalonFX motor controller variables
    private TalonFX flywheel;
    private TalonFX hood;

    //config alerts
    private Alert flywheelConfigAlert = 
        new Alert("Failed to apply configuration for the flywheel motor.", AlertType.kError);
    private Alert hoodConfigAlert =
        new Alert("Failed to apply configuration for hood motor.", AlertType.kError); 
        
    //declare LoggedTunableNumber objects to adjust PID and Feedforward control gains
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

    private final LoggedTunableNumber hoodKP = 
        new LoggedTunableNumber("Shooter/Hood kP", HOOD_KP);
    private final LoggedTunableNumber hoodKI = 
        new LoggedTunableNumber("Shooter/Hood kI", HOOD_KI);
    private final LoggedTunableNumber hoodKD = 
        new LoggedTunableNumber("Shooter/Hood kD", HOOD_KD);
    
    //declare simulation models for shooter's mechanisms
    private FlywheelSystemSim flywheelSim;
    private ArmSystemSim hoodSim;

    public ShooterIOTalonFX(){

    flywheel = new TalonFX(FLYWHEEL_MOTOR_ID, RobotConfig.getInstance().getCANBus());
    hood = new TalonFX(HOOD_MOTOR_ID, RobotConfig.getInstance().getCANBus());

    flywheelVelocityRequest = new VelocityTorqueCurrentFOC(0.0);
    flywheelCurrentRequest = new TorqueCurrentFOC(0.0);

    hoodVoltageRequest = new VoltageOut(0.0);
    hoodPositionRequest = new PositionVoltage(0.0);

    //assign flywheel SSs

    flywheelSupplyCurrentStatusSignal = flywheel.getSupplyCurrent();
    flywheelTorqueCurrentStatusSignal = flywheel.getTorqueCurrent();
    flywheelVelocityStatusSignal = flywheel.getVelocity();
    flywheelStatorCurrentStatusSignal = flywheel.getStatorCurrent();
    flywheelTemperatureStatusSignal = flywheel.getDeviceTemp();
    
    //assign hood SSs
    hoodSupplyCurrentStatusSignal = hood.getSupplyCurrent();
    hoodStatorCurrentStatusSignal = hood.getStatorCurrent();
    hoodVoltageStatusSignal = hood.getMotorVoltage();
    hoodTemperatureStatusSignal = hood.getDeviceTemp();
    hoodPositionStatusSignal = hood.getPosition();

    Phoenix6Util.registerSignals(
        true,
        //flywheel
        flywheelSupplyCurrentStatusSignal,
        flywheelTorqueCurrentStatusSignal,
        flywheelVelocityStatusSignal,
        flywheelStatorCurrentStatusSignal,
        flywheelTemperatureStatusSignal,

        //hood
        hoodSupplyCurrentStatusSignal,
        hoodStatorCurrentStatusSignal,
        hoodVoltageStatusSignal,
        hoodTemperatureStatusSignal,
        hoodPositionStatusSignal
        );

    //configure all motors
    configFlywheel(flywheel, "flywheel", flywheelConfigAlert);
    configHood(hood, "hood", hoodConfigAlert);

    //initialize simulation models

        this.flywheelSim =
            new FlywheelSystemSim(
            FLYWHEEL_KV,
            FLYWHEEL_KA,
            FLYWHEEL_GEAR_RATIO,
            FLYWHEEL_MOMENT_OF_INERTIA,
            flywheel);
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
                    flywheelTorqueCurrentStatusSignal
                ));
        inputs.hoodConnected = 
            hoodConnectedDebouncer.calculate(
                BaseStatusSignal.isAllGood(
                    hoodPositionStatusSignal,
                    hoodStatorCurrentStatusSignal,
                    hoodSupplyCurrentStatusSignal,
                    hoodTemperatureStatusSignal,
                    hoodVoltageStatusSignal
                ));
        
        //update flywheel motor inputs
        inputs.flywheelStatorCurrent = flywheelStatorCurrentStatusSignal.getValueAsDouble();
        inputs.flywheelSupplyCurrent = flywheelSupplyCurrentStatusSignal.getValueAsDouble();
        inputs.flywheelTemperature = flywheelTemperatureStatusSignal.getValueAsDouble();
        inputs.flywheelTorqueCurrent = flywheelTorqueCurrentStatusSignal.getValueAsDouble();
        inputs.flywheelVelocity = flywheelVelocityStatusSignal.getValueAsDouble();
        inputs.flywheelReferenceVelocity = flywheelReferenceVelocityRPS;

        //update hood inputs
        inputs.hoodStatorCurrent = hoodStatorCurrentStatusSignal.getValueAsDouble();
        inputs.hoodSupplyCurrent = hoodSupplyCurrentStatusSignal.getValueAsDouble();
        inputs.hoodTemperature = hoodTemperatureStatusSignal.getValueAsDouble();
        inputs.hoodVoltage = hoodVoltageStatusSignal.getValueAsDouble();
        inputs.hoodPosition = hoodPositionStatusSignal.getValueAsDouble();
        inputs.hoodReferencePosition = this.hoodReferencePositionRot;

        if (Constants.TUNING_MODE) {
            //flywheel
            inputs.flywheelClosedLoopReferenceVelocity = 
                flywheel.getClosedLoopReference().getValue();
            inputs.flywheelClosedLoopReferenceError = 
                flywheel.getClosedLoopError().getValue();
            
            //hood
            inputs.hoodClosedLoopReferencePosition = hood.getClosedLoopReference().getValue();
            inputs.hoodClosedLoopReferenceError = hood.getClosedLoopError().getValue();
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
            flywheelKD,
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
            
            
        if (Constants.getMode() == Constants.Mode.SIM){
            flywheelSim.updateSim();
            hoodSim.updateSim();
        }
    }

    @Override
    public void setFlywheelVelocity(double velocityRPS){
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
    public void setHoodVoltage(double voltage){
        hood.setControl(hoodVoltageRequest.withOutput(voltage));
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

        Phoenix6Util.applyAndCheckConfiguration(flywheel,flywheelConfig, configAlert);

        FaultReporter.getInstance().registerHardware("Shooter", motorName, flywheel);
    }

    private void configHood(TalonFX hood, String motorName, Alert configAlert) {
        TalonFXConfiguration hoodConfig = new TalonFXConfiguration();

        hoodConfig.Slot0.kP = hoodKP.get();
        hoodConfig.Slot0.kI = hoodKI.get();
        hoodConfig.Slot0.kD = hoodKD.get();

        hoodConfig.Feedback.SensorToMechanismRatio = HOOD_GEAR_RATIO;

        Phoenix6Util.applyAndCheckConfiguration(hood, hoodConfig, configAlert);

        FaultReporter.getInstance().registerHardware("Shooter", motorName, hood);
    }
}
