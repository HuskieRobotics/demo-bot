package frc.robot.subsystems.shooter;

import static frc.robot.subsystems.shooter.ShooterConstants.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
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
import frc.lib.team3061.RobotConfig;
import frc.lib.team6328.util.LoggedTunableNumber;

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

    //config motors
    //configFlywheel(flywheel, "flywheel", flywheelConfigAlert);
    //configHood(hood, "hood", hoodConfigAlert);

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
        inputs.flywheelClosedLoopReferenceVelocity = flywheelReferenceVelocityRPS;
    }
}
