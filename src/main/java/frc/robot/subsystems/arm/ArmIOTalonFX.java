package frc.robot.subsystems.arm;

import static frc.robot.subsystems.arm.ArmConstants.*;
import static frc.robot.subsystems.arm.ArmConstants.COMPLIANT_LEFT_KD;
import static frc.robot.subsystems.arm.ArmConstants.COMPLIANT_LEFT_KI;
import static frc.robot.subsystems.arm.ArmConstants.COMPLIANT_LEFT_KP;
import static frc.robot.subsystems.arm.ArmConstants.COMPLIANT_LEFT_KS;
import static frc.robot.subsystems.arm.ArmConstants.COMPLIANT_LEFT_KV;
import static frc.robot.subsystems.arm.ArmConstants.COMPLIANT_LEFT_MOTOR_ID;
import static frc.robot.subsystems.arm.ArmConstants.COMPLIANT_RIGHT_KD;
import static frc.robot.subsystems.arm.ArmConstants.COMPLIANT_RIGHT_KI;
import static frc.robot.subsystems.arm.ArmConstants.COMPLIANT_RIGHT_KP;
import static frc.robot.subsystems.arm.ArmConstants.COMPLIANT_RIGHT_KS;
import static frc.robot.subsystems.arm.ArmConstants.COMPLIANT_RIGHT_KV;
import static frc.robot.subsystems.arm.ArmConstants.COMPLIANT_RIGHT_MOTOR_ID;
import static frc.robot.subsystems.arm.ArmConstants.PIVOT_KA;
import static frc.robot.subsystems.arm.ArmConstants.PIVOT_KA_EXPO;
import static frc.robot.subsystems.arm.ArmConstants.PIVOT_KD;
import static frc.robot.subsystems.arm.ArmConstants.PIVOT_KG;
import static frc.robot.subsystems.arm.ArmConstants.PIVOT_KI;
import static frc.robot.subsystems.arm.ArmConstants.PIVOT_KP;
import static frc.robot.subsystems.arm.ArmConstants.PIVOT_KS;
import static frc.robot.subsystems.arm.ArmConstants.PIVOT_KV_EXPO;
import static frc.robot.subsystems.arm.ArmConstants.PIVOT_MOTOR_ID;
import static frc.robot.subsystems.arm.ArmConstants.ROLLER_KD;
import static frc.robot.subsystems.arm.ArmConstants.ROLLER_KI;
import static frc.robot.subsystems.arm.ArmConstants.ROLLER_KP;
import static frc.robot.subsystems.arm.ArmConstants.ROLLER_KS;
import static frc.robot.subsystems.arm.ArmConstants.ROLLER_KV;
import static frc.robot.subsystems.arm.ArmConstants.ROLLER_MOTOR_ID;
import static frc.robot.subsystems.arm.ArmConstants.WRIST_KD;
import static frc.robot.subsystems.arm.ArmConstants.WRIST_KG;
import static frc.robot.subsystems.arm.ArmConstants.WRIST_KI;
import static frc.robot.subsystems.arm.ArmConstants.WRIST_KP;
import static frc.robot.subsystems.arm.ArmConstants.WRIST_KS;
import static frc.robot.subsystems.arm.ArmConstants.WRIST_MOTOR_ID;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import frc.lib.team3061.RobotConfig;
import frc.lib.team6328.util.LoggedTunableNumber;

public class ArmIOTalonFX implements ArmIO {
    private TalonFX compliantLeft;
    private TalonFX compliantRight;
    private TalonFX roller;
    private TalonFX wrist;
    private TalonFX pivot;

    private VoltageOut wristVoltageRequest;
    private VoltageOut pivotVoltageRequest;

    private PositionVoltage wristPositionRequest;
    private PositionVoltage pivotPositionRequest;

    private TorqueCurrentFOC compliantLeftCurrentRequest;
    private TorqueCurrentFOC compliantRightCurrentRequest;
    private TorqueCurrentFOC rollerCurrentRequest;

    private VelocityTorqueCurrentFOC compliantLeftVelocityRequest;
    private VelocityTorqueCurrentFOC compliantRightVelocityRequest;
    private VelocityTorqueCurrentFOC rollerVelocityRequest;

    private Alert compliantLeftConfigAlert =
        new Alert("Failed to apply configuration for manipulator.", AlertType.kError);
    private Alert compliantRightConfigAlert =
        new Alert("Failed to apply configuration for manipulator.", AlertType.kError);
    private Alert rollerConfigAlert =
        new Alert("Failed to apply configuration for manipulator.", AlertType.kError);
    private Alert wristConfigAlert =
        new Alert("Failed to apply configuration for manipulator.", AlertType.kError);
    private Alert pivotLeftConfigAlert =
        new Alert("Failed to apply configuration for manipulator.", AlertType.kError);

    // tunables
    private final LoggedTunableNumber compliantLeftkP =
        new LoggedTunableNumber("Arm/CompliantLeft/kP", COMPLIANT_LEFT_KP);
    private final LoggedTunableNumber compliantLeftkI =
        new LoggedTunableNumber("Arm/CompliantLeft/kI", COMPLIANT_LEFT_KI);
    private final LoggedTunableNumber compliantLeftkD =
        new LoggedTunableNumber("Arm/CompliantLeft/kD", COMPLIANT_LEFT_KD);
    private final LoggedTunableNumber compliantLeftkS =
        new LoggedTunableNumber("Arm/CompliantLeft/kS", COMPLIANT_LEFT_KS);
    private final LoggedTunableNumber compliantLeftkV =
        new LoggedTunableNumber("Arm/CompliantLeft/kV", COMPLIANT_LEFT_KV);

    private final LoggedTunableNumber compliantRightkP =
        new LoggedTunableNumber("Arm/CompliantRight/kP", COMPLIANT_RIGHT_KP);
    private final LoggedTunableNumber compliantRightkI =
        new LoggedTunableNumber("Arm/CompliantRight/kI", COMPLIANT_RIGHT_KI);
    private final LoggedTunableNumber compliantRightkD =
        new LoggedTunableNumber("Arm/CompliantRight/kD", COMPLIANT_RIGHT_KD);
    private final LoggedTunableNumber compliantRightkS =
        new LoggedTunableNumber("Arm/CompliantRight/kS", COMPLIANT_RIGHT_KS);
    private final LoggedTunableNumber compliantRightkV =
        new LoggedTunableNumber("Arm/CompliantRight/kV", COMPLIANT_RIGHT_KV);

    private final LoggedTunableNumber rollerkP =
        new LoggedTunableNumber("Arm/Roller/kP", ROLLER_KP);
    private final LoggedTunableNumber rollerkI =
        new LoggedTunableNumber("Arm/Roller/kI", ROLLER_KI);
    private final LoggedTunableNumber rollerkD =
        new LoggedTunableNumber("Arm/Roller/kD", ROLLER_KD);
    private final LoggedTunableNumber rollerkS =
        new LoggedTunableNumber("Arm/Roller/kS", ROLLER_KS);
    private final LoggedTunableNumber rollerkV =
        new LoggedTunableNumber("Arm/Roller/kV", ROLLER_KV);

    private final LoggedTunableNumber wristkP =
        new LoggedTunableNumber("Arm/Wrist/kP", WRIST_KP);
    private final LoggedTunableNumber wristkI =
        new LoggedTunableNumber("Arm/Wrist/kI", WRIST_KI);
    private final LoggedTunableNumber wristkD =
        new LoggedTunableNumber("Arm/Wrist/kD", WRIST_KD);
    private final LoggedTunableNumber wristkS =
        new LoggedTunableNumber("Arm/Wrist/kS", WRIST_KS);
    private final LoggedTunableNumber wristkG =
        new LoggedTunableNumber("Arm/Wrist/kG", WRIST_KG);

    private final LoggedTunableNumber pivotkP =
        new LoggedTunableNumber("Arm/Pivot/kP", PIVOT_KP);
    private final LoggedTunableNumber pivotkI =
        new LoggedTunableNumber("Arm/Pivot/kI", PIVOT_KI);
    private final LoggedTunableNumber pivotkD =
        new LoggedTunableNumber("Arm/Pivot/kD", PIVOT_KD);
    private final LoggedTunableNumber pivotkS =
        new LoggedTunableNumber("Arm/Pivot/kS", PIVOT_KS);
    private final LoggedTunableNumber pivotkG =
        new LoggedTunableNumber("Arm/Pivot/kG", PIVOT_KG);
    private final LoggedTunableNumber pivotkA =
        new LoggedTunableNumber("Arm/Pivot/kA", PIVOT_KA);
    private final LoggedTunableNumber pivotKvExpo =
        new LoggedTunableNumber("Arm/Pivot/kG", PIVOT_KV_EXPO);
    private final LoggedTunableNumber pivotKaExpo =
        new LoggedTunableNumber("Arm/Pivot/kG", PIVOT_KA_EXPO);

    private StatusSignal<AngularVelocity> compliantMotorLeftVelocityStatusSignal;
    private StatusSignal<AngularVelocity> compliantMotorRightVelocityStatusSignal;
    private StatusSignal<AngularVelocity> rollerMotorVelocityStatusSignal;

    private StatusSignal<Current> compliantMotorLeftStatorCurrentStatusSignal;
    private StatusSignal<Current> compliantMotorRightStatorCurrentStatusSignal;
    private StatusSignal<Current> rollerMotorStatorCurrentStatusSignal;

    private StatusSignal<Temperature> compliantMotorLeftTemperatureStatusSignal;
    private StatusSignal<Temperature> compliantMotorRightTemperatureStatusSignal;
    private StatusSignal<Temperature> rollerMotorTemperatureStatusSignal;
    private StatusSignal<Temperature> wristMotorTemperatureStatusSignal;
    private StatusSignal<Temperature> pivotMotorTemperatureStatusSignal;

    private StatusSignal<Current> compliantMotorLeftSupplyCurrentStatusSignal;
    private StatusSignal<Current> compliantMotorRightSupplyCurrentStatusSignal;
    private StatusSignal<Current> rollerMotorSupplyCurrentStatusSignal;

    private StatusSignal<Current> compliantMotorLeftTorqueCurrentStatusSignal;
    private StatusSignal<Current> compliantMotorRightTorqueCurrentStatusSignal;

    private StatusSignal<Voltage> wristMotorVoltageStatusSignal;
    private StatusSignal<Voltage> pivotMotorVoltageStatusSignal;

    private StatusSignal<Angle> pivotMotorAngleStatusSignal;
    private StatusSignal<Angle> wristMotorAngleStatusSignal;


public ArmIOTalonFX() {
    compliantLeft = new TalonFX(COMPLIANT_LEFT_MOTOR_ID, RobotConfig.getInstance().getCANBus());
    compliantRight = new TalonFX(COMPLIANT_RIGHT_MOTOR_ID, RobotConfig.getInstance().getCANBus());
    roller = new TalonFX(ROLLER_MOTOR_ID, RobotConfig.getInstance().getCANBus());
    wrist = new TalonFX(WRIST_MOTOR_ID, RobotConfig.getInstance().getCANBus());
    pivot = new TalonFX(PIVOT_MOTOR_ID, RobotConfig.getInstance().getCANBus());

    wristVoltageRequest = new VoltageOut(0.0);
    pivotVoltageRequest = new VoltageOut(0.0);

    wristPositionRequest = new PositionVoltage(0.0);
    pivotPositionRequest = new PositionVoltage(0.0);


    compliantLeftCurrentRequest = new TorqueCurrentFOC(0.0);
    compliantRightCurrentRequest = new TorqueCurrentFOC(0.0);
    rollerCurrentRequest = new TorqueCurrentFOC(0.0);

    compliantLeftVelocityRequest = new VelocityTorqueCurrentFOC(0.0);
    compliantRightVelocityRequest = new VelocityTorqueCurrentFOC(0.0);
    rollerVelocityRequest = new VelocityTorqueCurrentFOC(0.0);

    // assign compliant left status signals
    compliantMotorLeftSupplyCurrentStatusSignal = compliantLeft.getSupplyCurrent();
    compliantMotorLeftStatorCurrentStatusSignal = compliantLeft.getStatorCurrent();
    compliantMotorLeftVelocityStatusSignal = compliantLeft.getVelocity();
    compliantMotorLeftTemperatureStatusSignal = compliantLeft.getDeviceTemp();
    compliantMotorLeftTorqueCurrentStatusSignal = compliantLeft.getTorqueCurrent();

    // assign compliant right status signals
    compliantMotorRightSupplyCurrentStatusSignal = compliantRight.getSupplyCurrent();
    compliantMotorRightStatorCurrentStatusSignal = compliantRight.getStatorCurrent();
    compliantMotorRightVelocityStatusSignal = compliantRight.getVelocity();
    compliantMotorRightTemperatureStatusSignal = compliantRight.getDeviceTemp();
    compliantMotorRightTorqueCurrentStatusSignal = compliantRight.getTorqueCurrent();

    Phoenix6Util.registerSignals(
        true, 
        // compliant left
        compliantMotorLeftSupplyCurrentStatusSignal,
    compliantMotorLeftStatorCurrentStatusSignal,
    compliantMotorLeftVelocityStatusSignal,
    compliantMotorLeftTemperatureStatusSignal = compliantLeft.getDeviceTemp();
    compliantMotorLeftTorqueCurrentStatusSignal = compliantLeft.getTorqueCurrent();

        );

    funnelMotorVelocity = funnelMotor.getVelocity();
    indexerMotorVelocity = indexerMotor.getVelocity();

    funnelMotorVoltage = funnelMotor.getMotorVoltage();
    indexerMotorVoltage = indexerMotor.getMotorVoltage();
    pivotMotorVoltage = pivotMotor.getMotorVoltage();

    funnelMotorSupplyCurrent = funnelMotor.getSupplyCurrent();
    indexerMotorSupplyCurrent = indexerMotor.getSupplyCurrent();
    pivotMotorSupplyCurrent = pivotMotor.getSupplyCurrent();

    funnelMotorTemp = funnelMotor.getDeviceTemp();
    indexerMotorTemp = indexerMotor.getDeviceTemp();
    pivotMotorTemp = pivotMotor.getDeviceTemp();

    funnelMotorStatorCurrent = funnelMotor.getStatorCurrent();
    indexerMotorStatorCurrent = indexerMotor.getStatorCurrent();
    pivotMotorStatorCurrent = pivotMotor.getStatorCurrent();

    indexerPositionRotations = indexerMotor.getPosition();

    pivotMotorAngle = pivotMotor.getPosition();

}
}