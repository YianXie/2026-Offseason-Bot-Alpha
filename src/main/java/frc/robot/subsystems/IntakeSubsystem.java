package frc.robot.subsystems;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.sim.TalonFXSimState;

import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.math.util.Units;
import org.wpilib.system.RobotController;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import frc.robot.constants.subsystems.IntakeConstants;
import frc.robot.sensors.BeamBreakSensor;

public class IntakeSubsystem extends SubsystemBase {
    private final TalonFX m_motor = new TalonFX(IntakeConstants.DEVICE_ID, new CANBus());
    private final BeamBreakSensor m_beamBreak = new BeamBreakSensor(IntakeConstants.BEAM_BREAK_CHANNEL,
            IntakeConstants.BEAM_BREAK_DEBOUNCE_SECONDS,
            IntakeConstants.BEAM_BREAK_FALSE_WHEN_BROKEN);

    private final TalonFXSimState m_motorSim = m_motor.getSimState();
    private final DCMotorSim m_plant = new DCMotorSim(
            Models.singleJointedArmFromPhysicalConstants(DCMotor.getKrakenX60(1), IntakeConstants.MOI,
                    IntakeConstants.GEAR_RATIO),
            DCMotor.getKrakenX60(1));

    private final VoltageOut m_voltageOut = new VoltageOut(0.0);

    public IntakeSubsystem() {
        var cfg = new TalonFXConfiguration();
        cfg.Feedback.SensorToMechanismRatio = IntakeConstants.GEAR_RATIO;
        cfg.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        cfg.CurrentLimits.StatorCurrentLimit = IntakeConstants.STATOR_CURRENT_LIMIT;
        cfg.CurrentLimits.SupplyCurrentLimit = IntakeConstants.SUPPLY_CURRENT_LIMIT;
        cfg.CurrentLimits.SupplyCurrentLowerLimit = IntakeConstants.SUPPLY_CURRENT_LOWER_LIMIT;
        cfg.CurrentLimits.SupplyCurrentLowerTime = IntakeConstants.SUPPLY_CURRENT_LOWER_TIME;
        cfg.CurrentLimits.StatorCurrentLimitEnable = true;
        cfg.CurrentLimits.SupplyCurrentLimitEnable = true;
        m_motor.getConfigurator().apply(cfg);
    }

    public void runAtVolts(double volts) {
        m_motor.setControl(m_voltageOut.withOutput(volts));
    }

    public Command runAtVoltsCommand(double volts) {
        return runEnd(() -> {
            runAtVolts(volts);
        }, this::stop).withName("Intake running at " + volts + " volts");
    }

    public void stop() {
        m_motor.disable();
    }

    public boolean hasGamePiece() {
        return m_beamBreak.isBroken();
    }

    @Override
    public void periodic() {
        Telemetry.log("Intake/Motor/StatorCurrent (A)", m_motor.getStatorCurrent().getValueAsDouble());
        Telemetry.log("Intake/Motor/SupplyCurrent (A)", m_motor.getSupplyCurrent().getValueAsDouble());
        Telemetry.log("Intake/Motor/AppliedVoltage (V)", m_motor.getMotorVoltage().getValueAsDouble());
        Telemetry.log("Intake/Motor/Velocity (mechanism RPS)", m_motor.getVelocity().getValueAsDouble());
    }

    @Override
    public void simulationPeriodic() {
        m_motorSim.setSupplyVoltage(RobotController.getBatteryVoltage());

        m_plant.setInputVoltage(m_motorSim.getMotorVoltage());
        m_plant.update(0.020);

        m_motorSim.setRawRotorPosition(
                Units.radiansToRotations(m_plant.getAngularPosition()) * IntakeConstants.GEAR_RATIO);
        m_motorSim
                .setRotorVelocity(
                        Units.radiansToRotations(m_plant.getAngularVelocity())
                                * IntakeConstants.GEAR_RATIO);
    }
}
