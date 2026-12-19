package frc.robot.subsystems;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.sim.TalonFXSimState;

import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.math.util.Units;
import org.wpilib.system.RobotController;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.simulation.FlywheelSim;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import frc.robot.constants.subsystems.FlywheelConstants;

public class FlywheelSubsystem extends SubsystemBase {
    // Motor (given)
    private final TalonFX m_motor = new TalonFX(FlywheelConstants.DEVICE_ID, new CANBus());

    // Control requests
    private final VoltageOut m_voltageOut = new VoltageOut(0.0);
    private final VelocityVoltage m_velocityRequest = new VelocityVoltage(0.0).withSlot(0);

    // The speed we are currently asking for, in rotations per second. 0 = not
    // trying to hold a speed.
    private double m_targetRps = 0.0;

    // Simulation (given, no need to change)
    private final TalonFXSimState m_motorSim = m_motor.getSimState();
    private final FlywheelSim m_plant = new FlywheelSim(
            Models.flywheelFromPhysicalConstants(DCMotor.getKrakenX60(1), FlywheelConstants.MOI,
                    FlywheelConstants.GEAR_RATIO),
            DCMotor.getKrakenX60(1));

    public FlywheelSubsystem() {
        var cfg = new TalonFXConfiguration();

        cfg.Feedback.SensorToMechanismRatio = FlywheelConstants.GEAR_RATIO;
        cfg.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        cfg.CurrentLimits.StatorCurrentLimit = FlywheelConstants.STATOR_CURRENT_LIMIT;
        cfg.CurrentLimits.SupplyCurrentLimit = FlywheelConstants.SUPPLY_CURRENT_LIMIT;
        cfg.CurrentLimits.SupplyCurrentLowerLimit = FlywheelConstants.SUPPLY_CURRENT_LOWER_LIMIT;
        cfg.CurrentLimits.SupplyCurrentLowerTime = FlywheelConstants.SUPPLY_CURRENT_LOWER_TIME;
        cfg.CurrentLimits.StatorCurrentLimitEnable = true;
        cfg.CurrentLimits.SupplyCurrentLimitEnable = true;

        cfg.Slot0.kP = FlywheelConstants.KP;
        cfg.Slot0.kA = FlywheelConstants.KA;
        cfg.Slot0.kS = FlywheelConstants.KS;
        cfg.Slot0.kV = theoreticalKV(FlywheelConstants.GEAR_RATIO);

        m_motor.getConfigurator().apply(cfg);
    }

    // ===================== Level 1: open loop =====================

    /** Runs the motor at a fixed voltage. No feedback. */
    public void runAtVolts(double volts) {
        m_motor.setControl(m_voltageOut.withOutput(volts));
        m_targetRps = 0.0;
    }

    /** While scheduled, run at the given voltage. Stop when it ends. */
    public Command runAtVoltsCommand(double volts) {
        return runEnd(() -> runAtVolts(volts), this::stop).withName("Flywheel running at " + volts + " volts");
    }

    /** Stops the motor (NeutralOut) and clears the target. */
    public void stop() {
        m_targetRps = 0.0;
        m_motor.setControl(new NeutralOut());
    }

    /** Current flywheel speed in rotations per second (flywheel, not motor). */
    public double getVelocityRps() {
        return m_motor.getVelocity().getValueAsDouble();
    }

    // ===================== Level 2: velocity control =====================

    /**
     * Theoretical kV in volts per (flywheel rotation per second).
     *
     * At 12 V with no load, the motor spins at its free speed. How fast does the
     * flywheel spin then?
     */
    public static double theoreticalKV(double gearRatio) {
        return FlywheelConstants.SHOOTING_VOLTAGE / (FlywheelConstants.KRAKEN_X60_FREE_SPEED_RPS / gearRatio) * 0.8;
    }

    /** Tells the motor controller to hold this speed, using its onboard PID. */
    public void setTargetRps(double rps) {
        m_targetRps = rps;
        m_motor.setControl(m_velocityRequest.withVelocity(rps));
    }

    /** While scheduled, hold the given speed. Stop when it ends. */
    public Command runAtRpsCommand(double rps) {
        return runEnd(() -> setTargetRps(rps), this::stop).withName("Flywheel running at " + rps + " rps");
    }

    // ===================== Level 3: ready to shoot? =====================

    /**
     * True if we are holding a speed and are within TOLERANCE_RPS of it.
     * Think about it: what should this return when the target is 0?
     */
    public boolean atSpeed() {
        if (m_targetRps <= 0.0) {
            return false;
        }
        return Math.abs(getVelocityRps() - m_targetRps) < FlywheelConstants.TOLERANCE_RPS;
    }

    // ===================== Logging =====================

    @Override
    public void periodic() {
        Telemetry.log("Flywheel/Velocity (RPS)", getVelocityRps());
        Telemetry.log("Flywheel/StatorCurrent", m_motor.getStatorCurrent().getValueAsDouble());
        Telemetry.log("Flywheel/AppliedVoltage", m_motor.getMotorVoltage().getValueAsDouble());
        Telemetry.log("Flywheel/m_targetRps", m_targetRps);
        Telemetry.log("Flywheel/atSpeed", atSpeed());
    }

    @Override
    public void simulationPeriodic() {
        m_motorSim.setSupplyVoltage(RobotController.getBatteryVoltage());

        m_plant.setInputVoltage(m_motorSim.getMotorVoltage());
        m_plant.update(0.020);

        double flywheelRps = Units.radiansToRotations(m_plant.getAngularVelocity());
        double rotorRps = flywheelRps * FlywheelConstants.GEAR_RATIO;
        m_motorSim.setRotorVelocity(rotorRps);
        m_motorSim.addRotorPosition(rotorRps * 0.020);
    }
}
