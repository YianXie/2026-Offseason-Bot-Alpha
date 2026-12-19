package frc.robot.subsystems;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.sim.TalonFXSimState;

import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.filter.Debouncer.DebounceType;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.Units;
import org.wpilib.util.Alert;
import org.wpilib.system.RobotController;
import org.wpilib.driverstation.RobotState;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.util.Alert.Level;
import org.wpilib.simulation.ElevatorSim;
import org.wpilib.smartdashboard.Mechanism2d;
import org.wpilib.smartdashboard.MechanismLigament2d;
import org.wpilib.smartdashboard.MechanismRoot2d;
import org.wpilib.util.Color8Bit;
import org.wpilib.command2.Command;
import org.wpilib.command2.SequentialCommandGroup;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.WaitUntilCommand;
import frc.robot.constants.subsystems.ElevatorConstants;

public class ElevatorSubsystem extends SubsystemBase {
    private final TalonFX m_leader = new TalonFX(ElevatorConstants.LEADER_DEVICE_ID, new CANBus());
    private final TalonFX m_follower = new TalonFX(ElevatorConstants.FOLLOWER_DEVICE_ID, new CANBus());

    private final DCMotor m_gearbox = DCMotor.getKrakenX60(2);
    private final ElevatorSim m_elevatorSim = new ElevatorSim(
            m_gearbox,
            ElevatorConstants.GEAR_RATIO,
            ElevatorConstants.CARRIAGE_MASS_KG,
            Units.inchesToMeters(ElevatorConstants.PULLEY_CIRCUMFERENCE_INCHES / 2 / Math.PI)
                    * ElevatorConstants.STAGE_FACTOR,
            Units.inchesToMeters(ElevatorConstants.MIN_HEIGHT_INCHES),
            Units.inchesToMeters(ElevatorConstants.MAX_HEIGHT_INCHES),
            true,
            0.0);
    private final TalonFXSimState m_leaderSim = m_leader.getSimState();
    private final TalonFXSimState m_followerSim = m_follower.getSimState();

    private final VoltageOut m_manualVoltageOut = new VoltageOut(0.0);
    private final VoltageOut m_homingVoltageOut = new VoltageOut(0.0).withIgnoreSoftwareLimits(true);
    private final MotionMagicVoltage m_motionMagicVoltage = new MotionMagicVoltage(0.0);

    private final Debouncer m_atGoalDebouncer = new Debouncer(ElevatorConstants.AT_GOAL_DEBOUNCE_TIME,
            DebounceType.RISING);
    private final Debouncer m_atHomeDebouncer = new Debouncer(ElevatorConstants.AT_HOME_DEBOUNCE_TIME,
            DebounceType.RISING);

    private final Mechanism2d m_mech = new Mechanism2d(ElevatorConstants.MECH_WIDTH, ElevatorConstants.MECH_HEIGHT);
    private final MechanismRoot2d m_elevatorRoot = m_mech.getRoot("ElevatorRoot", ElevatorConstants.MECH_WIDTH / 2,
            0.0);
    private final MechanismRoot2d m_goalRoot = m_mech.getRoot("GoalRoot", 0.0,
            ElevatorConstants.BASE_CARRIAGE_HEIGHT + State.HOME.heightInches);
    private final MechanismLigament2d m_elevator = m_elevatorRoot
            .append(new MechanismLigament2d("ElevatorTower", ElevatorConstants.BASE_CARRIAGE_HEIGHT, 90));
    private final MechanismLigament2d m_goal = m_goalRoot
            .append(new MechanismLigament2d("ElevatorGoal", ElevatorConstants.MECH_WIDTH, 0));
    private final Color8Bit redColor = new Color8Bit(255, 0, 0);
    private final Color8Bit greenColor = new Color8Bit(0, 255, 0);

    private Control currentControl = Control.POSITION;
    private double goalInches = State.HOME.heightInches;
    private boolean withinAtGoalDistanceToleranceDebouncedValue = false;
    private double manualControlVolts = 0.0;

    private Timer m_timer = new Timer();
    private boolean isHomed = false;
    private boolean reachedGoal = false;
    private final Alert m_elevatorNotHomedAlert = new Alert("ElevatorNotHomed",
            "Elevator is not homed. Movements are blocked.",
            Level.HIGH);
    private boolean atHomeDebounceValue = false;

    private double carriageHeightInches = 0.0;
    private double carriageVelocityInchesPerSec = 0.0;
    private double lastVelocityRps = 0.0;

    public static enum State {
        // All guesses
        HOME(0.0),
        FLOOR_INTAKE(7.5),
        LOADING_ZONE(12.5),
        STEP_L1(24.0),
        STEP_L2(48.0),
        STEP_L3(60.0),
        POLE_ABOVE(50.0),
        POLE_SCORE(48.0);

        public final double heightInches;

        State(double heightInches) {
            this.heightInches = heightInches;
        }
    }

    private enum Control {
        POSITION,
        MANUAL,
        HOMING;
    }

    public ElevatorSubsystem() {
        var cfg = new TalonFXConfiguration();
        cfg.Feedback.SensorToMechanismRatio = ElevatorConstants.GEAR_RATIO;
        cfg.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        cfg.CurrentLimits.StatorCurrentLimit = ElevatorConstants.STATOR_CURRENT_LIMIT;
        cfg.CurrentLimits.SupplyCurrentLimit = ElevatorConstants.SUPPLY_CURRENT_LIMIT;
        cfg.CurrentLimits.SupplyCurrentLowerLimit = ElevatorConstants.SUPPLY_CURRENT_LOWER_LIMIT;
        cfg.CurrentLimits.SupplyCurrentLowerTime = ElevatorConstants.SUPPLY_CURRENT_LOWER_TIME;
        cfg.CurrentLimits.StatorCurrentLimitEnable = true;
        cfg.CurrentLimits.SupplyCurrentLimitEnable = true;
        cfg.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
        cfg.SoftwareLimitSwitch.ForwardSoftLimitThreshold = carriagePositionToDrumRotation(
                ElevatorConstants.MAX_HEIGHT_INCHES);
        cfg.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
        cfg.SoftwareLimitSwitch.ReverseSoftLimitThreshold = 0.0;
        cfg.Slot0.kP = ElevatorConstants.KP;
        cfg.Slot0.kD = ElevatorConstants.KD;
        cfg.Slot0.kA = ElevatorConstants.KA;
        cfg.Slot0.kV = ElevatorConstants.KV;
        cfg.Slot0.kS = ElevatorConstants.KS;
        cfg.Slot0.kG = ElevatorConstants.KG;
        cfg.MotionMagic.MotionMagicCruiseVelocity = ElevatorConstants.MOTION_MAGIC_CRUISE_VELOCITY;
        cfg.MotionMagic.MotionMagicAcceleration = ElevatorConstants.MOTION_MAGIC_ACCELERATION;
        m_leader.getConfigurator().apply(cfg);

        m_follower.setControl(new Follower(m_leader.getDeviceID(), MotorAlignmentValue.Opposed));
        var cfgFollower = cfg.clone();
        cfgFollower.SoftwareLimitSwitch.ForwardSoftLimitEnable = false;
        cfgFollower.SoftwareLimitSwitch.ReverseSoftLimitEnable = false;
        m_follower.getConfigurator().apply(cfgFollower);

        m_goal.setLineWeight(2.0);

        Telemetry.log("ElevatorMech", m_mech);
    }

    /**
     * Convert drum rotation to carriage height in inches, assuming
     * SensorToMechanismRatio is set to GEAR_RATIO.
     * 
     * @param drumRotation the drum's rotation
     * @return the carriage's height in inches
     */
    private double drumRotationToCarriagePosition(double drumRotation) {
        return drumRotation * ElevatorConstants.PULLEY_CIRCUMFERENCE_INCHES
                * ElevatorConstants.STAGE_FACTOR;
    }

    /**
     * Convert carriage height inches to drum rotation, assuming
     * SensorToMechanismRatio is set to GEAR_RATIO.
     * 
     * @param carriagePosition the carriage's height in inches
     * @return the drum's rotation
     */
    private double carriagePositionToDrumRotation(double carriagePosition) {
        return carriagePosition / ElevatorConstants.STAGE_FACTOR / ElevatorConstants.PULLEY_CIRCUMFERENCE_INCHES;
    }

    private boolean withinAtGoalDistanceTolerance() {
        return Math.abs(carriageHeightInches - goalInches) <= ElevatorConstants.AT_GOAL_TOLERANCE_INCHES;
    }

    public boolean atGoal() {
        return withinAtGoalDistanceToleranceDebouncedValue
                && Math.abs(carriageVelocityInchesPerSec) <= ElevatorConstants.MAX_AT_GOAL_CARRIAGE_SPEED_INCH_PER_SEC;
    }

    public boolean atHome() {
        return Math.abs(carriageVelocityInchesPerSec) <= ElevatorConstants.MAX_AT_HOME_CARRIAGE_VELOCITY_INCH_PER_SEC;
    }

    public Command manualJogCommand(double volts) {
        return run(() -> {
            currentControl = Control.MANUAL;
            manualControlVolts = volts;
        }).finallyDo(() -> {
            currentControl = Control.POSITION;
            goalInches = carriageHeightInches;
            double stoppingDistance = carriageVelocityInchesPerSec * carriageVelocityInchesPerSec
                    / (2 * drumRotationToCarriagePosition(ElevatorConstants.MOTION_MAGIC_ACCELERATION));
            if (carriageVelocityInchesPerSec > 0) {
                goalInches += stoppingDistance;
            } else {
                goalInches -= stoppingDistance;
            }
            goalInches = Math.clamp(goalInches, ElevatorConstants.MIN_HEIGHT_INCHES,
                    ElevatorConstants.MAX_HEIGHT_INCHES);
        }).onlyIf(() -> isHomed).withName("Elevator manually jogging at " + volts + " volts");
    }

    public Command goToStateCommand(State state) {
        return runOnce(() -> {
            currentControl = Control.POSITION;
            goalInches = state.heightInches;
        }).andThen(new WaitUntilCommand(() -> reachedGoal)).withTimeout(ElevatorConstants.GO_TO_STATE_TIMEOUT_SEC)
                .onlyIf(() -> isHomed)
                .withName("Elevator going to " + state + " state");
    }

    public Command homeCommand() {
        return new SequentialCommandGroup(
                runOnce(() -> {
                    m_timer.restart();
                }),
                run(() -> {
                    currentControl = Control.HOMING;
                }).until(() -> atHomeDebounceValue && m_timer.get() > 0.25).andThen(() -> {
                    m_timer.stop();
                    goalInches = State.HOME.heightInches;
                    currentControl = Control.POSITION;
                }).finallyDo(() -> {
                    if (atHomeDebounceValue) {
                        isHomed = true;
                        m_leader.setPosition(0.0);
                    }
                })).withName("Elevator homing");
    }

    @Override
    public void periodic() {
        carriageHeightInches = drumRotationToCarriagePosition(m_leader.getPosition().getValueAsDouble());
        carriageVelocityInchesPerSec = drumRotationToCarriagePosition(m_leader.getVelocity().getValueAsDouble());

        withinAtGoalDistanceToleranceDebouncedValue = m_atGoalDebouncer.calculate(withinAtGoalDistanceTolerance());
        atHomeDebounceValue = m_atHomeDebouncer.calculate(atHome());

        switch (currentControl) {
            case POSITION:
                m_leader.setControl(m_motionMagicVoltage.withPosition(carriagePositionToDrumRotation(goalInches)));
                break;
            case MANUAL:
                m_leader.setControl(m_manualVoltageOut.withOutput(manualControlVolts));
                break;
            case HOMING:
                m_leader.setControl(m_homingVoltageOut.withOutput(ElevatorConstants.HOMING_VOLTAGE));
                break;
        }

        if (RobotState.isDisabled()) {
            goalInches = carriageHeightInches;
        }

        reachedGoal = atGoal();

        m_elevatorNotHomedAlert.set(!isHomed);

        m_goalRoot.setPosition(0.0, ElevatorConstants.BASE_CARRIAGE_HEIGHT + goalInches);
        m_elevator.setLength(ElevatorConstants.BASE_CARRIAGE_HEIGHT + carriageHeightInches);

        if (reachedGoal) {
            m_goal.setColor(greenColor);
        } else {
            m_goal.setColor(redColor);
        }

        Telemetry.log("Elevator/Carriage height (inches)", carriageHeightInches);
        Telemetry.log("Elevator/Carriage velocity (inchesPerSec)", carriageVelocityInchesPerSec);
        Telemetry.log("Elevator/reachedGoal", reachedGoal);
        Telemetry.log("Elevator/isHomed", isHomed);
        Telemetry.log("Elevator/Motor/Drum position (rotation)",
                m_leader.getPosition().getValueAsDouble());
        Telemetry.log("Elevator/Motor/Drum velocity (rps)",
                m_leader.getVelocity().getValueAsDouble());
        Telemetry.log("Elevator/Motor/Drum acceleration (rps^2)",
                m_leader.getAcceleration().getValueAsDouble());
        Telemetry.log("Elevator/Motor/StatorCurrent", m_leader.getStatorCurrent().getValueAsDouble());
        Telemetry.log("Elevator/Motor/SupplyCurrent", m_leader.getSupplyCurrent().getValueAsDouble());
    }

    @Override
    public void simulationPeriodic() {
        // 1. Set the supply voltage based on the simulated battery sag
        m_leaderSim.setSupplyVoltage(RobotController.getBatteryVoltage());
        m_followerSim.setSupplyVoltage(RobotController.getBatteryVoltage());

        // 2. Extract the motor voltage calculated by the leader TalonFX
        double motorVoltage = m_leaderSim.getMotorVoltage();

        // 3. Update the WPILib elevator physics model (assuming 20ms standard loop)
        m_elevatorSim.setInputVoltage(motorVoltage);
        m_elevatorSim.update(0.020);

        // 4. Convert mechanism metrics back to motor rotor expectations (before gear
        // ratio)
        // Position: meters -> rotations
        double rotorRotations = carriagePositionToDrumRotation(Units.metersToInches(m_elevatorSim.getPosition()))
                * ElevatorConstants.GEAR_RATIO;

        // Velocity: m/s -> RPS
        double rotorRps = carriagePositionToDrumRotation(
                Units.metersToInches(m_elevatorSim.getVelocity())) *
                ElevatorConstants.GEAR_RATIO;

        // 5. Update device simulation models with new physical positions
        m_leaderSim.setRawRotorPosition(rotorRotations);
        m_leaderSim.setRotorVelocity(rotorRps);
        m_leaderSim.setRotorAcceleration((rotorRps - lastVelocityRps) / 0.020);

        // Follower is opposed, so its rotor spins the other way
        m_followerSim.setRawRotorPosition(-rotorRotations);
        m_followerSim.setRotorVelocity(-rotorRps);
        m_followerSim.setRotorAcceleration((lastVelocityRps - rotorRps) / 0.020);

        // Update last velocity
        lastVelocityRps = rotorRps;
    }
}
