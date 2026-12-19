// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.RotationsPerSecond;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.pathplanner.lib.auto.AutoBuilder;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.util.Units;
import org.wpilib.driverstation.GenericHID.RumbleType;
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.CommandNiDsPS5Controller;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.command2.button.RobotModeTriggers;
import org.wpilib.command2.button.Trigger;
import org.wpilib.command2.sysid.SysIdRoutine.Direction;
import frc.robot.commands.AimCommands;
import frc.robot.commands.AlignCommands;
import frc.robot.constants.ControllerConstants;
import frc.robot.constants.subsystems.DrivetrainTunerConstants;
import frc.robot.constants.subsystems.ElevatorConstants;
import frc.robot.constants.subsystems.FlywheelConstants;
import frc.robot.constants.subsystems.IntakeConstants;
import frc.robot.constants.subsystems.VisionConstants;
import frc.robot.subsystems.DrivetrainSubsystem;
import frc.robot.subsystems.ElevatorSubsystem;
import frc.robot.subsystems.FlywheelSubsystem;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.vision.LimelightCamera;
import frc.robot.subsystems.vision.Vision;

public class RobotContainer {
    // Drivetrain
    private double MaxSpeed = DrivetrainTunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
    private double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond);

    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1)
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage);
    private final SwerveRequest.RobotCentric aim = new SwerveRequest.RobotCentric().withDeadband(0.0)
            .withRotationalDeadband(0.0).withDriveRequestType(DriveRequestType.OpenLoopVoltage);

    private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
    private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();

    // // Auto
    private final Selectable<Command> autoChooser;

    // // Subsystems
    private final IntakeSubsystem intake = new IntakeSubsystem();
    private final FlywheelSubsystem flywheel = new FlywheelSubsystem();
    private final ElevatorSubsystem elevator = new ElevatorSubsystem();
    public final DrivetrainSubsystem drivetrain = DrivetrainTunerConstants.createDrivetrain();
    private final Vision vision = new Vision(
            drivetrain::addVisionMeasurement,
            () -> Math.abs(Units.radiansToRotations(drivetrain.getState().Velocity.omega)),
            new LimelightCamera(VisionConstants.CAMERA_2_NAME,
                    VisionConstants.CAM_2_OFFSET,
                    () -> drivetrain.getState().Pose.getRotation().getDegrees(),
                    VisionConstants.CAM_2_TRUST_FACTOR));

    // // Telemetry
    private final SwerveTelemetry logger = new SwerveTelemetry(MaxSpeed);

    // // Controllers
    private final CommandXboxController driverController = new CommandXboxController(0);
    private final CommandNiDsPS5Controller operatorController = new CommandNiDsPS5Controller(1);

    public RobotContainer() {
        // Configure the trigger bindings
        configureBindings();

        // Configure the default commands
        configureDefaultCommands();

        autoChooser = AutoBuilder.buildAutoChooser();
        Tunables.publish("AutoChooser", autoChooser);

        if (Robot.isSimulation()) {
            Tunables.publish("Vision/Sim: Kidnap estimate", Commands.runOnce(() -> {
                drivetrain
                        .resetPose(drivetrain.getSimTruePose()
                                .transformBy(new Transform2d(1.0, 0.5,
                                        Rotation2d.fromDegrees(15))));
            }).ignoringDisable(true));
        }
    }

    private void configureDefaultCommands() {
        intake.setDefaultCommand(intake.run(() -> {
            if (intake.hasGamePiece()) {
                intake.runAtVolts(IntakeConstants.HOLD_VOLTS);
            } else {
                intake.stop();
            }
        }));

        drivetrain.setDefaultCommand(drivetrain.applyRequest(
                () -> drive.withVelocityX(
                        -driverController.getLeftY() * MaxSpeed)
                        .withVelocityY(-driverController.getLeftX() * MaxSpeed)
                        .withRotationalRate(-driverController.getRightX() * MaxAngularRate)));
    }

    private void configureBindings() {
        /* Vision and auto aim */

        // Face the bot toward the AprilTag (limelight camera)
        driverController.rightTrigger().whileTrue(drivetrain.applyRequest(() -> {
            if (!LimelightHelpers.getTV(VisionConstants.CAMERA_2_NAME)) {
                // If no tag is in view, don't move the bot
                return aim.withVelocityX(0.0)
                        .withVelocityY(0.0)
                        .withRotationalRate(0.0);
            }
            double rot = Math.clamp(LimelightHelpers.getTX(VisionConstants.CAMERA_2_NAME) * -0.05,
                    -MaxAngularRate,
                    MaxAngularRate);
            return aim.withVelocityX(0.0).withVelocityY(0.0).withRotationalRate(rot);
        }));

        // driverController.rightTrigger().whileTrue(
        // AimCommands.aimAtGoalCommand(drivetrain, () -> -driverController.getLeftY() *
        // MaxSpeed,
        // () -> -driverController.getLeftX() * MaxSpeed));

        // driverController.rightTrigger().whileTrue(AlignCommands.alignToGoalCommand(drivetrain));

        /* Swerve drivetrain */

        // Idle while the robot is disabled. This ensures the configured
        // neutral mode is applied to the drive motors while disabled.
        final var idle = new SwerveRequest.Idle();
        RobotModeTriggers.disabled().whileTrue(
                drivetrain.applyRequest(() -> idle).ignoringDisable(true));

        driverController.a().whileTrue(drivetrain.applyRequest(() -> brake));
        driverController.b().whileTrue(drivetrain.applyRequest(() -> point
                .withModuleDirection(new Rotation2d(-driverController.getLeftY(),
                        -driverController.getLeftX()))));

        // Run SysId routines when holding back/start and X/Y.
        // Note that each routine should be run exactly once in a single log.
        driverController.view().and(driverController.y())
                .whileTrue(drivetrain.sysIdDynamic(Direction.FORWARD));
        driverController.view().and(driverController.x())
                .whileTrue(drivetrain.sysIdDynamic(Direction.REVERSE));
        driverController.menu().and(driverController.y())
                .whileTrue(drivetrain.sysIdQuasistatic(Direction.FORWARD));
        driverController.menu().and(driverController.x())
                .whileTrue(drivetrain.sysIdQuasistatic(Direction.REVERSE));

        // Reset the field-centric heading on the right joystick press.
        driverController.rightStick().onTrue(drivetrain.runOnce(drivetrain::seedFieldCentric));

        // Register the swerve telemetry
        drivetrain.registerTelemetry(logger::telemeterize);

        /* Intake */

        // Low-priority trigger must exclude the high-priority trigger
        Trigger hasGamePiece = new Trigger(intake::hasGamePiece);
        Trigger manualEjectButton = driverController.rightBumper();
        Trigger manualIntakeButton = driverController.leftBumper().and(manualEjectButton.negate());
        Trigger smartIntakeRequest = driverController
                .leftTrigger()
                .and(manualIntakeButton.negate())
                .and(manualEjectButton.negate())
                .and(hasGamePiece.negate());

        // Smart intake
        smartIntakeRequest.whileTrue(intake.runAtVoltsCommand(IntakeConstants.INTAKE_VOLTS));

        // Manual intake
        manualIntakeButton.whileTrue(intake.runAtVoltsCommand(IntakeConstants.INTAKE_VOLTS));

        // Manual eject
        manualEjectButton.whileTrue(intake.runAtVoltsCommand(IntakeConstants.EJECT_VOLTS));

        // Controller rumble
        hasGamePiece.onTrue(rumblePulse());

        /* Elevator */

        operatorController.getHID().povUp().onTrue(elevator.goToStateCommand(ElevatorSubsystem.State.STEP_L3));
        operatorController.getHID().povDown().onTrue(elevator.goToStateCommand(ElevatorSubsystem.State.HOME));

        operatorController.L1().onTrue(elevator.homeCommand());

        // Manual jogs
        operatorController.square().and(driverController.menu().negate()).and(driverController.view().negate())
                .whileTrue(elevator.manualJogCommand(-ElevatorConstants.MANUAL_JOG_VOLTS));
        operatorController.triangle().and(driverController.menu().negate())
                .and(driverController.view().negate())
                .whileTrue(elevator.manualJogCommand(ElevatorConstants.MANUAL_JOG_VOLTS));

        // /* Flywheel */
        operatorController.R1().whileTrue(flywheel.runAtVoltsCommand(FlywheelConstants.TEST_VOLTS));
        operatorController.R2().whileTrue(flywheel.runAtRpsCommand(FlywheelConstants.TEST_TARGET_RPS));
    }

    private void setDriverControllerRumble(double intensity) {
        driverController.getHID().setRumble(RumbleType.LEFT_RUMBLE, intensity);
        driverController.getHID().setRumble(RumbleType.RIGHT_RUMBLE, intensity);
    }

    private Command rumblePulse() {
        return Commands.startEnd(
                () -> setDriverControllerRumble(ControllerConstants.RUMBLE_INTENSITY),
                () -> setDriverControllerRumble(0.0))
                .withTimeout(ControllerConstants.RUMBLE_DURATION_SECONDS)
                .withName("Driver rumble pulse");
    }

    public void stopDriverControllerRumble() {
        setDriverControllerRumble(0.0);
    }

    public void simulationPeriodic() {
        vision.updateSimulation(drivetrain.getSimTruePose());
    }

    public Command getAutonomousCommand() {
        return autoChooser.getSelected();
    }
}
