package frc.robot.commands;

import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveRequest.ForwardPerspectiveValue;

import org.wpilib.math.controller.PIDController;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.command2.Command;
import frc.robot.ConeClashField;
import frc.robot.constants.FieldConstants;
import frc.robot.subsystems.DrivetrainSubsystem;

public final class AlignCommands {
    private static final PIDController xController = new PIDController(3.0, 0.0, 0.0);
    private static final PIDController yController = new PIDController(3.0, 0.0, 0.0);
    private static final ProfiledPIDController thetaController = new ProfiledPIDController(6.0, 0.0, 0.0,
            new TrapezoidProfile.Constraints(4.7124, 10));

    private AlignCommands() {
    }

    public static Command alignToGoalCommand(DrivetrainSubsystem drivetrain) {
        var request = new SwerveRequest.FieldCentric().withForwardPerspective(ForwardPerspectiveValue.BlueAlliance);
        return drivetrain.applyRequest(() -> {
            var pose = drivetrain.getState().Pose;
            var goal = ConeClashField.AllianceFlip.forAlliance(FieldConstants.GOAL_CENTER_POSE);
            double vx = xController.calculate(pose.getX(), goal.getX());
            double vy = yController.calculate(pose.getY(), goal.getY());
            double omega = thetaController.calculate(pose.getRotation().getRadians(),
                    goal.getRotation().getRadians());
            return request.withVelocityX(vx).withVelocityY(vy).withRotationalRate(omega);
        });
    }
}
