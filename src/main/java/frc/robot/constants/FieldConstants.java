package frc.robot.constants;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

public class FieldConstants {
    public static final Translation2d GOAL_CENTER = new Translation2d(4.6, 4.0);
    public static final Pose2d GOAL_CENTER_POSE = new Pose2d(new Translation2d(4.6, 4.0), new Rotation2d(0.0));
}
