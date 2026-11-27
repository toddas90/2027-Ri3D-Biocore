package frc.robot.subsystems.Shooter;

import static org.junit.jupiter.api.Assertions.assertEquals;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import org.junit.jupiter.api.Test;

class FixedShooterAimingTest {
    @Test
    void interpolatesFlywheelRPMBetweenDistances() {
        var params = FixedShooter.calculateAiming(
            new Pose2d(), new Translation2d(2.5, 0.0));

        assertEquals(3250.0, params.flywheelRPM(), 1e-9);
    }

    @Test
    void usesNearestEndpointOutsideTable() {
        var nearParams = FixedShooter.calculateAiming(
            new Pose2d(), new Translation2d(0.5, 0.0));
        var farParams = FixedShooter.calculateAiming(
            new Pose2d(), new Translation2d(10.0, 0.0));

        assertEquals(2500.0, nearParams.flywheelRPM(), 1e-9);
        assertEquals(4500.0, farParams.flywheelRPM(), 1e-9);
    }

    @Test
    void usesRobotToTargetDistanceForLookupAndHeading() {
        var params = FixedShooter.calculateAiming(
            new Pose2d(1.0, 2.0, Rotation2d.fromDegrees(30.0)),
            new Translation2d(1.0, 5.0));

        assertEquals(3500.0, params.flywheelRPM(), 1e-9);
        assertEquals(3.0, params.distanceMeters(), 1e-9);
        assertEquals(90.0, params.targetHeading().getDegrees(), 1e-9);
    }
}
