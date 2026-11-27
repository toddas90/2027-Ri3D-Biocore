package frc.robot.subsystems.Shooter;

import org.littletonrobotics.junction.Logger;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import frc.robot.Constants.ShooterConstants;

public class FixedShooter extends SubsystemBase {
    private final FixedShooterIO io;
    private final FixedShooterIOInputsAutoLogged inputs = new FixedShooterIOInputsAutoLogged();
    
    // Fixed hood angle for simplified shooter
    private static final double FIXED_HOOD_ANGLE = ShooterConstants.kHoodAngle; // degrees
    private static final double MAX_VOLTAGE = 12.0;

    private static final InterpolatingDoubleTreeMap DISTANCE_TO_RPM = new InterpolatingDoubleTreeMap();

    static {
        // Placeholder distance (meters) to flywheel RPM values; replace with measured shot data.
        DISTANCE_TO_RPM.put(1.0, 2500.0);
        DISTANCE_TO_RPM.put(2.0, 3000.0);
        DISTANCE_TO_RPM.put(3.0, 3500.0);
        DISTANCE_TO_RPM.put(4.0, 4000.0);
        DISTANCE_TO_RPM.put(5.0, 4500.0);
    }
    
    public FixedShooter(FixedShooterIO io) {
        this.io = io;
    }
    
    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("FixedShooter", inputs);
        
        // Log data
        Logger.recordOutput("FixedShooter/LeftFlywheelRPM", inputs.leftFlywheelVelocityRPM);
        Logger.recordOutput("FixedShooter/RightFlywheelRPM", inputs.rightFlywheelVelocityRPM);
        Logger.recordOutput("FixedShooter/LeftTargetRPM", inputs.leftFlywheelTargetRPM);
        Logger.recordOutput("FixedShooter/RightTargetRPM", inputs.rightFlywheelTargetRPM);
        Logger.recordOutput("FixedShooter/FixedHoodAngle", FIXED_HOOD_ANGLE);
    }

    /**
     * Calculate robot rotation and flywheel speed using distance interpolation, without motion compensation.
     */
    public static FixedAimingParameters calculateAiming(Pose2d robotPose, Translation2d targetPosition) {
        double distance = robotPose.getTranslation().getDistance(targetPosition);
        Translation2d toTarget = targetPosition.minus(robotPose.getTranslation());
        double targetHeading = Math.atan2(toTarget.getY(), toTarget.getX());

        // Distances outside the table use the nearest endpoint.
        double flywheelRPM = MathUtil.clamp(
            DISTANCE_TO_RPM.get(distance), 0, ShooterConstants.kMaxFlywheelRPM);

        Logger.recordOutput("FixedShooterAiming/Distance", distance);
        Logger.recordOutput("FixedShooterAiming/TargetHeading", Math.toDegrees(targetHeading));
        Logger.recordOutput("FixedShooterAiming/CurrentHeading", robotPose.getRotation().getDegrees());
        Logger.recordOutput("FixedShooterAiming/FlywheelRPM", flywheelRPM);
        Logger.recordOutput("FixedShooterAiming/HoodAngle", FIXED_HOOD_ANGLE);

        return new FixedAimingParameters(
            new Rotation2d(targetHeading), flywheelRPM, distance, FIXED_HOOD_ANGLE);
    }

    /**
     * Get target position based on alliance
     */
    public static Translation2d getTargetPosition() {
        var alliance = DriverStation.getAlliance();
        boolean isBlue = alliance.isPresent() && alliance.get() == Alliance.Blue;
        return isBlue ? ShooterConstants.BLUE_HUB_POSITION : ShooterConstants.RED_HUB_POSITION;
    }

    public static record FixedAimingParameters(
        Rotation2d targetHeading,
        double flywheelRPM,
        double distanceMeters,
        double hoodAngleDegrees
    ) {}
    
    /**
     * Set both flywheels to the same velocity
     * @param rpm Target velocity in RPM
     */
    public void setFlywheelVelocity(double rpm) {
        double clampedRPM = MathUtil.clamp(rpm, 0, ShooterConstants.kMaxFlywheelRPM);
        io.setLeftFlywheelVelocity(clampedRPM);
        io.setRightFlywheelVelocity(clampedRPM);
    }
    
    /**
     * Set flywheel velocities independently (for spin control)
     * @param leftRPM Left flywheel target RPM
     * @param rightRPM Right flywheel target RPM
     */
    public void setFlywheelVelocities(double leftRPM, double rightRPM) {
        io.setLeftFlywheelVelocity(MathUtil.clamp(leftRPM, 0, ShooterConstants.kMaxFlywheelRPM));
        io.setRightFlywheelVelocity(MathUtil.clamp(rightRPM, 0, ShooterConstants.kMaxFlywheelRPM));
    }
    
    /**
     * Set both flywheels to the same voltage
     * @param voltage Voltage to apply (-12 to 12)
     */
    public void setFlywheelVoltage(double voltage) {
        double clampedVoltage = MathUtil.clamp(voltage, -MAX_VOLTAGE, MAX_VOLTAGE);
        io.setLeftFlywheelVoltage(clampedVoltage);
        io.setRightFlywheelVoltage(clampedVoltage);
    }
    
    /**
     * Check if flywheels are at target speed
     * @param toleranceRPM Acceptable tolerance
     * @return True if both flywheels are within tolerance
     */
    public boolean areFlywheelsAtSpeed(double toleranceRPM) {
        boolean leftAtSpeed = Math.abs(inputs.leftFlywheelVelocityRPM - inputs.leftFlywheelTargetRPM) < toleranceRPM;
        boolean rightAtSpeed = Math.abs(inputs.rightFlywheelVelocityRPM - inputs.rightFlywheelTargetRPM) < toleranceRPM;
        return leftAtSpeed && rightAtSpeed;
    }
    
    /**
     * Get the fixed hood angle
     * @return Hood angle in degrees
     */
    public double getHoodAngle() {
        return FIXED_HOOD_ANGLE;
    }
    
    /**
     * Stop all motors
     */
    public void stop() {
        io.stop();
    }
}