package frc.robot.subsystems.Climb;

import frc.robot.Constants.ClimbConstants;
import org.littletonrobotics.junction.Logger;

public class Climb {
    public enum LiftState {
        STOPPED,
        STOWED_SMART,
        BAR_INSERT,
        EXTENDED
    }

    public enum PivotState {
        IDLE,
        MANUAL_DOWN,
        MANUAL_UP,
        HOLD_NORMAL,
        HOLD_FLIPPED
    }

    private static final double MANUAL_PIVOT_VOLTS = 4.0;

    private final ClimbIO io;
    private final ClimbIOInputsAutoLogged inputs = new ClimbIOInputsAutoLogged();

    private LiftState liftState = LiftState.STOPPED;
    private PivotState pivotState = PivotState.IDLE;
    private HookPosition hookPosition = HookPosition.STOWED;
    private boolean brakeMode = true;
    
    // Preset positions
    public enum LiftPosition {
        STOWED(ClimbConstants.kLiftMinHeight),
        BAR_INSERT(ClimbConstants.kLiftBarInsertHeight),
        EXTENDED(ClimbConstants.kLiftMaxHeight);
        
        public final double heightMeters;
        
        LiftPosition(double heightMeters) {
            this.heightMeters = heightMeters;
        }
    }
    
    public enum PivotPosition {
        NORMAL(ClimbConstants.kPivotMinAngle),
        FLIPPED(ClimbConstants.kPivotMaxAngle);
        
        public final double angleDegrees;
        
        PivotPosition(double angleDegrees) {
            this.angleDegrees = angleDegrees;
        }
    }
    
    public enum HookPosition {
        STOWED(ClimbConstants.kServoStowedPosition),
        DEPLOYED(ClimbConstants.kServoDeployedPosition);
        
        public final double servoPosition;
        
        HookPosition(double servoPosition) {
            this.servoPosition = servoPosition;
        }
    }
    
    public Climb(ClimbIO io) {
        this.io = io;
        
        // Start with brake mode enabled for safety
        io.setBrakeMode(true);
    }

    public void setLiftState(LiftState newState) {
        this.liftState = newState;
    }

    public LiftState getLiftState() {
        return liftState;
    }

    public void setPivotState(PivotState newState) {
        this.pivotState = newState;
    }

    public PivotState getPivotState() {
        return pivotState;
    }

    public void setHookPosition(HookPosition position) {
        this.hookPosition = position;
    }

    public HookPosition getHookState() {
        return hookPosition;
    }

    public void emergencyStop() {
        this.liftState = LiftState.STOPPED;
        this.pivotState = PivotState.IDLE;
        setBrakeMode(true);
        io.stop();
    }

    public void readInputs() {
        io.updateInputs(inputs);
        Logger.processInputs("Climb", inputs);
        
        // Log additional data
        Logger.recordOutput("Climb/LiftPositionMeters", inputs.liftPositionMeters);
        Logger.recordOutput("Climb/LiftSetpointMeters", inputs.liftSetpointMeters);
        Logger.recordOutput("Climb/LiftVelocityMPS", inputs.liftVelocityMetersPerSec);
        Logger.recordOutput("Climb/PivotPositionDegrees", inputs.pivotPositionDegrees);
        Logger.recordOutput("Climb/PivotVelocityDPS", inputs.pivotVelocityDegreesPerSec);
        Logger.recordOutput("Climb/LiftCurrent", inputs.liftCurrentAmps);
        Logger.recordOutput("Climb/PivotCurrent", inputs.pivotCurrentAmps);
    }

    public void applyOutputs() {
        switch (liftState) {
            case STOPPED -> io.setLiftVoltage(0.0);
            case STOWED_SMART -> {
                boolean aboveStowed =
                    inputs.liftPositionMeters
                        > LiftPosition.STOWED.heightMeters + ClimbConstants.kLiftPositionTolerance;
                if (aboveStowed && !isHooked()) {
                    io.setLiftVoltage(ClimbConstants.kLiftFreeDescentVoltage);
                } else {
                    io.setLiftPosition(LiftPosition.STOWED.heightMeters);
                }
            }
            case BAR_INSERT -> io.setLiftPosition(LiftPosition.BAR_INSERT.heightMeters);
            case EXTENDED -> io.setLiftPosition(LiftPosition.EXTENDED.heightMeters);
        }

        switch (pivotState) {
            case IDLE -> io.setPivotVoltage(0.0);
            case MANUAL_DOWN -> io.setPivotVoltage(MANUAL_PIVOT_VOLTS);
            case MANUAL_UP -> io.setPivotVoltage(-MANUAL_PIVOT_VOLTS);
            case HOLD_NORMAL -> io.setPivotAngle(PivotPosition.NORMAL.angleDegrees);
            case HOLD_FLIPPED -> io.setPivotAngle(PivotPosition.FLIPPED.angleDegrees);
        }

        io.setServoPosition(hookPosition.servoPosition);

        Logger.recordOutput("Climb/LiftState", liftState.name());
        Logger.recordOutput("Climb/PivotState", pivotState.name());
        Logger.recordOutput("Climb/HookState", hookPosition.name());
        Logger.recordOutput("Climb/IsHooked", isHooked());
        Logger.recordOutput("Climb/SafeToOperate", isSafeToOperate());
    }
    
    /**
     * Check if the lift is under load (robot is hanging)
     * @return true if lift current indicates robot weight
     */
    public boolean isHooked() {
        // When lifting the robot, current will be significantly higher
        return inputs.liftCurrentAmps > ClimbConstants.kLiftHookedCurrentThreshold;
    }
    
    /**
     * Get current lift height
     * @return Height in meters
     */
    public double getLiftHeight() {
        return inputs.liftPositionMeters;
    }
    
    /**
     * Check if lift is at target position
     * @param position Target position
     * @return True if within tolerance
     */
    public boolean isLiftAtPosition(LiftPosition position) {
        return Math.abs(inputs.liftPositionMeters - position.heightMeters) < 
               ClimbConstants.kLiftPositionTolerance;
    }
    
    /**
     * Get current pivot angle
     * @return Angle in degrees
     */
    public double getPivotAngle() {
        return inputs.pivotPositionDegrees;
    }
    
    /**
     * Check if pivot is at target position
     * @param position Target position
     * @return True if within tolerance
     */
    public boolean isPivotAtPosition(PivotPosition position) {
        return Math.abs(inputs.pivotPositionDegrees - position.angleDegrees) < 
               ClimbConstants.kPivotPositionTolerance;
    }
    
    /**
     * Get current hook position
     * @return Servo position (0.0 to 1.0)
     */
    public double getHookPosition() {
        return inputs.servoPosition;
    }
    
    /**
     * Check if hook is deployed
     * @return True if hook is commanded or measured as deployed
     */
    public boolean isHookDeployed() {
        return hookPosition == HookPosition.DEPLOYED;
    }
    
    /**
     * Reset encoders to zero (use with caution)
     */
    public void resetEncoders() {
        io.resetEncoders();
    }
    
    public void setBrakeMode(boolean enabled) {
        if (this.brakeMode != enabled) {
            this.brakeMode = enabled;
            io.setBrakeMode(enabled);
        }
    }
    
    /**
     * Check if climb is safe to operate
     * @return True if temperatures and currents are within limits
     */
    public boolean isSafeToOperate() {
        boolean liftSafe = inputs.liftTempCelsius < ClimbConstants.kMaxMotorTemp &&
                           inputs.liftCurrentAmps < ClimbConstants.kLiftCurrentLimit;
        boolean pivotSafe = inputs.pivotTempCelsius < ClimbConstants.kMaxMotorTemp &&
                            inputs.pivotCurrentAmps < ClimbConstants.kPivotCurrentLimit;
        return liftSafe && pivotSafe;
    }
}
