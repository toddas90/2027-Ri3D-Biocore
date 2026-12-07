package frc.robot.subsystems.Intake;

import frc.robot.Constants.IntakeConstants;
import org.littletonrobotics.junction.Logger;

public class Intake {
    public enum State {
        STOPPED,
        STOWED,
        INTAKING,
        EJECTING
    }

    private final IntakeIO io;
    private final IntakeIOInputsAutoLogged inputs = new IntakeIOInputsAutoLogged();

    private State state = State.STOPPED;

    public enum ArmPosition {
        IN(IntakeConstants.kInPosition),
        OUT(IntakeConstants.kOutPosition); // probably a different degree, need to test
        
        public final double angleDegrees;
        
        ArmPosition(double angleDegrees) {
            this.angleDegrees = angleDegrees;
        }
    }

    public Intake(IntakeIO io) {
        this.io = io;

        // Start with brake mode enabled for safety
        io.setBrakeMode(true);
    }

    public void setState(State newState) {
        this.state = newState;
    }

    public State getState() {
        return state;
    }

    public void readInputs() {
        io.updateInputs(inputs);
        Logger.processInputs("Intake", inputs);

        // Log additional data
        Logger.recordOutput("Intake/ArmPositionDegrees", inputs.armPositionDegrees);
        Logger.recordOutput("Intake/ArmSetpointDegrees", inputs.armSetPointDegrees);
        Logger.recordOutput("Intake/ArmCurrentAmps", inputs.armAppliedCurrentAmps);
        Logger.recordOutput("Intake/ArmAppliedVolts", inputs.armAppliedVolts);
        Logger.recordOutput("Intake/RollerCurrentAmps", inputs.rollerAppliedCurrentAmps);
        Logger.recordOutput("Intake/RollerAppliedVolts", inputs.rollerAppliedVolts);
    }

    public void applyOutputs() {
        switch (state) {
            case STOPPED -> io.stop();
            case STOWED -> {
                io.setArmPosition(ArmPosition.IN.angleDegrees);
                io.setRollerVoltage(0.0);
            }
            case INTAKING -> {
                io.setArmPosition(ArmPosition.OUT.angleDegrees);
                io.setRollerVoltage(IntakeConstants.kIntakeVoltage);
            }
            case EJECTING -> {
                io.setArmPosition(ArmPosition.OUT.angleDegrees);
                io.setRollerVoltage(IntakeConstants.kEjectVoltage);
            }
        }
        Logger.recordOutput("Intake/State", state.name());
    }

    public boolean isRollerRunning() {
        return inputs.rollerAppliedCurrentAmps > 0.1;
    }

    public boolean hasGamePiece() {
        return inputs.rollerAppliedCurrentAmps > IntakeConstants.kRollerStallCurrent;
    }

    /**
     * Get current arm angle
     * @return Arm angle in degrees
     */
    public double getArmAngle() {
        return inputs.armPositionDegrees;
    }

    /**
     * Check if arm is at target position
     * @param position Target position
     */
    public boolean isArmAtPosition(ArmPosition position) {
        return Math.abs(inputs.armPositionDegrees - position.angleDegrees) < 
               IntakeConstants.kArmPositionTolerance;
    }

    /**
     * Reset encoders to zero (use with caution)
     */
    public void resetEncoders() {
        io.resetEncoders();
    }

    /**
     * Set whether brake mode is enabled
     * @param enabled True to enable brake mode
     */
    public void setBrakeMode(boolean enabled) {
        io.setBrakeMode(enabled);
    }
}
