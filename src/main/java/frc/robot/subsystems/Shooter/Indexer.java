package frc.robot.subsystems.Shooter;

import frc.robot.Constants.DriveConstants;
import org.littletonrobotics.junction.Logger;

public class Indexer {
    public enum State {
        IDLE,
        FEEDING,
        REVERSING
    }

    private final IndexerIO io;
    private final IndexerIOInputsAutoLogged inputs = new IndexerIOInputsAutoLogged();

    private static final double MAX_VOLTAGE = DriveConstants.kMaxVoltage;

    private State state = State.IDLE;

    public Indexer(IndexerIO io) {
        this.io = io;
    }

    public void setState(State newState) {
        this.state = newState;
    }

    public State getState() {
        return state;
    }

    public void readInputs() {
        io.updateInputs(inputs);
        Logger.processInputs("Shooter/Indexer", inputs);
        
        // Log data
        Logger.recordOutput("Shooter/Indexer/AppliedVoltage", inputs.indexerVoltage);
        Logger.recordOutput("Shooter/Indexer/Current", inputs.indexerCurrent);
    }

    public void applyOutputs() {
        switch (state) {
            case IDLE -> io.stop();
            case FEEDING -> io.setVoltage(MAX_VOLTAGE);
            case REVERSING -> io.setVoltage(-MAX_VOLTAGE);
        }
        Logger.recordOutput("Shooter/Indexer/State", state.name());
    }

    public boolean isRunning() {
        return inputs.indexerCurrent > 0.1;
    }
}
