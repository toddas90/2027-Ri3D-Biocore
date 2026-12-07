package frc.robot.subsystems;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.Climb.Climb;
import frc.robot.subsystems.Drive.Drive;
import frc.robot.subsystems.Drive.Drive.DriveState;
import frc.robot.subsystems.Intake.Intake;
import frc.robot.subsystems.Shooter.FixedShooter;
import frc.robot.subsystems.Shooter.FixedShooter.FixedAimingParameters;
import frc.robot.subsystems.Shooter.Indexer;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

public class Superstructure extends SubsystemBase {
    public enum WantedState {
        IDLE,
        INTAKING,
        EJECTING,
        MANUAL_SPINUP,
        MANUAL_SHOOT,
        AUTO_AIM_SPINUP,
        AUTO_AIM_SHOOT,
        MANUAL_FEED,
        CLIMB_EXTEND,
        CLIMB_BAR_INSERT,
        CLIMB_STOW,
        CLIMB_STOP
    }

    public enum CurrentState {
        IDLE,
        INTAKING,
        EJECTING,
        MANUAL_SPINNING_UP,
        MANUAL_SHOOTING,
        AUTO_AIM_SPINNING_UP,
        AUTO_AIM_SHOOTING,
        MANUAL_FEEDING,
        CLIMB_EXTENDING,
        CLIMB_BAR_INSERT,
        CLIMB_STOWING,
        CLIMB_EMERGENCY_STOPPED
    }

    private final Drive drive;
    private final FixedShooter fixedShooter;
    private final Indexer indexer;
    private final Climb climb;
    private final Intake intake;

    private Supplier<Translation2d> aimTargetSupplier = FixedShooter::getTargetPosition;

    private WantedState wantedState = WantedState.IDLE;
    private CurrentState currentState = CurrentState.IDLE;
    private CurrentState previousState = CurrentState.IDLE;

    private Climb.PivotState wantedClimbPivotState = Climb.PivotState.IDLE;
    private Climb.HookPosition wantedClimbHookPosition = Climb.HookPosition.STOWED;

    private final Timer stateTimer = new Timer();

    public Superstructure(
            Drive drive,
            FixedShooter fixedShooter,
            Indexer indexer,
            Climb climb,
            Intake intake) {
        this.drive = drive;
        this.fixedShooter = fixedShooter;
        this.indexer = indexer;
        this.climb = climb;
        this.intake = intake;
        this.stateTimer.start();
    }

    @Override
    public void periodic() {
        fixedShooter.readInputs();
        indexer.readInputs();
        climb.readInputs();
        intake.readInputs();

        CurrentState nextState = handleStateTransitions();
        if (nextState != currentState) {
            previousState = currentState;
            currentState = nextState;
            stateTimer.restart();
        }

        applyStates();

        fixedShooter.applyOutputs();
        indexer.applyOutputs();
        climb.applyOutputs();
        intake.applyOutputs();

        Logger.recordOutput("Superstructure/WantedState", wantedState.name());
        Logger.recordOutput("Superstructure/CurrentState", currentState.name());
        Logger.recordOutput("Superstructure/PreviousState", previousState.name());
        Logger.recordOutput("Superstructure/StateTimeSeconds", stateTimer.get());
    }

    private CurrentState handleStateTransitions() {
        if (isClimbWantedState(wantedState)
                && wantedState != WantedState.CLIMB_STOP
                && !climb.isSafeToOperate()) {
            return CurrentState.CLIMB_EMERGENCY_STOPPED;
        }

        return switch (wantedState) {
            case IDLE -> CurrentState.IDLE;
            case INTAKING -> CurrentState.INTAKING;
            case EJECTING -> CurrentState.EJECTING;
            case MANUAL_SPINUP -> CurrentState.MANUAL_SPINNING_UP;
            case MANUAL_SHOOT -> CurrentState.MANUAL_SHOOTING;
            case AUTO_AIM_SPINUP -> CurrentState.AUTO_AIM_SPINNING_UP;
            case AUTO_AIM_SHOOT -> {
                // Stay in AUTO_AIM_SHOOTING once entered so flywheel dip during launch doesn't stutter the indexer
                if (currentState == CurrentState.AUTO_AIM_SHOOTING
                        || (drive.isAimed() && fixedShooter.isReadyToShoot())) {
                    yield CurrentState.AUTO_AIM_SHOOTING;
                }
                yield CurrentState.AUTO_AIM_SPINNING_UP;
            }
            case MANUAL_FEED -> CurrentState.MANUAL_FEEDING;
            case CLIMB_EXTEND -> CurrentState.CLIMB_EXTENDING;
            case CLIMB_BAR_INSERT -> CurrentState.CLIMB_BAR_INSERT;
            case CLIMB_STOW -> CurrentState.CLIMB_STOWING;
            case CLIMB_STOP -> CurrentState.CLIMB_EMERGENCY_STOPPED;
        };
    }

    private void applyStates() {
        FixedShooter.State shooterState = FixedShooter.State.IDLE;
        Indexer.State indexerState = Indexer.State.IDLE;
        Intake.State intakeState = Intake.State.STOWED;
        Climb.LiftState liftState = climb.getLiftState();
        Climb.PivotState pivotState = wantedClimbPivotState;
        boolean requestAutoAim = false;

        switch (currentState) {
            case IDLE -> {
                // Preserve climb hold position while scoring/intake stay idle
            }
            case INTAKING -> {
                intakeState = Intake.State.INTAKING;
            }
            case EJECTING -> {
                intakeState = Intake.State.EJECTING;
                indexerState = Indexer.State.REVERSING;
            }
            case MANUAL_SPINNING_UP -> {
                shooterState = FixedShooter.State.SPIN_UP_MAX;
            }
            case MANUAL_SHOOTING -> {
                shooterState = FixedShooter.State.SPIN_UP_MAX;
                indexerState = Indexer.State.FEEDING;
            }
            case AUTO_AIM_SPINNING_UP -> {
                requestAutoAim = true;
                FixedAimingParameters params =
                    FixedShooter.calculateAiming(drive.getPose(), aimTargetSupplier.get());
                fixedShooter.setTargetRPM(params.flywheelRPM());
                shooterState = FixedShooter.State.SPIN_UP_TARGET;
            }
            case AUTO_AIM_SHOOTING -> {
                requestAutoAim = true;
                FixedAimingParameters params =
                    FixedShooter.calculateAiming(drive.getPose(), aimTargetSupplier.get());
                fixedShooter.setTargetRPM(params.flywheelRPM());
                shooterState = FixedShooter.State.SPIN_UP_TARGET;
                indexerState = Indexer.State.FEEDING;
            }
            case MANUAL_FEEDING -> {
                indexerState = Indexer.State.FEEDING;
            }
            case CLIMB_EXTENDING -> {
                intakeState = Intake.State.STOWED;
                liftState = Climb.LiftState.EXTENDED;
            }
            case CLIMB_BAR_INSERT -> {
                intakeState = Intake.State.STOWED;
                liftState = Climb.LiftState.BAR_INSERT;
            }
            case CLIMB_STOWING -> {
                intakeState = Intake.State.STOWED;
                liftState = Climb.LiftState.STOWED_SMART;
            }
            case CLIMB_EMERGENCY_STOPPED -> {
                intakeState = Intake.State.STOPPED;
                liftState = Climb.LiftState.STOPPED;
                pivotState = Climb.PivotState.IDLE;
                climb.setBrakeMode(true);
            }
        }

        // Don't take drive away from auto trajectory followers
        if (requestAutoAim) {
            drive.setAimTargetSupplier(aimTargetSupplier);
            if (drive.getState() != DriveState.EXTERNAL_CONTROL) {
                drive.setState(DriveState.TELEOP_AUTO_AIM);
            }
        } else if (drive.getState() == DriveState.TELEOP_AUTO_AIM) {
            drive.setState(DriveState.TELEOP_FIELD_ORIENTED);
        }

        fixedShooter.setState(shooterState);
        indexer.setState(indexerState);
        intake.setState(intakeState);
        climb.setLiftState(liftState);
        climb.setPivotState(pivotState);
        climb.setHookPosition(wantedClimbHookPosition);
    }

    private static boolean isClimbWantedState(WantedState state) {
        return state == WantedState.CLIMB_EXTEND
            || state == WantedState.CLIMB_BAR_INSERT
            || state == WantedState.CLIMB_STOW
            || state == WantedState.CLIMB_STOP;
    }

    public void setWantedState(WantedState newWantedState) {
        this.wantedState = newWantedState;
    }

    public WantedState getWantedState() {
        return wantedState;
    }

    public CurrentState getCurrentState() {
        return currentState;
    }

    public boolean isAtState(CurrentState state) {
        return currentState == state;
    }

    public double getStateTimeSeconds() {
        return stateTimer.get();
    }

    public void setAimTargetSupplier(Supplier<Translation2d> targetSupplier) {
        this.aimTargetSupplier = targetSupplier;
    }

    public void setClimbPivotState(Climb.PivotState pivotState) {
        this.wantedClimbPivotState = pivotState;
    }

    public void setClimbHookPosition(Climb.HookPosition position) {
        this.wantedClimbHookPosition = position;
    }

    public void toggleClimbHook() {
        this.wantedClimbHookPosition =
            wantedClimbHookPosition == Climb.HookPosition.DEPLOYED
                ? Climb.HookPosition.STOWED
                : Climb.HookPosition.DEPLOYED;
    }

    public void toggleIntake() {
        if (wantedState == WantedState.INTAKING) {
            setWantedState(WantedState.IDLE);
        } else {
            setWantedState(WantedState.INTAKING);
        }
    }

    public void onDisable() {
        wantedState = WantedState.IDLE;
        currentState = CurrentState.IDLE;
        previousState = CurrentState.IDLE;
        wantedClimbPivotState = Climb.PivotState.IDLE;
        stateTimer.restart();

        drive.setState(DriveState.STOPPED);
        drive.stop();
        fixedShooter.setState(FixedShooter.State.IDLE);
        fixedShooter.applyOutputs();
        indexer.setState(Indexer.State.IDLE);
        indexer.applyOutputs();
        intake.setState(Intake.State.STOPPED);
        intake.applyOutputs();
        climb.emergencyStop();
    }

    public void onTeleopInit() {
        wantedState = WantedState.IDLE;
        wantedClimbPivotState = Climb.PivotState.IDLE;
        drive.setState(DriveState.TELEOP_FIELD_ORIENTED);
    }

    public void onAutonomousInit() {
        wantedState = WantedState.IDLE;
        wantedClimbPivotState = Climb.PivotState.IDLE;
        drive.setState(DriveState.EXTERNAL_CONTROL);
    }

    public Command setWantedStateCommand(WantedState state) {
        return Commands.runOnce(() -> setWantedState(state));
    }

    public Command holdWantedStateCommand(WantedState activeState) {
        return Commands.startEnd(
            () -> setWantedState(activeState),
            () -> {
                if (wantedState == activeState) {
                    setWantedState(WantedState.IDLE);
                }
            }
        );
    }

    public Command waitUntilStateCommand(CurrentState state) {
        return Commands.waitUntil(() -> currentState == state);
    }

    public Command holdClimbPivotCommand(Climb.PivotState activeState) {
        return Commands.startEnd(
            () -> setClimbPivotState(activeState),
            () -> {
                if (wantedClimbPivotState == activeState) {
                    setClimbPivotState(Climb.PivotState.IDLE);
                }
            }
        );
    }
}
