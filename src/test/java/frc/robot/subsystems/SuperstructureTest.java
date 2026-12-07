package frc.robot.subsystems;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.Constants.ClimbConstants;
import frc.robot.subsystems.Climb.Climb;
import frc.robot.subsystems.Climb.ClimbIO;
import frc.robot.subsystems.Drive.Drive;
import frc.robot.subsystems.Drive.Drive.DriveState;
import frc.robot.subsystems.Drive.DriveIO;
import frc.robot.subsystems.Drive.GyroIO;
import frc.robot.subsystems.Intake.Intake;
import frc.robot.subsystems.Intake.IntakeIO;
import frc.robot.subsystems.Shooter.FixedShooter;
import frc.robot.subsystems.Shooter.FixedShooterIO;
import frc.robot.subsystems.Shooter.Indexer;
import frc.robot.subsystems.Shooter.IndexerIO;
import frc.robot.subsystems.Superstructure.CurrentState;
import frc.robot.subsystems.Superstructure.WantedState;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class SuperstructureTest {
    private FakeShooterIO shooterIO;
    private FakeIndexerIO indexerIO;
    private FakeClimbIO climbIO;
    private Drive drive;
    private FixedShooter shooter;
    private Indexer indexer;
    private Climb climb;
    private Intake intake;
    private Superstructure superstructure;

    @BeforeAll
    static void initHal() {
        assertTrue(HAL.initialize(500, 0));
    }

    @BeforeEach
    void setUp() {
        shooterIO = new FakeShooterIO();
        indexerIO = new FakeIndexerIO();
        climbIO = new FakeClimbIO();

        drive = new Drive(new DriveIO() {}, new GyroIO() {});
        shooter = new FixedShooter(shooterIO);
        indexer = new Indexer(indexerIO);
        climb = new Climb(climbIO);
        intake = new Intake(new IntakeIO() {});
        superstructure = new Superstructure(drive, shooter, indexer, climb, intake);

        // Target 2m straight ahead -> 0 deg heading, 3000 RPM from lookup table
        drive.resetPose(new Pose2d(0.0, 0.0, new Rotation2d()));
        superstructure.setAimTargetSupplier(() -> new Translation2d(2.0, 0.0));
        superstructure.onTeleopInit();
    }

    @AfterEach
    void tearDown() {
        CommandScheduler.getInstance().unregisterSubsystem(drive, superstructure);
    }

    private void stepLoop() {
        drive.periodic();
        superstructure.periodic();
    }

    @Test
    void autoAimShootWaitsUntilAimedAndSpunUpThenLatchesFiring() {
        superstructure.setWantedState(WantedState.AUTO_AIM_SHOOT);

        stepLoop();
        assertEquals(CurrentState.AUTO_AIM_SPINNING_UP, superstructure.getCurrentState());
        assertEquals(DriveState.TELEOP_AUTO_AIM, drive.getState());
        assertEquals(FixedShooter.State.SPIN_UP_TARGET, shooter.getState());
        assertEquals(Indexer.State.IDLE, indexer.getState());
        assertEquals(3000.0, shooter.getTargetRPM(), 1e-6);

        // Aimed now, but flywheels are still at 0 RPM
        stepLoop();
        assertTrue(drive.isAimed());
        assertEquals(CurrentState.AUTO_AIM_SPINNING_UP, superstructure.getCurrentState());
        assertEquals(Indexer.State.IDLE, indexer.getState());

        shooterIO.measuredRPM = 3000.0;
        stepLoop();
        assertEquals(CurrentState.AUTO_AIM_SHOOTING, superstructure.getCurrentState());
        assertEquals(Indexer.State.FEEDING, indexer.getState());
        assertTrue(indexerIO.appliedVoltage > 0.0);

        // RPM dip during shot shouldn't stop the indexer
        shooterIO.measuredRPM = 2600.0;
        stepLoop();
        assertEquals(CurrentState.AUTO_AIM_SHOOTING, superstructure.getCurrentState());
        assertEquals(Indexer.State.FEEDING, indexer.getState());

        superstructure.setWantedState(WantedState.IDLE);
        stepLoop();
        assertEquals(CurrentState.IDLE, superstructure.getCurrentState());
        assertEquals(DriveState.TELEOP_FIELD_ORIENTED, drive.getState());
        assertEquals(FixedShooter.State.IDLE, shooter.getState());
        assertEquals(Indexer.State.IDLE, indexer.getState());
    }

    @Test
    void climbOverTempInterlockTriggersEmergencyStop() {
        climbIO.liftTempCelsius = ClimbConstants.kMaxMotorTemp + 5.0;
        superstructure.setWantedState(WantedState.CLIMB_EXTEND);

        stepLoop();
        assertEquals(CurrentState.CLIMB_EMERGENCY_STOPPED, superstructure.getCurrentState());
        assertEquals(Climb.LiftState.STOPPED, climb.getLiftState());
        assertEquals(0.0, climbIO.liftAppliedVolts, 1e-6);
    }

    @Test
    void climbStowUsesSmartFreeDescentUntilHooked() {
        climbIO.liftPositionMeters = ClimbConstants.kLiftMaxHeight;
        climbIO.liftCurrentAmps = 2.0;
        superstructure.setWantedState(WantedState.CLIMB_STOW);

        stepLoop();
        assertEquals(CurrentState.CLIMB_STOWING, superstructure.getCurrentState());
        assertEquals(ClimbConstants.kLiftFreeDescentVoltage, climbIO.liftAppliedVolts, 1e-6);

        climbIO.liftCurrentAmps = ClimbConstants.kLiftHookedCurrentThreshold + 5.0;
        stepLoop();
        assertEquals(Climb.LiftPosition.STOWED.heightMeters, climbIO.liftTargetMeters, 1e-6);
    }

    @Test
    void onDisableResetsAllStatesToSafeIdle() {
        superstructure.setWantedState(WantedState.MANUAL_SHOOT);
        stepLoop();
        assertEquals(CurrentState.MANUAL_SHOOTING, superstructure.getCurrentState());

        superstructure.onDisable();
        assertEquals(WantedState.IDLE, superstructure.getWantedState());
        assertEquals(CurrentState.IDLE, superstructure.getCurrentState());
        assertEquals(DriveState.STOPPED, drive.getState());
        assertEquals(FixedShooter.State.IDLE, shooter.getState());
        assertEquals(Indexer.State.IDLE, indexer.getState());
        assertEquals(Intake.State.STOPPED, intake.getState());
        assertEquals(Climb.LiftState.STOPPED, climb.getLiftState());
    }

    private static class FakeShooterIO implements FixedShooterIO {
        double measuredRPM = 0.0;
        double targetRPM = 0.0;

        @Override
        public void updateInputs(FixedShooterIOInputs inputs) {
            inputs.leftFlywheelVelocityRPM = measuredRPM;
            inputs.rightFlywheelVelocityRPM = measuredRPM;
            inputs.leftFlywheelTargetRPM = targetRPM;
            inputs.rightFlywheelTargetRPM = targetRPM;
        }

        @Override
        public void setLeftFlywheelVelocity(double rpm) {
            targetRPM = rpm;
        }

        @Override
        public void setRightFlywheelVelocity(double rpm) {
            targetRPM = rpm;
        }

        @Override
        public void stop() {
            targetRPM = 0.0;
        }
    }

    private static class FakeIndexerIO implements IndexerIO {
        double appliedVoltage = 0.0;

        @Override
        public void updateInputs(IndexerIOInputs inputs) {
            inputs.indexerVoltage = appliedVoltage;
        }

        @Override
        public void setVoltage(double volts) {
            appliedVoltage = volts;
        }

        @Override
        public void stop() {
            appliedVoltage = 0.0;
        }
    }

    private static class FakeClimbIO implements ClimbIO {
        double liftPositionMeters = 0.0;
        double liftCurrentAmps = 0.0;
        double liftTempCelsius = 25.0;
        double liftAppliedVolts = Double.NaN;
        double liftTargetMeters = Double.NaN;

        @Override
        public void updateInputs(ClimbIOInputs inputs) {
            inputs.liftPositionMeters = liftPositionMeters;
            inputs.liftCurrentAmps = liftCurrentAmps;
            inputs.liftTempCelsius = liftTempCelsius;
            inputs.pivotTempCelsius = 25.0;
        }

        @Override
        public void setLiftVoltage(double volts) {
            liftAppliedVolts = volts;
        }

        @Override
        public void setLiftPosition(double positionMeters) {
            liftTargetMeters = positionMeters;
        }

        @Override
        public void stop() {
            liftAppliedVolts = 0.0;
        }
    }
}
