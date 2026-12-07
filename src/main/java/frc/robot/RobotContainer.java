// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants.OperatorConstants;
import frc.robot.subsystems.Climb.Climb;
import frc.robot.subsystems.Climb.ClimbIO;
import frc.robot.subsystems.Climb.ClimbIOSim;
import frc.robot.subsystems.Climb.ClimbIOSparkMax;
import frc.robot.subsystems.Drive.Drive;
import frc.robot.subsystems.Drive.Drive.DriveState;
import frc.robot.subsystems.Drive.DriveIO;
import frc.robot.subsystems.Drive.DriveIOSim;
import frc.robot.subsystems.Drive.DriveIOSparkMax;
import frc.robot.subsystems.Drive.GyroIO;
import frc.robot.subsystems.Drive.GyroIONavX;
import frc.robot.subsystems.Drive.GyroIOSim;
import frc.robot.subsystems.Intake.Intake;
import frc.robot.subsystems.Intake.IntakeIO;
import frc.robot.subsystems.Shooter.FixedShooter;
import frc.robot.subsystems.Shooter.FixedShooterIO;
import frc.robot.subsystems.Shooter.FixedShooterIOSim;
import frc.robot.subsystems.Shooter.FixedShooterIOSparkMax;
import frc.robot.subsystems.Shooter.Indexer;
import frc.robot.subsystems.Shooter.IndexerIO;
import frc.robot.subsystems.Shooter.IndexerIOSim;
import frc.robot.subsystems.Shooter.IndexerIOSparkMax;
import frc.robot.subsystems.Superstructure;
import frc.robot.subsystems.Superstructure.WantedState;
import frc.robot.subsystems.Vision.Vision;
import frc.robot.subsystems.Vision.VisionConstants;
import frc.robot.subsystems.Vision.VisionIOPhotonVision;
import frc.robot.subsystems.Vision.VisionIOPhotonVisionSim;

public class RobotContainer {
  // Registered in execution order: Drive -> Vision -> Superstructure
  private final Drive m_drive;
  private final Vision m_vision;
  private final Superstructure m_superstructure;

  private final CommandXboxController m_driverController =
      new CommandXboxController(OperatorConstants.kDriverControllerPort);

  private static final double DEADBAND = OperatorConstants.kControllerDeadband;

  public RobotContainer() {
    final Indexer indexer;
    final Climb climb;
    final FixedShooter fixedShooter;
    final Intake intake;

    switch (Constants.currentMode) {
      case REAL:
        m_drive = new Drive(new DriveIOSparkMax(), new GyroIONavX());
        m_vision = new Vision(
            m_drive::addVisionMeasurement,
            new VisionIOPhotonVision(VisionConstants.camera0Name, VisionConstants.robotToCamera0),
            new VisionIOPhotonVision(VisionConstants.camera1Name, VisionConstants.robotToCamera1)
        );
        indexer = new Indexer(new IndexerIOSparkMax());
        climb = new Climb(new ClimbIOSparkMax());
        fixedShooter = new FixedShooter(new FixedShooterIOSparkMax());
        // TODO: switch to IntakeIOSparkMax once intake is mounted
        intake = new Intake(new IntakeIO() {});
        break;

      case SIM:
        m_drive = new Drive(new DriveIOSim(), new GyroIOSim());
        m_vision = new Vision(
            m_drive::addVisionMeasurement,
            new VisionIOPhotonVisionSim(
                VisionConstants.camera0Name,
                VisionConstants.robotToCamera0,
                m_drive::getPose),
            new VisionIOPhotonVisionSim(
                VisionConstants.camera1Name,
                VisionConstants.robotToCamera1,
                m_drive::getPose)
        );
        indexer = new Indexer(new IndexerIOSim());
        climb = new Climb(new ClimbIOSim());
        fixedShooter = new FixedShooter(new FixedShooterIOSim());
        // TODO: switch to IntakeIOSim once intake is mounted
        intake = new Intake(new IntakeIO() {});
        break;

      default:
        m_drive = new Drive(new DriveIO() {}, new GyroIO() {});
        m_vision = new Vision(m_drive::addVisionMeasurement);
        indexer = new Indexer(new IndexerIO() {});
        climb = new Climb(new ClimbIO() {});
        fixedShooter = new FixedShooter(new FixedShooterIO() {});
        intake = new Intake(new IntakeIO() {});
        break;
    }

    m_superstructure = new Superstructure(m_drive, fixedShooter, indexer, climb, intake);

    configureDriveInputs();
    configureBindings();
  }

  private void configureDriveInputs() {
    m_drive.configureTeleopInputs(
        () -> m_driverController.getLeftY(),
        () -> m_driverController.getLeftX(),
        () -> -m_driverController.getRightX(),
        DEADBAND,
        true
    );
  }

  private void configureBindings() {
    m_driverController.start().onTrue(Commands.runOnce(m_drive::resetGyro));

    // Climb
    m_driverController.povUp().onTrue(
        m_superstructure.setWantedStateCommand(WantedState.CLIMB_EXTEND)
    );
    m_driverController.povRight().onTrue(
        m_superstructure.setWantedStateCommand(WantedState.CLIMB_BAR_INSERT)
    );
    m_driverController.povDown().onTrue(
        m_superstructure.setWantedStateCommand(WantedState.CLIMB_STOW)
    );
    m_driverController.povLeft().onTrue(
        Commands.runOnce(m_superstructure::toggleClimbHook)
    );
    m_driverController.b().whileTrue(
        m_superstructure.holdClimbPivotCommand(Climb.PivotState.MANUAL_DOWN)
    );
    m_driverController.y().whileTrue(
        m_superstructure.holdClimbPivotCommand(Climb.PivotState.MANUAL_UP)
    );
    m_driverController.back().onTrue(
        m_superstructure.setWantedStateCommand(WantedState.CLIMB_STOP)
    );

    // Shooter / indexer
    var leftBumper = m_driverController.leftBumper();
    var rightBumper = m_driverController.rightBumper();
    var fireButton = m_driverController.x();

    leftBumper.and(fireButton.negate()).whileTrue(
        m_superstructure.holdWantedStateCommand(WantedState.MANUAL_SPINUP)
    );
    leftBumper.and(fireButton).whileTrue(
        m_superstructure.holdWantedStateCommand(WantedState.MANUAL_SHOOT)
    );
    rightBumper.and(fireButton.negate()).whileTrue(
        m_superstructure.holdWantedStateCommand(WantedState.AUTO_AIM_SPINUP)
    );
    rightBumper.and(fireButton).whileTrue(
        m_superstructure.holdWantedStateCommand(WantedState.AUTO_AIM_SHOOT)
    );
    fireButton.and(leftBumper.negate()).and(rightBumper.negate()).whileTrue(
        m_superstructure.holdWantedStateCommand(WantedState.MANUAL_FEED)
    );

    // Intake
    m_driverController.a().onTrue(Commands.runOnce(m_superstructure::toggleIntake));
  }

  public void onDisable() {
    m_superstructure.onDisable();
  }

  public void onTeleopInit() {
    m_superstructure.onTeleopInit();
  }

  public void onAutonomousInit() {
    m_superstructure.onAutonomousInit();
  }

  public Command getAutonomousCommand() {
    return Commands.sequence(
        Commands.runOnce(() -> {
          m_drive.resetGyro();
          m_drive.setState(DriveState.EXTERNAL_CONTROL);
        }, m_drive),
        Commands.run(() -> m_drive.drive(0.3, 0, 0), m_drive)
            .withTimeout(2.0)
            .finallyDo(() -> m_drive.setState(DriveState.STOPPED))
    );
  }
}
