// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import java.io.IOException;
import java.lang.constant.DirectMethodHandleDesc;

import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.subsystems.indexer.IndexerSubsystem;
import frc.robot.subsystems.intake.IntakeCoordinator;
import frc.robot.subsystems.intake.pivot.PivotSubsystem;
import frc.robot.subsystems.intake.roller.RollerSubsystem;
import frc.robot.subsystems.shooter.ShooterSubsystem;
import frc.robot.subsystems.shooter.flywheel.FlywheelSubsystem;
import frc.robot.subsystems.shooter.hood.HoodSubsystem;
import org.json.simple.parser.ParseException;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;

import org.littletonrobotics.conduit.ConduitApi;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.path.PathPlannerPath;

import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.RobotState;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.drivetrain.DrivetrainReal;
import frc.robot.subsystems.drivetrain.DrivetrainSysID;
import frc.robot.subsystems.drivetrain.configsStructure.ChassisConstants;
import frc.robot.subsystems.indexer.IndexerSubsystem;
import frc.robot.subsystems.intake.IntakeCoordinator;
import frc.robot.subsystems.intake.pivot.PivotSubsystem;
import frc.robot.subsystems.intake.roller.RollerSubsystem;
import frc.robot.subsystems.shooter.ShooterSubsystem;
import frc.robot.subsystems.shooter.flywheel.FlywheelSubsystem;
import frc.robot.subsystems.shooter.hood.HoodSubsystem;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.Vision.VisionConsumer;
import frc.robot.utils.ShootingAngularSupplier;

public class RobotContainer {

  private static RobotContainer instance = null;

  private final LoggedDashboardChooser<Command> autoChooser;

  private final CommandXboxController driverXboxController;
  // private final CommandXboxController operatorXboxController;
  private final RollerSubsystem rollerSubsystem;
  private final PivotSubsystem pivotSubsystem;
  private final IntakeCoordinator intakeCoordinator;

  // private final ShooterSubsystem shooterSubsystem;
  
  private final Vision vision;
  Supplier<Pose2d> lastPoseSupplier = () -> Pose2d.kZero;
  
  private final IndexerSubsystem indexerSubsystem;
  
  private final HoodSubsystem hoodSubsystem;
  private final FlywheelSubsystem flywheelSubsystem;
  private final ShooterSubsystem shooterSubsystem;

  /** Driver trigger used to enter shooting mode. */
  public final Trigger SHOOTING_TRIGGER;

  /** Driver trigger used to run the intake forward. */
  public final Trigger INTAKE_TRIGGER;

  /** Driver trigger used to run the intake and indexer in reverse. */
  public final Trigger OUTTAKE_TRIGGER;

  /** Driver button used to close the intake. */
  public final Trigger CLOSE_INTAKE_TRIGGER;

  /** Driver button used to reset the drivetrain gyro. */
  public final Trigger RESET_GYRO_TRIGGER;

  // private final GeneralRobotState generalRobotState;
  
  private final DrivetrainReal drivetrain;

  // private final DrivetrainSysID sysId;
  
    public static RobotContainer getInstance(){
      if (instance == null){
        instance = new RobotContainer();
        // Must run after `instance` is assigned: SuperStructure's constructor calls
        // RobotContainer.getInstance(), which would otherwise build a second RobotContainer.
      }
      return instance;
    }
    
  private RobotContainer() {
    // drivetrain = new DrivetrainReal(ConduitApi.getInstance()::getPDPVoltage, Constants.CHASSIS_TYPE.constants);

    // generalRobotState = GeneralRobotState.getInstance();


    driverXboxController = new CommandXboxController(0);

    SHOOTING_TRIGGER = driverXboxController.a();
    INTAKE_TRIGGER = driverXboxController.leftTrigger();
    OUTTAKE_TRIGGER = driverXboxController.leftBumper();
    CLOSE_INTAKE_TRIGGER = driverXboxController.b();
    RESET_GYRO_TRIGGER = driverXboxController.start();


    rollerSubsystem = new RollerSubsystem();
    pivotSubsystem = new PivotSubsystem();

    flywheelSubsystem = new FlywheelSubsystem();
    hoodSubsystem = new HoodSubsystem();
    shooterSubsystem = new ShooterSubsystem(flywheelSubsystem, hoodSubsystem);

    indexerSubsystem = new IndexerSubsystem();

    intakeCoordinator = new IntakeCoordinator(pivotSubsystem, rollerSubsystem);


    // intakeCoordinator = new IntakeCoordinator(new PivotSubsystem(), new RollerSubsystem());
    // hoodSubsystem = new HoodSubsystem();
    // flywheelSubsystem = new FlywheelSubsystem();
    // shooterSubsystem = new ShooterSubsystem(flywheelSubsystem, hoodSubsystem);

    // indexerSubsystem = new IndexerSubsystem();

    // rollerSubsystem = new RollerSubsystem();
  
    vision = new Vision(GeneralRobotState.getInstance()::addVisionMeasurement, GeneralRobotState.getInstance()::getEstimatedPose);
    
    drivetrain = new DrivetrainReal(
      ConduitApi.getInstance()::getPDPVoltage, Constants.CHASSIS_TYPE.constants
    );

    autoChooser = registerNamedCommand();

    // driverXboxController.a().whileTrue(rollerSubsystem.turnOnRoller())
    //   .onFalse(rollerSubsystem.turnOffRoller());

    LoggedNetworkNumber shootingSpeed = new LoggedNetworkNumber("Shooting speed", 5);
    LoggedNetworkNumber hoodAngle = new LoggedNetworkNumber("Hood angle", 3);


    // driverXboxController.a().whileTrue(flywheelSubsystem.sysIdDynamicSpin(Direction.kForward));
    // driverXboxController.b().whileTrue(flywheelSubsystem.sysIdDynamicSpin(Direction.kReverse));
    // driverXboxController.y().whileTrue(flywheelSubsystem.sysIdQuasistaticSpin(Direction.kForward));
    // driverXboxController.x().whileTrue(flywheelSubsystem.sysIdQuasistaticSpin(Direction.kReverse));

    // driverXboxController.x().whileTrue(pivotSubsystem.openPivot()).onFalse(pivotSubsystem.closePivot());
    // driverXboxController.y().onTrue(drivetrain.resetGyroCommand().ignoringDisable(true));

    // Command shootingCommand = Commands.parallel(
    //     flywheelSubsystem.spinUpCommand(() -> shooterSubsystem.getParams().flywheelSpeed()), 
    //     hoodSubsystem.setAngleCommand(() -> shooterSubsystem.getParams().hoodAngle()),
    //     drivetrain.driveAndHomeToAngleSupplier(() -> shooterSubsystem.getParams().robotAngle()),
    //     Commands.sequence(
    //       Commands.waitSeconds(indexerDelay.getAsDouble()),
    //       indexerSubsystem.turnOnIndexer()
    //     )
    //   );

    // driverXboxController.a().whileTrue(rollerSubsystem.turnOnRoller()).onFalse(rollerSubsystem.turnOffRoller());

    // Command shootingCommand = Commands.parallel(
    //     flywheelSubsystem.spinUpCommand(() -> shooterSubsystem.getParams().flywheelSpeed()), 
    //     hoodSubsystem.setAngleCommand(() -> shooterSubsystem.getParams().hoodAngle()),
    //     drivetrain.driveAndHomeToAngleSupplier(() -> shooterSubsystem.getParams().robotAngle()),
    //     Commands.sequence(
    //       Commands.waitSeconds(2),
    //       indexerSubsystem.turnOnIndexer()
    //     )
    //   );

    // Command disableShootingCommand = Commands.parallel(
    //   flywheelSubsystem.stopCommand(),
    //   hoodSubsystem.disableHoodCommand(),
    //   indexerSubsystem.turnOffIndexer()
    // );

    // driverXboxController.rightBumper().whileTrue(shootingCommand).onFalse(disableShootingCommand);
    // driverXboxController.b().whileTrue(pivotSubsystem.closePivotSlow()).whileFalse(pivotSubsystem.openPivot());
    // driverXboxController.leftTrigger()
    //  .whileTrue(rollerSubsystem.turnOnRoller())
    //  .onFalse(rollerSubsystem.turnOffRoller());

    // Command rBumperCommand = Commands.parallel(
    //   flywheelSubsystem.spinUpCommand(() -> shootingSpeed.get()),
    //   hoodSubsystem.setAngleCommand(() -> Rotation2d.fromDegrees(hoodAngle.get())),
    //   drivetrain.driveAndHomeToAngleSupplier(() -> shooterSubsystem.getParams().robotAngle()),
    //   Commands.sequence(Commands.waitUntil(shooterSubsystem.isReadyToShoot()), indexerSubsystem.turnOnIndexer())
    // );


    // Command rBumperCommandOff = Commands.parallel(
    //   flywheelSubsystem.stopCommand(),
    //   hoodSubsystem.disableHoodCommand(),
    //   indexerSubsystem.turnOffIndexer()
    // );
    // driverXboxController.leftBumper().
    // whileTrue(intakeCoordinator.openWithHopper()).
    // onFalse(intakeCoordinator.disableIntake(false));


    // driverXboxController.rightBumper().whileTrue(rBumperCommand).onFalse(rBumperCommandOff.ignoringDisable(true));
    
    // driverXboxController.leftTrigger(0.2).whileTrue(
    //   rollerSubsystem.turnOnRoller()
    // ).onFalse(
    //   rollerSubsystem.turnOffRoller().ignoringDisable(false)
    // );

    // driverXboxController.a().onTrue(pivotSubsystem.openPivot());
    // driverXboxController.b().onTrue(pivotSubsystem.closePivot());
    // driverXboxController.x().onTrue(intakeCoordinator.openWithHopper());

    // driverXboxController.b().whileTrue(rollerSubsystem.turnOnRoller())
    // .onFalse(rollerSubsystem.turnOffRoller());

    // driverXboxController.x().onTrue(hoodSubsystem.setAngleCommand(() -> Rotation2d.fromDegrees(30.0)).alongWith(Commands.sequence(new WaitCommand(2),indexerSubsystem.turnOnIndexer())));
  
    // driverXboxController.a().whileTrue(drivetrain.driveAndHomeToAngleSupplier(() -> shooterSubsystem.getParams().robotAngle()));

    // driverXboxController.leftTrigger(0.2).whileTrue(rollerSubsystem.turnOnRoller());
    // driverXboxController.leftBumper().whileTrue(rollerSubsystem.reverseRoller());
    // driverXboxController.b().whileTrue(rollerSubsystem.turnOffRoller());

    // driverXboxController.rightBumper().whileTrue(
    //   flywheelSubsystem.spinUpCommand(() -> 10.0)
    //   .alongWith(hoodSubsystem.setAngleCommand(() -> Rotation2d.fromDegrees(40)),
    //   indexerSubsystem.turnOnIndexer()))
    //   .onFalse(
    //     flywheelSubsystem.stopCommand().alongWith(
    //       hoodSubsystem.disableHoodCommand(), 
    //       indexerSubsystem.turnOffIndexer())
    //   );




    // CommandScheduler.getInstance().schedule(drivetrain.driveCommand().ignoringDisable(true));

    // sysId = new DrivetrainSysID(Constants.CHASSIS_TYPE.COMPBOT.constants);

    // sysId.setBrakeMode(true);


    // driverXboxController.a().onTrue(
    //   Commands.run(() -> sysId.setDriveVoltageAndSpin(SmartDashboard.getNumber("volts", 0))));

    // SmartDashboard.putNumber("volts", 0);

    // driverXboxController.a().whileTrue(sysId.sysIdDynamicDrive(Direction.kForward));
    // driverXboxController.b().whileTrue(sysId.sysIdDynamicDrive(Direction.kReverse));
    // driverXboxController.y().whileTrue(sysId.sysIdQuasistaticDrive(Direction.kForward));
    // driverXboxController.x().whileTrue(sysId.sysIdQuasistaticDrive(Direction.kReverse));

    
    // operatorXboxController = new CommandXboxController(1);

    // driverXboxController.a().whileTrue(flywheelSubsystem.sysIdDynamicSpin(Direction.kForward));
    // driverXboxController.b().whileTrue(flywheelSubsystem.sysIdDynamicSpin(Direction.kReverse));
    // driverXboxController.y().whileTrue(flywheelSubsystem.sysIdQuasistaticSpin(Direction.kForward));
    // driverXboxController.x().whileTrue(flywheelSubsystem.sysIdQuasistaticSpin(Direction.kReverse));
  }

  public void configureBindingsGood(){

    Command normalClosed = normalStateCommand(
      intakeCoordinator.disableIntake(false),
      indexerSubsystem.turnOffIndexer()
    );

    Command normalOpenOff = normalStateCommand(
      intakeCoordinator.openPivotOffRoller(false),
      indexerSubsystem.turnOffIndexer()
    );

    Command normalOpenOn = normalStateCommand(
      intakeCoordinator.deployIntake(false),
      indexerSubsystem.turnOffIndexer()
    );

    Command normalOuttake = normalStateCommand(
      intakeCoordinator.deployIntakeReverse(false),
      indexerSubsystem.turnOffIndexer()
    );

    Command shootingClosed = shootingStateCommand(intakeCoordinator.closePivotOnRoller(false));

    Command shootingIntake = shootingStateCommand(intakeCoordinator.deployIntake(false));

    INTAKE_TRIGGER.whileTrue(normalOpenOn).onFalse(normalOpenOff);
    OUTTAKE_TRIGGER.whileTrue(normalOuttake).onFalse(normalOpenOff);
    CLOSE_INTAKE_TRIGGER.onTrue(normalClosed);
    SHOOTING_TRIGGER.whileTrue(shootingClosed);
    SHOOTING_TRIGGER.and(INTAKE_TRIGGER).whileTrue(shootingIntake);
  }

  private Command shootingStateCommand(Command intakeCommand) {
    return Commands.parallel(
            shooterSubsystem.shootCommand(),
            intakeCommand,
            indexerSubsystem.turnOnIndexer().onlyWhile(SHOOTING_TRIGGER),
            drivetrain.defenseModeCommand()
    );
  }

  private Command normalStateCommand(
        Command intakeCommand,
        Command indexerCommand) {

      return Commands.parallel(
              intakeCommand,
              indexerCommand,
              shooterSubsystem.disableShooterCommand(),
              drivetrain.driveCommand()
      );
  }

  public CommandXboxController getDriverXboxController() {
      return driverXboxController;
  }

  // public CommandXboxController getOperatorXboxController() {
  //     return operatorXboxController;
  // }

  public ShooterSubsystem getShooter(){
      return shooterSubsystem;
  }

  public FlywheelSubsystem getFlywheel() {
    return flywheelSubsystem;
  }

  public IndexerSubsystem getIndexer(){
      return indexerSubsystem;
  }

  public IntakeCoordinator getIntake(){
      return intakeCoordinator;
  }

  public DrivetrainReal getDrivetrain(){
    return drivetrain;
  }

  /**
   * @return the chosen autonomous command.
   */
  public Command getAutonomousCommand() {
      return autoChooser.get();
  }

  /**
   * Displays the path the auto {@code command} takes
   *
   * @param command the command runnning in auto
   */
  private void displayChosenAuto(Command command) {
      if (RobotState.isEnabled()) {
          GeneralRobotState.getInstance().clearFiledPath();
          return;
      }

      List<PathPlannerPath> auto;

      try {
          auto = PathPlannerAuto.getPathGroupFromAutoFile(command.getName());
      } catch (IOException | ParseException e) {
          Logger.recordOutput("autoDisplay", e.getMessage());
          GeneralRobotState.getInstance().clearFiledPath();
          return;
      }

      ArrayList<Pose2d> poses = new ArrayList<>();
      for (PathPlannerPath path : auto) {
          path = ChassisConstants.shouldFlipPath() ? path : path.flipPath();
          poses.addAll(path.getPathPoses());
      }

      GeneralRobotState.getInstance().addPathToField(poses);
  }

  /**
   * @return A LoggedDashboardChooser for the auto commands and gives
   * PathPlanner sequences for our auto commands
   */
  public LoggedDashboardChooser<Command> registerNamedCommand() {
      
     NamedCommands.registerCommand("deployIntake", intakeCoordinator.deployIntake(false));

     NamedCommands.registerCommand("openPivotOffRoller", intakeCoordinator.openPivotOffRoller(false));

     NamedCommands.registerCommand("ShootAndAim", Commands.parallel(
                 shooterSubsystem.shootCommand() ,
                intakeCoordinator.closePivotOnRoller(false),
                
                indexerSubsystem.turnOnIndexer()
                        .onlyWhile(shooterSubsystem.isReadyToShoot(() -> false)
                                .debounce(0.3, DebounceType.kFalling)),

                 drivetrain.driveAndHomeToAngleSupplier(new ShootingAngularSupplier(shooterSubsystem))
                          
     ));

      


     NamedCommands.registerCommand("SpinUp", shooterSubsystem.spinDownCommand());

     NamedCommands.registerCommand("OpenIntakeHopper", intakeCoordinator.openWithHopper());

     NamedCommands.registerCommand("WaitUntilNoFuel",Commands.waitUntil(() -> !GeneralRobotState.getInstance().hasBalls()));
    
    LoggedDashboardChooser<Command> autoChooser = new LoggedDashboardChooser<>("Auto", AutoBuilder.buildAutoChooser());
    autoChooser.onChange(this::displayChosenAuto);
    autoChooser.addDefaultOption("idle", drivetrain.idle());

      return autoChooser;
  }
}