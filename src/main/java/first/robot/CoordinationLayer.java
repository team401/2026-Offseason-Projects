package first.robot;

import coppercore.math.TokenBucket;
import coppercore.wpilib_interface.controllers.Controller.Button;
import coppercore.wpilib_interface.controllers.Controllers;
import coppercore.wpilib_interface.tuning.TestModeManager;
import first.robot.DependencyOrderedExecutor.ActionKey;
import first.robot.constants.JsonConstants;
import first.subsystems.ArmSubsystem;
import first.subsystems.HomingSwitch;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.AutoLogOutputManager;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.InstantCommand;
import org.wpilib.command2.button.Trigger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.event.EventLoop;
import org.wpilib.system.RobotController;
import org.wpilib.util.Alert;

/**
 * The coordination layer is responsible for updating subsystem dependencies, running the shot
 * calculator, and distributing commands to subsystems based on the action layer.
 *
 * <p>It is also responsible for tracking the current robot action based on user inputs in teleop.
 */
public class CoordinationLayer {
  // Subsystems
  private Optional<ArmSubsystem> arm = Optional.empty();
  // The homing switch will likely be either added to one subsystem or made its own subsystem later
  private Optional<HomingSwitch> homingSwitch = Optional.empty();

  private final DependencyOrderedExecutor dependencyOrderedExecutor;

  // DOE Action Keys
  public static final ActionKey UPDATE_ARM_DEPENDENCIES =
      new ActionKey("CoordinationLayer::updateArmDependencies");
  public static final ActionKey COORDINATE_ROBOT_ACTIONS =
      new ActionKey("CoordinationLayer::coordinateRobotActions");

  // State variables (these will be updated by various methods and then their values will be passed
  // to subsystems during the execution of a cycle)
  /**
   * This is the EventLoop that should be used for all buttons this season. This is necessary
   * because the CommandScheduler button loop won't run before
   * CoordinationLayer:coordinateRobotActions.
   */
  private final EventLoop buttonLoop = new EventLoop();

  public enum AutonomyLevel {
    Smart,
    Manual
  }

  public enum PassGoalZone {
    AllianceZone,
    NeutralZone
  }

  /**
   * The currently selected pass goal zone. This differs from actualPassGoalZone because when the
   * robot is in the neutral zone, actualPassGoalZone is set to AllianceZone at all times
   */
  @AutoLogOutput(key = "CoordinationLayer/selectedPassGoalZone")
  private PassGoalZone selectedPassGoalZone = PassGoalZone.AllianceZone;

  /**
   * The actual pass goal zone. This is updated based on the robot's position and the selected pass
   * goal zone
   */
  @AutoLogOutput(key = "CoordinationLayer/actualPassGoalZone")
  private PassGoalZone actualPassGoalZone = PassGoalZone.AllianceZone;

  /**
   * Tracks our current "autonomy level": either vision is enabled & used (smart), or manual driver
   * alignment is used (manual)
   */
  @AutoLogOutput(key = "CoordinationLayer/autonomyLevel")
  private AutonomyLevel autonomyLevel = AutonomyLevel.Smart;

  /**
   * Tracks the "effective autonomy level": if autonomy level is set to smart but we lose vision,
   * our autonomy will automatically be disabled and our effective autonomy level will become
   * manual. These are separate values because an alert should be displayed if effective autonomy
   * level is overridden.
   */
  private AutonomyLevel effectiveAutonomyLevel = autonomyLevel;

  /**
   * Whether the intake should currently be commanded to be deployed.
   *
   * <p>This is called {@code deployArm} and not {@code armDeployed} or {@code isArmDeployed}
   * intentionally to denote the difference between whether we are commanding the arm to deploy (an
   * ideal state/command) with whether the arm is deployed (a code input, read from the encoder).
   */
  @AutoLogOutput(key = "CoordinationLayer/deployArm")
  private boolean deployArm = false;

  /** Whether or not we should currently be running boosted intake speed in teleop */
  private boolean isIntakeBoosted = false;

  /**
   * Whether or not we are currently in defense mode.
   *
   * <p>Being in defense mode stows the hood, brakes the turret, and sets the drive current limits
   * to a higher value.
   */
  @AutoLogOutput(key = "CoordinationLayer/inDefenseMode")
  private boolean inDefenseMode = false;

  // Tunable numbers for shot tuning
  private final TestModeManager<CoordinationTestMode> testModeManager =
      new TestModeManager<>("CoordinationLayer", CoordinationTestMode.class);

  // Logging
  private final Alert autonomyOverriddenAlert =
      new Alert(
          "autonomyOverridden",
          "Autonomy level forced to manual due to disconnected coprocessor.",
          Alert.Level.HIGH);
  private final Alert lowBatteryAlert =
      new Alert("lowBattery", "Battery voltage low", Alert.Level.HIGH);

  // These constants will give a burst of two low battery voltage alerts, then one every second.
  private final TokenBucket lowBatteryAlertRateLimiter = new TokenBucket(200, 2);
  private final int TOKENS_PER_ALERT = 100;

  // Suppliers from controllers
  private BooleanSupplier isDriverGoUnderTrenchPressed = () -> false;
  private BooleanSupplier isOperatorStowHoodForTrenchPressed = () -> false;
  private BooleanSupplier isWonAutoPressed = () -> false;
  private BooleanSupplier isLostAutoPressed = () -> false;
  private BooleanSupplier isForceShootPressed = () -> false;

  /**
   * Whether or not the robot should currently be shooting.
   *
   * <p>In smart mode, this means the robot will shoot when ready. This means waiting for an
   * achievable shot and waiting for mechanisms to achieve that shot.
   *
   * <p>In manual mode, this means the robot shoot as soon as its mechanisms are in the right
   * positions for manual shooting from the tower.
   */
  @AutoLogOutput(key = "CoordinationLayer/shootingEnabled")
  private boolean shootingEnabled = false;

  public CoordinationLayer(DependencyOrderedExecutor dependencyOrderedExecutor) {
    this.dependencyOrderedExecutor = dependencyOrderedExecutor;

    dependencyOrderedExecutor.registerAction(
        COORDINATE_ROBOT_ACTIONS, this::coordinateRobotActions);

    AutoLogOutputManager.addObject(this);
  }

  // Controller bindings
  /** Initialize all bindings based on the controllers loaded from JSON */
  public void initBindings() {
    Controllers controllers = JsonConstants.controllers;

    makeTriggerFromButton(controllers.getButton("toggleArmDeploy"))
        .onTrue(new InstantCommand(this::toggleArmDeploy));
  }

  /**
   * Create a Trigger from a condition supplier on the CoordinationLayer's custom button loop.
   *
   * @param condition A BooleanSupplier providing the condition (e.g.
   *     Button.getPrimitiveIsPressedSupplier())
   * @return A new Trigger on the custom button loop
   */
  private Trigger makeTriggerFromCondition(BooleanSupplier condition) {
    return new Trigger(buttonLoop, condition);
  }

  /**
   * Create a Trigger from a coppercore wpilib_interface Button.
   *
   * <p>Uses makeTriggerFromCondition on the primitive isPressed supplier provided by the button.
   *
   * @param button The Button from which to make the supplier
   * @return A new Trigger on the CoordinationLayer's custom event loop
   */
  private Trigger makeTriggerFromButton(Button button) {
    return makeTriggerFromCondition(button.getPrimitiveIsPressedSupplier());
  }

  // AUTO METHOD
  // Only autos are allowed to call these methods

  // Docs Written by Claude Opus 4.6
  /** Deploys the intake mechanism and activates the intake rollers for autonomous operation. */
  public void deployArmForAuto() {
    deployArm = true;
  }

  // Docs Written by Claude Opus 4.6
  /**
   * Stows the arm mechanism for autonomous mode by retracting the extension and stopping the arm
   * rollers.
   *
   * <p>This method should be called before or during autonomous routines to ensure the arm is in a
   * safe, retracted position and not actively running.
   *
   * <p>Effects:
   *
   * <ul>
   *   <li>Retracts the arm by setting {@code deployArm} to {@code false}.
   *   <li>Stops the arm rollers by setting {@code runningArmRollers} to {@code false}.
   * </ul>
   */
  public void stowArmForAuto() {
    deployArm = false;
  }

  /**
   * If nothing is deployed, deploy the arm. If the arm is deployed, stow the arm.
   *
   * <p>This means that this button can be pressed regardless of current extension state and it will
   * still toggle the arm correctly.
   */
  private void toggleArmDeploy() {
    deployArm = !deployArm;
  }

  /**
   * When in smart mode, starts autonomously driving under the trench. When in manual mode, does
   * nothing.
   *
   * <p>The method coordinateRobotActions is responsible for stowing the hood when this button is
   * pressed in manual autonomy using the associated BooleanSupplier.
   */
  private void goUnderTrench() {
    if (this.autonomyLevel == AutonomyLevel.Smart) {
      // TODO: Add smart mode go under trench behavior after auto-trench-drive is merged.
    }
  }

  private void disableAutonomy() {
    autonomyLevel = AutonomyLevel.Manual;
  }

  private void enableAutonomy() {
    autonomyLevel = AutonomyLevel.Smart;
  }

  private void boostIntakeRPM() {
    isIntakeBoosted = true;
  }

  private void stopBoostingIntakeRPM() {
    isIntakeBoosted = false;
  }

  // Subsystem initialization

  /**
   * Checks whether a subsystem has already been initialized and, if it has, throws an error.
   *
   * @param optionalSubsystem The Optional potentially containing the already-initialized subsystem
   * @param name The name of the subsystem, capitalized, as it appears in the set... method, to use
   *     in the error message (e.g. "Hopper" for "setHopper")
   */
  private void checkForDuplicateSubsystem(Optional<?> optionalSubsystem, String name) {
    if (optionalSubsystem.isPresent()) {
      throw new IllegalStateException("CoordinationLayer set" + name + " was called twice!");
    }
  }

  public void setArm(ArmSubsystem arm) {
    checkForDuplicateSubsystem(this.arm, "arm");
    this.arm = Optional.of(arm);

    dependencyOrderedExecutor.registerAction(
        UPDATE_ARM_DEPENDENCIES, () -> updateArmDependencies(arm));
  }

  public void setHomingSwitch(HomingSwitch homingSwitch) {
    checkForDuplicateSubsystem(this.homingSwitch, "HomingSwitch");

    this.homingSwitch = Optional.of(homingSwitch);

    if (JsonConstants.featureFlags.useArmProject) {
      dependencyOrderedExecutor.addDependencies(
          UPDATE_ARM_DEPENDENCIES, HomingSwitch.UPDATE_INPUTS);
    }
  }

  private boolean isHomingSwitchPressed() {
    return homingSwitch.map(homingSwitch -> homingSwitch.isHomingSwitchPressed()).orElse(false);
  }

  // Subsystem dependency updates

  /** Update the arm subsystem on the state of the homing switch. */
  private void updateArmDependencies(ArmSubsystem arm) {
    arm.setIsHomingSwitchPressed(isHomingSwitchPressed());
  }

  /**
   * This method is like the "periodic" of the CoordinationLayer. It is run by the
   * DependencyOrderedExecutor and is responsible for polling our custom button loop, reading robot
   * goal actions, deciding the best subsystem actions based on the goal robot actions, and applying
   * commands to subsystems. This method must run after subsystems update inputs but before
   * CommandScheduler.run, as it will tell subsystems which commands to apply when their periodic
   * methods run.
   */
  public void coordinateRobotActions() {
    long startTimeUs = RobotController.getTime();

    // Poll buttons. This will modify state variables depending on the states of the buttons
    buttonLoop.poll();

    // Holds the arm down with a set voltage when arm
    if (deployArm) {
      arm.ifPresent(
          arm -> {
            arm.controlArmMotorIOWithVoltage(JsonConstants.armConstants.homingVoltage);
          });
    }

    // Handle intake deploy/retract
    if (deployArm) {
      arm.ifPresent(ArmSubsystem::deploy);
    } else {
      arm.ifPresent(ArmSubsystem::stow);
    }

    // Determine if vision is enabled and functioning

    if (RobotState.isDisabled()) {
      boolean lowVoltage =
          JsonConstants.robotInfo.batteryVoltageAlert.isBatteryBelowThreshold(
              RobotController.getBatteryVoltage());
      lowBatteryAlert.set(lowVoltage);
      lowBatteryAlertRateLimiter.increment();
      if (lowVoltage
          && lowBatteryAlertRateLimiter.consumeTokens(TOKENS_PER_ALERT)
          && !(RobotState.isFMSAttached())) {
        new Alert("Low Battery Voltage", "Battery Voltage is below threshold.", Alert.Level.MEDIUM);
      }
    } else {
      // This alert is only for disabled mode.
      lowBatteryAlert.set(false);
    }

    long endTimeUs = RobotController.getTime();
    if (JsonConstants.featureFlags.logPeriodicTiming) {
      Logger.recordOutput(
          "PeriodicTime/CoordinateRobotActions/totalMs", (endTimeUs - startTimeUs) / 1000.0);
    }
  }

  public Optional<ArmSubsystem> getArm() {
    return arm;
  }
}
