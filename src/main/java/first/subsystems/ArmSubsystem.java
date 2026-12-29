package first.subsystems;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Radians;

import coppercore.controls.state_machine.State;
import coppercore.controls.state_machine.StateMachine;
import coppercore.math.Lazy;
import coppercore.parameter_tools.LoggedTunableNumber;
import coppercore.wpilib_interface.MonitoredSubsystem;
import coppercore.wpilib_interface.subsystems.motors.MotorIO;
import coppercore.wpilib_interface.subsystems.motors.MotorInputsAutoLogged;
import coppercore.wpilib_interface.tuning.TestModeManager;
import first.robot.constants.JsonConstants;
import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.units.Units;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Voltage;

public class ArmSubsystem extends MonitoredSubsystem {

  TestModeManager<ArmTestMode> armTestModeManager =
      new TestModeManager<ArmTestMode>("Arm", ArmTestMode.class);

  protected MotorIO armMotorIO;

  protected MotorInputsAutoLogged armInputs;

  protected Angle targetArmAngle = Degrees.zero();
  protected Voltage holdVoltage = null;

  // private ArmDependencies dependencies = new ArmDependencies();

  boolean shouldBeInTestMode = false;

  private final StateMachine<ArmSubsystem> stateMachine;

  // Arm States
  private final State<ArmSubsystem> homingWaitForMovementState;
  private final State<ArmSubsystem> homingWaitForStopMovingState;
  private final State<ArmSubsystem> homingDoneState;
  private final State<ArmSubsystem> waitForButtonState;
  private final State<ArmSubsystem> controlToPositionState;
  private final State<ArmSubsystem> testModeState;

  // Arm Tunable Numbers
  private final Lazy<LoggedTunableNumber> armKP;
  private final Lazy<LoggedTunableNumber> armKI;
  private final Lazy<LoggedTunableNumber> armKD;

  private final Lazy<LoggedTunableNumber> armKS;
  private final Lazy<LoggedTunableNumber> armKV;
  private final Lazy<LoggedTunableNumber> armKA;
  private final Lazy<LoggedTunableNumber> armKG;

  private final Lazy<LoggedTunableNumber> armExpoKV;
  private final Lazy<LoggedTunableNumber> armExpoKA;

  private final Lazy<LoggedTunableNumber> armTuningSetpointDegrees;
  private final Lazy<LoggedTunableNumber> armTuningAmps;
  private final Lazy<LoggedTunableNumber> armTuningVolts;

  private ArmDependencies dependencies = new ArmDependencies();

  public static class ArmDependencies {
    private boolean isHomingSwitchPressed = false;

    public boolean isHomingSwitchPressed() {
      return isHomingSwitchPressed;
    }
  }

  public ArmDependencies getDependencies() {
    return this.dependencies;
  }

  public void setIsHomingSwitchPressed(boolean isHomingSwitchPressed) {
    dependencies.isHomingSwitchPressed = isHomingSwitchPressed;
  }

  /**
   * Constructor for the ArmSubsytem Class
   *
   * @param armMotorIO The arm's generic motor IO
   */
  public ArmSubsystem(MotorIO armMotorIO) {

    this.armMotorIO = armMotorIO;

    this.stateMachine = new StateMachine<>(this);

    homingWaitForMovementState =
        stateMachine.registerState(
            new State<ArmSubsystem>() {
              @Override
              public void periodic(StateMachine<ArmSubsystem> stateMachine, ArmSubsystem arm) {
                arm.armMotorIO.controlOpenLoopVoltage(JsonConstants.armConstants.homingVoltage);

                if (Math.abs(arm.armInputs.velocityRadiansPerSecond)
                    > JsonConstants.armConstants.homingMovementThreshold.in(
                        Units.RadiansPerSecond)) {
                  finish();
                }
              }
            });

    homingWaitForStopMovingState =
        stateMachine.registerState(
            new State<ArmSubsystem>() {
              @Override
              public void periodic(StateMachine<ArmSubsystem> stateMachine, ArmSubsystem arm) {
                arm.armMotorIO.controlOpenLoopVoltage(JsonConstants.armConstants.homingVoltage);

                if (Math.abs(arm.armInputs.velocityRadiansPerSecond)
                    < JsonConstants.armConstants.homingMovementThreshold.in(
                        Units.RadiansPerSecond)) {
                  finish();
                }
              }
            });

    homingDoneState =
        stateMachine.registerState(
            new State<ArmSubsystem>() {
              @Override
              public void onEntry(StateMachine<ArmSubsystem> stateMachine, ArmSubsystem arm) {
                arm.armMotorIO.controlNeutral();
              }

              @Override
              public void periodic(StateMachine<ArmSubsystem> stateMachine, ArmSubsystem arm) {
                arm.armMotorIO.setCurrentPosition(JsonConstants.armConstants.minArmAngle);
                finish();
              }
            });

    waitForButtonState =
        stateMachine.registerState(
            new State<ArmSubsystem>() {
              @Override
              public void periodic(StateMachine<ArmSubsystem> stateMachine, ArmSubsystem arm) {
                if (shouldBeInTestMode) {
                  arm.armMotorIO.setCurrentPositionAsZero();
                  finish();
                }
              }
            });

    controlToPositionState =
        stateMachine.registerState(
            new State<ArmSubsystem>() {
              @Override
              public void periodic(StateMachine<ArmSubsystem> stateMachine, ArmSubsystem arm) {
                arm.setPositionIfOutsideRange();
                if (Radians.of(arm.armInputs.positionRadians)
                        .isNear(
                            arm.targetArmAngle, JsonConstants.armConstants.armHoldAngleTolerance)
                    && arm.holdVoltage != null) {
                  arm.applyHoldVoltage();
                } else {
                  arm.controlToTargetArmAngle();
                }
              }
            });

    testModeState =
        this.stateMachine.registerState(
            new State<ArmSubsystem>() {
              @Override
              public void periodic(StateMachine<ArmSubsystem> stateMachine, ArmSubsystem arm) {
                arm.controlToTargetArmAngle();
              }
            });

    waitForButtonState
        .whenFinished()
        .andWhen(arm -> arm.isInTestMode(), "Should be in test mode")
        .transitionTo(testModeState);

    homingDoneState
        .whenFinished()
        .andWhen(arm -> arm.isInTestMode(), "Should be in test mode")
        .transitionTo(testModeState);

    controlToPositionState
        .when(arm -> arm.isInTestMode(), "Should be in test mode")
        .transitionTo(testModeState);

    testModeState.whenFinished().transitionTo(controlToPositionState);

    waitForButtonState.whenFinished().transitionTo(controlToPositionState);

    waitForButtonState
        .when(
            arm -> DriverStationBackend.isEnabled(),
            "When robot is enabled and button has not been pressed")
        .transitionTo(homingWaitForMovementState);

    homingWaitForMovementState
        .when(arm -> DriverStationBackend.isDisabled(), "When robot is disabled during homing")
        .transitionTo(waitForButtonState);

    homingWaitForMovementState.whenFinished().transitionTo(homingWaitForStopMovingState);

    homingWaitForMovementState
        .whenTimeout(JsonConstants.armConstants.homingTimeoutSeconds)
        .transitionTo(homingDoneState);

    homingWaitForStopMovingState
        .when(arm -> DriverStationBackend.isDisabled(), "When robot is disabled during homing")
        .transitionTo(waitForButtonState);

    homingWaitForStopMovingState.whenFinished().transitionTo(homingDoneState);

    homingDoneState.whenFinished().transitionTo(controlToPositionState);

    this.stateMachine.setState(waitForButtonState);

    StateMachineDump.write("arm", this.stateMachine);

    armKP =
        new Lazy<>(
            () -> new LoggedTunableNumber("ArmTunables/ArmKP", JsonConstants.armConstants.armKP));

    armKI =
        new Lazy<>(
            () -> new LoggedTunableNumber("ArmTunables/ArmKI", JsonConstants.armConstants.armKI));

    armKD =
        new Lazy<>(
            () -> new LoggedTunableNumber("ArmTunables/ArmKD", JsonConstants.armConstants.armKD));

    armKS =
        new Lazy<>(
            () -> new LoggedTunableNumber("ArmTunables/ArmKS", JsonConstants.armConstants.armKS));

    armKV =
        new Lazy<>(
            () -> new LoggedTunableNumber("ArmTunables/ArmKV", JsonConstants.armConstants.armKV));

    armKA =
        new Lazy<>(
            () -> new LoggedTunableNumber("ArmTunables/ArmKA", JsonConstants.armConstants.armKA));

    armKG =
        new Lazy<>(
            () -> new LoggedTunableNumber("ArmTunables/ArmKG", JsonConstants.armConstants.armKG));

    armExpoKV =
        new Lazy<>(
            () ->
                new LoggedTunableNumber(
                    "ArmTunables/ArmExpoKV", JsonConstants.armConstants.armExpoKV));

    armExpoKA =
        new Lazy<>(
            () ->
                new LoggedTunableNumber(
                    "ArmTunables/ArmExpoKA", JsonConstants.armConstants.armExpoKA));

    armTuningSetpointDegrees =
        new Lazy<>(() -> new LoggedTunableNumber("ArmTunables/ArmTuningSetpointDegrees", 0.0));

    armTuningAmps = new Lazy<>(() -> new LoggedTunableNumber("ArmTunables/ArmTuningAmps", 0.0));

    armTuningVolts = new Lazy<>(() -> new LoggedTunableNumber("ArmTunables/ArmTuningVolts", 0.0));
  }

  /**
   * @param angle The angle the arm should be set to
   */
  public void setTargetArmAngle(Angle angle) {
    this.targetArmAngle = angle;
    this.holdVoltage = null;
  }

  public void controlArmMotorIOWithVoltage(Voltage v) {
    armMotorIO.controlOpenLoopVoltage(v);
  }

  /**
   * @return The target angle the arm is currently set to
   */
  public Angle getTargetArmAngle() {
    return this.targetArmAngle;
  }

  /**
   * @return The current angle the arm is at in Radians
   */
  public Angle getCurrentArmAngle() {
    return Radians.of(this.armInputs.positionRadians);
  }

  /** Stow away the arm */
  public void stow() {
    setTargetArmAngle(JsonConstants.armConstants.stowPositionAngle);
  }

  /** Deploy the arm */
  public void deploy() {
    setTargetArmAngle(JsonConstants.armConstants.armPositionAngle);
    holdVoltage = JsonConstants.armConstants.armHoldVoltageWhenStart;
  }

  protected void setPositionIfOutsideRange() {
    if (armInputs.positionRadians < JsonConstants.armConstants.minArmAngle.in(Radians) - 0.05) {
      armMotorIO.setCurrentPosition(JsonConstants.armConstants.minArmAngle);
    } else if (armInputs.positionRadians
        > JsonConstants.armConstants.maxArmAngle.in(Radians) + 0.05) {
      armMotorIO.setCurrentPosition(JsonConstants.armConstants.maxArmAngle);
    }
  }

  // TODO: This might not work
  protected void applyHoldVoltage() {
    armMotorIO.controlOpenLoopVoltage(holdVoltage);
  }

  protected void controlToTargetArmAngle() {
    armMotorIO.controlToPositionUnprofiled(this.targetArmAngle);
  }

  /** Switch Test Mode on if it is off and off if it is on */
  public void changeTestMode() {
    this.shouldBeInTestMode = !this.shouldBeInTestMode;
  }

  /**
   * @return a boolean of if we are in test mode
   */
  public boolean isInTestMode() {
    return this.shouldBeInTestMode;
  }

  @Override
  public void monitoredPeriodic() {
    armMotorIO.updateInputs(armInputs);

    Logger.processInputs("Arm/Inputs", armInputs);
    Logger.recordOutput("Arm/State", this.stateMachine.getCurrentState().getName());
    Logger.recordOutput("ArmTunables/ArmKP", armKP.get());
    Logger.recordOutput("ArmTunables/ArmKI", armKI.get());
    Logger.recordOutput("ArmTunables/ArmKD", armKD.get());
    Logger.recordOutput("ArmTunables/ArmKS", armKS.get());
    Logger.recordOutput("ArmTunables/ArmKV", armKV.get());
    Logger.recordOutput("ArmTunables/ArmKA", armKA.get());
    Logger.recordOutput("ArmTunables/ArmKG", armKG.get());
    Logger.recordOutput("ArmTunables/ArmExpoKV", armExpoKV.get());
    Logger.recordOutput("ArmTunables/ArmExpoKA", armExpoKA.get());
    Logger.recordOutput("ArmTunables/ArmTuningSetpointDegrees", armTuningSetpointDegrees.get());
    Logger.recordOutput("ArmTunables/ArmTuningAmps", armTuningAmps.get());
    Logger.recordOutput("ArmTunables/ArmTuningVolts", armTuningVolts.get());
    this.stateMachine.periodic();
  }

  // TODO: implement
  public void testPeriodic() {
    Logger.recordOutput("ArmTunables/ArmKP", armKP.get());
    Logger.recordOutput("ArmTunables/ArmKI", armKI.get());
    Logger.recordOutput("ArmTunables/ArmKD", armKD.get());
    Logger.recordOutput("ArmTunables/ArmKS", armKS.get());
    Logger.recordOutput("ArmTunables/ArmKV", armKV.get());
    Logger.recordOutput("ArmTunables/ArmKA", armKA.get());
    Logger.recordOutput("ArmTunables/ArmKG", armKG.get());
    Logger.recordOutput("ArmTunables/ArmExpoKV", armExpoKV.get());
    Logger.recordOutput("ArmTunables/ArmExpoKA", armExpoKA.get());
    Logger.recordOutput("ArmTunables/ArmTuningSetpointDegrees", armTuningSetpointDegrees.get());
    Logger.recordOutput("ArmTunables/ArmTuningAmps", armTuningAmps.get());
    Logger.recordOutput("ArmTunables/ArmTuningVolts", armTuningVolts.get());
  }
}
