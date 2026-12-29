package first.robot;

import static org.wpilib.units.Units.Radians;

import coppercore.metadata.CopperCoreMetadata;
import coppercore.monitors.TotalCurrentCalculator;
import coppercore.parameter_tools.json.JSONHandler;
import first.robot.Constants.Mode;
import first.robot.DependencyOrderedExecutor.ActionKey;
import first.robot.constants.JsonConstants;
import first.subsystems.ArmSubsystem;
import first.subsystems.HomingSwitch;
import first.subsystems.InitSubsystems;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.system.RobotController;
import org.wpilib.units.measure.Angle;

public class RobotContainer {
  private final DependencyOrderedExecutor dependencyOrderedExecutor;

  // Subsystems

  private final Optional<ArmSubsystem> armSubsystem;

  // Since the RobotContainer doesn't really need a reference to any subsystem except for drive,
  // their references are stored in the CoordinationLayer instead

  private final CoordinationLayer coordinationLayer;

  // JSON jsonHandler
  private JSONHandler jsonHandler;

  public static final ActionKey RUN_COMMAND_SCHEDULER = new ActionKey("CommandScheduler::run");

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    CopperCoreMetadata.printInfo();

    jsonHandler = JsonConstants.loadConstants();
    JsonConstants.featureFlags.logFlags();

    dependencyOrderedExecutor = new DependencyOrderedExecutor();
    dependencyOrderedExecutor.registerAction(
        RUN_COMMAND_SCHEDULER, CommandScheduler.getInstance()::run);
    dependencyOrderedExecutor.addDependencies(
        RUN_COMMAND_SCHEDULER, CoordinationLayer.COORDINATE_ROBOT_ACTIONS);

    coordinationLayer = new CoordinationLayer(dependencyOrderedExecutor);

    if (JsonConstants.featureFlags.useArmProject) {
      ArmSubsystem armSubsystem = InitSubsystems.initArmSubsystem();
      coordinationLayer.setArm(armSubsystem);
      dependencyOrderedExecutor.addDependencies(
          RUN_COMMAND_SCHEDULER, CoordinationLayer.UPDATE_ARM_DEPENDENCIES);
      this.armSubsystem = Optional.of(armSubsystem);
    } else {
      this.armSubsystem = Optional.empty();
    }

    if (JsonConstants.featureFlags.useHomingSwitch) {
      HomingSwitch homingSwitch = InitSubsystems.initHomingSwitch(dependencyOrderedExecutor);
      coordinationLayer.setHomingSwitch(homingSwitch);
    }

    dependencyOrderedExecutor.finalizeSchedule();

    if (Constants.currentMode == Mode.REPLAY) {
      TotalCurrentCalculator.enable();
    }
  }

  public void updateRobotModel() {
    Angle armAngle =
        coordinationLayer.getArm().map(ArmSubsystem::getCurrentArmAngle).orElse(Radians.zero());

    var armOffsetFromReferencePoint = new Transform3d(0, 0, 0, new Rotation3d(0, 0, 0));

    // The order of these components are described in
    // advantagekit_config/Robot_401_2026/reference.txt
    Logger.recordOutput(
        "componentPositions",
        new Pose3d[] {
          // Intake
          new Pose3d(
                  new Translation3d(0.35, 0.0, 0.0), new Rotation3d(Math.PI / 2, 0.0, -Math.PI / 2))
              .plus(armOffsetFromReferencePoint)
              .plus(new Transform3d(0, 0, 0, new Rotation3d(armAngle.in(Radians), 0, 0)))
              .plus(armOffsetFromReferencePoint.inverse()),
        });
  }

  /*
   * Process any pending HTTP requests from the tuning server
   * Calling this method in periodic ensures that the updates to the JSONConstants
   * objects are done within the context of the robot main thread, thus avoiding
   * race conditions.
   */
  void processHTTPRequests() {
    if (JsonConstants.featureFlags.useTuningServer) {
      long startTimeUs = RobotController.getTime();

      jsonHandler.drainQueuedHttpActions();

      long endTimeUs = RobotController.getTime();
      if (JsonConstants.featureFlags.logPeriodicTiming) {
        Logger.recordOutput("PeriodicTime/httpRequestsMs", (endTimeUs - startTimeUs) / 1000.0);
      }
    }
  }

  /**
   * Get the DependencyOrderedExecutor instance used by the RobotContainer and all subsystems
   *
   * <p>This method exists so that Robot can access the DOE in its periodic method
   *
   * @return The DependencyOrderedExecutor instance
   */
  public DependencyOrderedExecutor getDependencyOrderedExecutor() {
    return dependencyOrderedExecutor;
  }
}
