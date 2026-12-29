package first.subsystems;

import coppercore.wpilib_interface.subsystems.configs.CANDeviceID;
import coppercore.wpilib_interface.subsystems.configs.MechanismConfig;
import coppercore.wpilib_interface.subsystems.motors.MotorIOReplay;
import coppercore.wpilib_interface.subsystems.motors.talonfx.MotorIOTalonFX;
import coppercore.wpilib_interface.subsystems.motors.talonfx.MotorIOTalonFXSim;
import first.robot.DependencyOrderedExecutor;
import first.robot.constants.JsonConstants;

public class InitSubsystems {
  public static ArmSubsystem initArmSubsystem() {
    switch (Constants.currentMode) {
      case REAL:
        // Real robot, instantiate hardware IO implementations
        return new ArmSubsystem(
            MotorIOTalonFX.newLeader(
                JsonConstants.armConstants.buildMechanismConfig(),
                JsonConstants.armConstants.buildTalonFXMotorConfig()));
      case SIM:
        // Sim robot, instantiate physics sim IO implementations
        MechanismConfig armConfig = JsonConstants.armConstants.buildMechanismConfig();

        return new ArmSubsystem(
            MotorIOTalonFXSim.newLeader(
                armConfig,
                JsonConstants.armConstants.buildTalonFXMotorConfig(),
                JsonConstants.armConstants.buildSim()));

      case REPLAY:
        return new ArmSubsystem(new MotorIOReplay());

      default:
        // Replayed robot, disable IO implementations
        return new ArmSubsystem(new MotorIOReplay());
    }
  }

  public static HomingSwitch initHomingSwitch(DependencyOrderedExecutor dependencyOrderedExecutor) {
    switch (Constants.currentMode) {
      case REAL:
        // Real robot, instantiate hardware IO implementations
        return new HomingSwitch(
            dependencyOrderedExecutor,
            new HomingSwitchIOReal(
                new CANDeviceID(JsonConstants.robotInfo.CANBus, 30), // TODO: TEMP
                JsonConstants.robotInfo.buildHomingSwitchConfig(),
                JsonConstants.robotInfo.homingSwitchInputSignal,
                JsonConstants.robotInfo.homingSwitchOutputSignal));
      case SIM:
        // Sim robot, instantiate physics sim IO implementations
        return new HomingSwitch(
            dependencyOrderedExecutor,
            new HomingSwitchIOSimNT(
                new CANDeviceID(JsonConstants.robotInfo.CANBus, 30), // TODO: TEMP
                JsonConstants.robotInfo.buildHomingSwitchConfig(),
                JsonConstants.robotInfo.homingSwitchInputSignal,
                JsonConstants.robotInfo.homingSwitchOutputSignal,
                "HomingSwitchSim/isOpen",
                false));
      case REPLAY:
        // Replayed robot, disable IO implementations
        return new HomingSwitch(dependencyOrderedExecutor, new HomingSwitchIOReplay());
      default:
        throw new UnsupportedOperationException("Unsupported mode " + Constants.currentMode);
    }
  }
}
