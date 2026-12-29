package first.subsystems;

import coppercore.wpilib_interface.tuning.TestModeDescription;

public enum ArmTestMode implements TestModeDescription {
  // Arm-related test modes
  ArmVoltageTuning("Voltage"),
  ArmCurrentTuning("Current"),
  ArmClosedLoopTuning("Closed Loop"),
  ArmPhoenixTuning("Phoenix"),
  None("None");

  private final String description;

  ArmTestMode(String description) {
    this.description = description;
  }

  @Override
  public String getDescription() {
    return this.description;
  }
}
