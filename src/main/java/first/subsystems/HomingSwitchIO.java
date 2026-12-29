package first.subsystems;

import coppercore.wpilib_interface.subsystems.dio_switch.DigitalInputIO;

public interface HomingSwitchIO extends DigitalInputIO {
  public void pullupOutput();

  public void pulldownOutput();
}
