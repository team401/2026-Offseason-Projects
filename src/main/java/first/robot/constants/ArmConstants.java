package first.robot.constants;

import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Time;
import org.wpilib.units.measure.Voltage;

public class ArmConstants {
    public Double armKP = 0.0;
    public Double armKI = 0.0;
    public Double armKD = 0.0;
    public Double armKS = 0.0;
    public Double armKV = 0.0;
    public Double armKA = 0.0;
    public Double armKG = 0.0;

    public Double armExpoKV = 0.0;
    public Double armExpoKA = 0.0;

    public Voltage homingVoltage = Volts.of(0.0);
    public Voltage armHoldVoltageWhenStart = Volts.of(0.0);

    public AngularVelocity homingMovementThreshold = RadiansPerSecond.of(0.0);
    public Angle minArmAngle = Radians.of(0.0);
    public Angle maxArmAngle = Radians.of(2*Math.PI);
    public Angle armHoldAngleTolerance = Radians.of(0.0);
    public Time homingTimeoutSeconds = Seconds.of(0.0);
    public Angle stowPositionAngle = Radians.of(0.0);
    public Angle armPositionAngle = Radians.of(0.0);
}
