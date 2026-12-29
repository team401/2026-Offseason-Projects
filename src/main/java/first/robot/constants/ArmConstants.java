package first.robot.constants;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import coppercore.wpilib_interface.subsystems.configs.CANDeviceID;
import coppercore.wpilib_interface.subsystems.configs.MechanismConfig;
import coppercore.wpilib_interface.subsystems.configs.MechanismConfig.GravityFeedforwardType;
import coppercore.wpilib_interface.subsystems.sim.ArmSimAdapter;
import coppercore.wpilib_interface.subsystems.sim.CoppercoreSimAdapter;
import coppercore.wpilib_interface.tuning.PIDGains;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.SingleJointedArmSim;
import org.wpilib.units.Units;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.MomentOfInertia;
import org.wpilib.units.measure.Time;
import org.wpilib.units.measure.Voltage;

public class ArmConstants {

  public Double armReduction = 1.0; // TODO: temp value
  public Distance armLength = Meters.of(0.5); // TODO: temp value

  public MomentOfInertia armInertia = Units.KilogramSquareMeters.of(0.05); // TODO: temp value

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
  public Angle maxArmAngle = Radians.of(2 * Math.PI);
  public Angle armStartingAngle = Radians.of(0.0);
  public Angle armHoldAngleTolerance = Radians.of(0.0);
  public Time homingTimeoutSeconds = Seconds.of(0.0);
  public Angle stowPositionAngle = Radians.of(0.0);
  public Angle armPositionAngle = Radians.of(0.0);

  public Current armSupplyCurrentLimit = Amps.of(40.0); // TODO: temp value
  public Current armStatorCurrentLimit = Amps.of(60.0); // TODO: temp value

  public PIDGains armPIDGains = PIDGains.kPID(0.5, 0.0, 0.1); // TODO: temp value

  public MechanismConfig buildMechanismConfig() {
    return MechanismConfig.builder()
        .withName("Arm")
        .withGravityFeedforwardType(GravityFeedforwardType.COSINE_ARM)
        .withEncoderToMechanismRatio(1.0) // TODO: temp value
        .withLeadMotorId(
            new CANDeviceID(
                JsonConstants.robotInfo.CANBus, JsonConstants.canBusAssignment.armMotorID))
        .build();
  }

  public TalonFXConfiguration buildTalonFXMotorConfig() {
    TalonFXConfiguration config =
        new TalonFXConfiguration()
            .withMotorOutput(new MotorOutputConfigs().withNeutralMode(NeutralModeValue.Coast))
            .withCurrentLimits(
                new CurrentLimitsConfigs()
                    .withSupplyCurrentLimit(armSupplyCurrentLimit)
                    .withSupplyCurrentLimitEnable(true)
                    .withStatorCurrentLimit(armStatorCurrentLimit)
                    .withStatorCurrentLimitEnable(true))
            .withSlot0(
                armPIDGains
                    .toSlot0Config()
                    .withGravityType(GravityTypeValue.Arm_Cosine)
                    .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseClosedLoopSign))
            .withFeedback(
                new FeedbackConfigs()
                    .withFeedbackSensorSource(FeedbackSensorSourceValue.RotorSensor)
                    .withSensorToMechanismRatio(armReduction));
    // Configure motor settings here
    return config;
  }

  public CoppercoreSimAdapter buildSim() {
    return new ArmSimAdapter(
        buildMechanismConfig(),
        new SingleJointedArmSim(
            DCMotor.getKrakenX60Foc(1),
            armReduction,
            armInertia.in(Units.KilogramSquareMeters),
            armLength.in(Meters),
            minArmAngle.in(Radians),
            maxArmAngle.in(Radians),
            true,
            armStartingAngle.in(Radians)));
  }
}
