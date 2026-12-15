package frc.robot.subsystems.topdeck.elevator;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.ForwardLimitSourceValue;
import com.ctre.phoenix6.signals.ForwardLimitTypeValue;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.ReverseLimitSourceValue;
import com.ctre.phoenix6.signals.ReverseLimitTypeValue;

/** Phoenix 6 implementation for the elevator's leader and follower motors. */
public class ElevatorIOTalonFX implements ElevatorIO {
  private static final double REDUCED_SPEED_ROTATIONS_PER_SECOND = 2.5;
  private static final double NORMAL_SPEED_ROTATIONS_PER_SECOND = 10.0;

  private final TalonFX leader = new TalonFX(1, new CANBus("rio"));
  private final TalonFX follower = new TalonFX(2, new CANBus("rio"));
  private final MotionMagicVoltage positionRequest = new MotionMagicVoltage(0);
  private final DutyCycleOut openLoopRequest = new DutyCycleOut(0);
  private boolean reducedSpeedEnabled;

  public ElevatorIOTalonFX() {
    var config = new TalonFXConfiguration();
    config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    config.CurrentLimits.StatorCurrentLimit = 120;
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.Slot0.kP = 8;
    config.Slot0.kS = 0.2;
    config.Slot0.kA = 0.018;
    config.Slot0.kG = 1;
    config.Slot0.GravityType = GravityTypeValue.Elevator_Static;
    config.Feedback.SensorToMechanismRatio = 6;
    config.HardwareLimitSwitch.ForwardLimitEnable = true;
    config.HardwareLimitSwitch.ForwardLimitSource = ForwardLimitSourceValue.LimitSwitchPin;
    config.HardwareLimitSwitch.ForwardLimitType = ForwardLimitTypeValue.NormallyOpen;
    config.HardwareLimitSwitch.ReverseLimitEnable = true;
    config.HardwareLimitSwitch.ReverseLimitSource = ReverseLimitSourceValue.LimitSwitchPin;
    config.HardwareLimitSwitch.ReverseLimitType = ReverseLimitTypeValue.NormallyOpen;
    config.MotionMagic.MotionMagicCruiseVelocity = NORMAL_SPEED_ROTATIONS_PER_SECOND;
    config.MotionMagic.MotionMagicAcceleration = 66;
    for (int i = 0; i < 2; i++) {
      if (leader.getConfigurator().apply(config).isOK()) break;
    }
    follower.getConfigurator().apply(config);
    follower.setControl(new Follower(leader.getDeviceID(), MotorAlignmentValue.Aligned));
  }

  @Override
  public void updateInputs(ElevatorIOInputs inputs) {
    var position = leader.getPosition(false);
    var velocity = leader.getVelocity(false);
    var current = leader.getTorqueCurrent(false);
    var voltage = leader.getMotorVoltage(false);
    BaseStatusSignal.refreshAll(position, velocity, current, voltage);
    inputs.motorConnected = position.getStatus().isOK();
    // The mechanism's logical convention is positive upward; this motor reports upward as negative.
    inputs.positionRotations = -position.getValueAsDouble();
    inputs.velocityRotationsPerSecond = -velocity.getValueAsDouble();
    inputs.torqueCurrentAmps = current.getValueAsDouble();
    inputs.appliedVolts = voltage.getValueAsDouble();

    boolean reduceSpeed = inputs.positionRotations < 1.0;
    if (reduceSpeed != reducedSpeedEnabled) {
      reducedSpeedEnabled = reduceSpeed;
      var motionMagic = new TalonFXConfiguration().MotionMagic;
      motionMagic.MotionMagicCruiseVelocity =
          reduceSpeed ? REDUCED_SPEED_ROTATIONS_PER_SECOND : NORMAL_SPEED_ROTATIONS_PER_SECOND;
      leader.getConfigurator().apply(motionMagic);
    }
  }

  @Override
  public void setPosition(double rotations) {
    leader.setControl(positionRequest.withPosition(-rotations));
  }

  @Override
  public void setOpenLoop(double output) {
    leader.setControl(openLoopRequest.withOutput(output));
  }

  @Override
  public void zeroPosition() {
    leader.setPosition(0);
    follower.setPosition(0);
  }
}
