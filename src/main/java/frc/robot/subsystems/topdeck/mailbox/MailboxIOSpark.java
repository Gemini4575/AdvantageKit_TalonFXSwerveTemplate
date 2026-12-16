package frc.robot.subsystems.topdeck.mailbox;

import static frc.robot.Constants.MailboxConstants.*;
import static frc.robot.util.SparkUtil.tryUntilOk;

import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import frc.robot.Constants.States;

/** Spark MAX implementation for the mailbox's three NEO motors. */
public class MailboxIOSpark implements MailboxIO {
  private final SparkMax rollerOne = new SparkMax(ROLLER_ONE_CAN_ID, MotorType.kBrushless);
  private final SparkMax rollerTwo = new SparkMax(ROLLER_TWO_CAN_ID, MotorType.kBrushless);
  private final SparkMax positionMotor = new SparkMax(POSITION_MOTOR_CAN_ID, MotorType.kBrushless);
  @SuppressWarnings("unused")
  private final SparkClosedLoopController positionController =
      positionMotor.getClosedLoopController();

  public MailboxIOSpark() {
    var rollerConfig = new SparkMaxConfig();
    rollerConfig
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(CURRENT_LIMIT_AMPS)
        .voltageCompensation(12.0);
    configure(rollerOne, rollerConfig);
    configure(rollerTwo, rollerConfig);

    var positionConfig = new SparkMaxConfig();
    positionConfig
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(CURRENT_LIMIT_AMPS)
        .voltageCompensation(12.0);
    positionConfig.closedLoop.pid(POSITION_KP, 0.0, 0.0);
    configure(positionMotor, positionConfig);
    positionMotor.getEncoder().setPosition(0.0);
  }

  private static void configure(SparkMax motor, SparkMaxConfig config) {
    tryUntilOk(
        motor,
        5,
        () ->
            motor.configure(
                config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));
  }

  @Override
  public void updateInputs(MailboxIOInputs inputs) {
    inputs.rollerOneConnected = rollerOne.getLastError() == REVLibError.kOk;
    inputs.rollerTwoConnected = rollerTwo.getLastError() == REVLibError.kOk;
    inputs.positionMotorConnected = positionMotor.getLastError() == REVLibError.kOk;
    inputs.rollerOneAppliedVolts = rollerOne.getAppliedOutput() * rollerOne.getBusVoltage();
    inputs.rollerTwoAppliedVolts = rollerTwo.getAppliedOutput() * rollerTwo.getBusVoltage();
    inputs.positionRotations = positionMotor.getEncoder().getPosition();
    inputs.positionAppliedVolts = positionMotor.getAppliedOutput() * positionMotor.getBusVoltage();
  }

  @Override
  public void setRollerOne(double output) {
    rollerOne.set(output);
  }

  @Override
  public void setRollerTwo(double output) {
    rollerTwo.set(output);
  }

  @Override
  public boolean setMailboxOpenLoopUntilSetpointDown() {
    positionMotor.set(0.125);
    if (positionMotor.getEncoder().getPosition() >= POSITION_TWO_ROTATIONS) {
      stopPositionMotor();
      States.MAILBOX_OPEN = true;
    }

    return positionMotor.getEncoder().getPosition() >= POSITION_TWO_ROTATIONS;
  }

  @Override
  public boolean setMailboxOpenLoopUntilSetpointUp() {
    positionMotor.set(-0.125);
    if (positionMotor.getEncoder().getPosition() <= POSITION_ONE_ROTATIONS) {
      stopPositionMotor();
      States.MAILBOX_OPEN = false;
    }
    return positionMotor.getEncoder().getPosition() <= POSITION_ONE_ROTATIONS;
  }

  @Override
  public void stopPositionMotor() {
    positionMotor.set(0.0);
  }

  @Override
  public void runPositionMotor(double speed) {
    positionMotor.set(speed);
  }
}
