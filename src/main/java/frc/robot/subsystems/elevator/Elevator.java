// Copyright (c) 2025 FRC 9785
// https://github.com/tonytigr/reefscape
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems.elevator;

import static frc.robot.util.PhoenixUtil.tryUntilOk;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.SuperStructureState;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.Logger;

public class Elevator extends SubsystemBase {
  public static final double ELEVATOR_GEAR_REDUCTION = 6.0;
  public static final double ELEVATOR_SPROCKET_PERIMETER =
      Units.inchesToMeters(5.5) * 100; // inches
  private static final double POS_SWITCH_THRESHOLD = 2;
  public static final double minHeight = -3;
  public static final double maxHeight = 81.5;

  double targetHeight = SuperStructureState.SOURCE_HEIGHT;

  // Hardware
  private final TalonFX talon;
  private final TalonFX followerTalon;
  TalonFXConfiguration armTalonConfig = new TalonFXConfiguration();

  PositionVoltage pPos = new PositionVoltage(0);
  MotionMagicVoltage pMmPos = new MotionMagicVoltage(0);

  @AutoLog
  public static class ElevatorIOInputs {
    public boolean motorConnected = true;
    public double motorPosition = 0;
    public double targetHeight = 0;
    public double elevatorHeight = 0;
  }

  private final ElevatorIOInputsAutoLogged inputs = new ElevatorIOInputsAutoLogged();
  public boolean endgame = false;

  public Elevator() {
    talon = new TalonFX(11, "*");
    followerTalon = new TalonFX(15, "*");
    followerTalon.setControl(new Follower(talon.getDeviceID(), false));

    // Configure motor
    armTalonConfig.CurrentLimits.SupplyCurrentLimit = 40.0;
    armTalonConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
    armTalonConfig.CurrentLimits.StatorCurrentLimit = 80;
    armTalonConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    armTalonConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    armTalonConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    armTalonConfig.Feedback.RotorToSensorRatio = 1; // ELEVATOR_GEAR_REDUCTION
    armTalonConfig.Feedback.SensorToMechanismRatio = ELEVATOR_GEAR_REDUCTION;

    // Move the arm
    armTalonConfig.Slot0.GravityType = GravityTypeValue.Elevator_Static;
    armTalonConfig.Slot0.kG = 0.3; // 0.35; // 0.35; // to hold the arm weight
    armTalonConfig.Slot0.kP = 25; // 40; // 60; // 100; // adjust PID
    armTalonConfig.Slot0.kI = 0;
    armTalonConfig.Slot0.kD = 0;
    armTalonConfig.Slot0.kS = 0;
    armTalonConfig.Slot0.kV = 0.17; // 10; // 8.3; // move velocity
    armTalonConfig.Slot0.kA = 0; // 0.2; // move accerleration

    armTalonConfig.MotionMagic.MotionMagicCruiseVelocity = 150; // 1.0; // 0.5;
    armTalonConfig.MotionMagic.MotionMagicAcceleration = 14; // 2; // 1.0;
    armTalonConfig.MotionMagic.MotionMagicJerk = 140; // 10; // 10;

    pMmPos.Slot = 0;
    pMmPos.EnableFOC = true;
    pPos.Slot = 1;
    pPos.EnableFOC = true;
    // Set up armTalonConfig
    tryUntilOk(5, () -> talon.getConfigurator().apply(armTalonConfig, 0.25));

    talon.setPosition(0);
    followerTalon.setPosition(0);
    // ParentDevice.optimizeBusUtilizationForAll(talon);
  }

  public void setVoltage(double voltage) {
    // Set the power to the main motor
    talon.setControl(new VoltageOut(voltage));
  }

  // Periodic method called in every cycle (e.g., 20ms)
  @Override
  public void periodic() {
    inputs.motorConnected = talon.isConnected();
    inputs.motorPosition = talon.getPosition().getValueAsDouble();
    inputs.targetHeight = targetHeight;
    inputs.elevatorHeight = inputs.motorPosition * ELEVATOR_SPROCKET_PERIMETER;

    Logger.processInputs("Elevator", inputs);

    if (endgame) { // } && Math.abs(targetHeight - inputs.elevatorHeight) < POS_SWITCH_THRESHOLD) {

      // setVoltage(-12);
      if (armTalonConfig.MotionMagic.MotionMagicCruiseVelocity != 10) {
        armTalonConfig.MotionMagic.MotionMagicCruiseVelocity = 10;
        tryUntilOk(5, () -> talon.getConfigurator().apply(armTalonConfig, 0.25));
      }
      talon.setControl(pMmPos.withPosition(targetHeight / ELEVATOR_SPROCKET_PERIMETER));
    } else {
      if (armTalonConfig.MotionMagic.MotionMagicCruiseVelocity != 150) {
        armTalonConfig.MotionMagic.MotionMagicCruiseVelocity = 150;
        tryUntilOk(5, () -> talon.getConfigurator().apply(armTalonConfig, 0.25));
      }
      talon.setControl(pMmPos.withPosition(targetHeight / ELEVATOR_SPROCKET_PERIMETER));
    }
    // }

    if (DriverStation.isDisabled()) {
      talon.setControl(new NeutralOut());
    }
  }

  public void resetPosition() {
    // Reset the encoder to the specified position
    talon.setPosition(0);
  }

  public void setElevatorHeight(double setPointHeight) {

    targetHeight = MathUtil.clamp(setPointHeight, minHeight, maxHeight);
  }

  // check if elevator gets into safety zone, so wrist can be put down
  public BooleanSupplier isDone(double distanceCM) {
    boolean flag = Math.abs(targetHeight - inputs.elevatorHeight) < distanceCM;
    return () -> flag;
  }
}
