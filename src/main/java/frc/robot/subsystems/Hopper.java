// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.HopperConstants;
import frc.robot.Constants.SimConstants;
import frc.robot.utils.simulation.TalonFXSimMotor;
import com.ctre.phoenix6.Utils;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public class Hopper extends SubsystemBase {
  /** Creates a new Hopper. */
  //][\private TalonFX extender = new TalonFX(HopperConstants.Extender_Motor_ID);
  private TalonFX hopper = new TalonFX(HopperConstants.Hopper_Motor_ID);
  private TalonFX towerHopper = new TalonFX(HopperConstants.Tower_Hopper_ID);
  private TalonFX towerHopperTwo = new TalonFX(HopperConstants.Tower_Hopper_Two_ID);

  private final TalonFXSimMotor[] simMotors;

  public Hopper() {
    TalonFXConfiguration towerHopperConfigs = new TalonFXConfiguration();
    towerHopperConfigs.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    towerHopperConfigs.CurrentLimits.StatorCurrentLimitEnable = true;
    towerHopperConfigs.CurrentLimits.StatorCurrentLimit = 70;//100  80

    towerHopperConfigs.CurrentLimits.SupplyCurrentLimitEnable = true;
    towerHopperConfigs.CurrentLimits.SupplyCurrentLimit = 30;//60  40

    towerHopper.getConfigurator().apply(towerHopperConfigs);
    towerHopperTwo.getConfigurator().apply(towerHopperConfigs);


    TalonFXConfiguration config = new TalonFXConfiguration();
    config.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.StatorCurrentLimit = 70;//100  80

    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = 30;//60  40
    var slot0Configs = config.Slot0;
    slot0Configs.kS = 0.24; // add 0.24 V to overcome friction
    slot0Configs.kV = 0.12; // apply 12 V for a target velocity of 100 rps
    // PID runs on position
    slot0Configs.kP = 2; //4.8
    slot0Configs.kI = 0;
    slot0Configs.kD = 0.1;
    hopper.getConfigurator().apply(slot0Configs); 
    hopper.getConfigurator().apply(config);
    towerHopper.getConfigurator().apply(config);
    towerHopperTwo.getConfigurator().apply(config);
    simMotors = Utils.isSimulation() ? new TalonFXSimMotor[] {
        new TalonFXSimMotor(hopper, 0.12, 0.24, 0.015),
        new TalonFXSimMotor(towerHopper, 0.12, 0.24, 0.015),
        new TalonFXSimMotor(towerHopperTwo, 0.12, 0.24, 0.015)
    } : new TalonFXSimMotor[0];
  }

  private double demand;

  public boolean isFeeding() {
    return edu.wpi.first.wpilibj.DriverStation.isEnabled() && demand > 0.05;
  }

  public double getDemand() {
    return demand;
  }

  public void runHopper(double speed) {
    demand = edu.wpi.first.math.MathUtil.clamp(speed, -1, 1);
    hopper.set(speed);
    towerHopper.set(speed + 0.05);
    towerHopperTwo.set(-(speed + 0.05));
  }
  public void stopHopper() {
    demand = 0;
    hopper.set(0);
    towerHopper.set(0);
    towerHopperTwo.set(0);
  }

  public void resetSimulation() {
    stopHopper();
    for (TalonFXSimMotor motor : simMotors) motor.reset();
  }

  @Override
  public void simulationPeriodic() {
    for (TalonFXSimMotor motor : simMotors) motor.update(SimConstants.kPeriodSec);
    SmartDashboard.putNumber("Sim/Hopper/Demand", demand);
    SmartDashboard.putNumber("Sim/Hopper/VelocityRPS", hopper.getVelocity().getValueAsDouble());
  }
}
