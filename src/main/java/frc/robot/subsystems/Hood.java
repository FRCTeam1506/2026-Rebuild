// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Radians;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.HoodConstants;
import frc.robot.Constants.SimConstants;

public class Hood extends SubsystemBase {
  /*
   * ---- Simulation-only model (no hardware is created or driven; real-robot methods stay no-ops) ----
   * Position is in the same units as HoodConstants.Hood_Min/Max_Position and moves at a finite
   * speed (SimConstants.kHoodSpeedUnitsPerSec at full duty / while position-seeking).
   * Holds position when disabled.
   */
  private double m_simPos = HoodConstants.Hood_Min_Position;
  private double m_simTarget = HoodConstants.Hood_Min_Position;
  private double m_simDuty = 0.0;                    // open-loop duty, clamped [-1, 1]
  private boolean m_simPositionControl = false;      // true while seeking m_simTarget

  // DigitalInput limitSwitch = new DigitalInput(HoodConstants.Hood_Limit_Switch_Port);

  // private TalonFX hood = new TalonFX(HoodConstants.Hood_ID);

  // final MotionMagicVoltage m_motmag = new MotionMagicVoltage(0);
  /** Creates a new Hood. */
  public Hood() {
    // TalonFXConfiguration hoodConfigs = new TalonFXConfiguration();
    // //hoodConfigs.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    // hoodConfigs.CurrentLimits.StatorCurrentLimitEnable = true;
    // hoodConfigs.CurrentLimits.StatorCurrentLimit = 70;

    // hoodConfigs.CurrentLimits.SupplyCurrentLimitEnable = true;
    // hoodConfigs.CurrentLimits.SupplyCurrentLimit = 30;

    // var motionMagicConfigs = hoodConfigs.MotionMagic;
    // motionMagicConfigs.MotionMagicCruiseVelocity = 220; // 80 rps cruise velocity //60 rps gets to L4 in 1.92s //100 //160 //220 before 3/20 bc elevator maltensioned //220 FRCC
    // motionMagicConfigs.MotionMagicAcceleration = 260; // 160 rps/s acceleration (0.5 seconds) //220
    // motionMagicConfigs.MotionMagicJerk = 3200; // 1600 rps/s^2 jerk (0.1 seconds)

    // var slot0Configs = hoodConfigs.Slot0;
    // slot0Configs.kS = 0.24; // add 0.24 V to overcome friction
    // slot0Configs.kV = 0.12; // apply 12 V for a target velocity of 100 rps
    // // PID runs on position
    // slot0Configs.kP = 2; //4.8
    // slot0Configs.kI = 0;
    // slot0Configs.kD = 0.1;
    // hood.getConfigurator().apply(slot0Configs); 
    // hood.getConfigurator().apply(hoodConfigs);
    // hood.getConfigurator().apply(motionMagicConfigs);

    // m_motmag.EnableFOC = true;
  }

  public void moveHood(double position) {
    // if(position > HoodConstants.Hood_Max_Position) {
    //   position = HoodConstants.Hood_Max_Position;
    // }
    // if(position < HoodConstants.Hood_Min_Position) {
    //   position = HoodConstants.Hood_Min_Position;
    // }
    //hood.setControl(m_motmag.withPosition(position));
    if (!RobotBase.isSimulation()) return;
    m_simTarget = clampPosition(position);
    m_simPositionControl = true;
    m_simDuty = 0.0;
  }

  public void hoodUp() {
    //HoodConstants.Tuner_Hood_Pos += 1;


    //hood.setControl(m_motmag.withPosition(HoodConstants.Tuner_Hood_Pos));
    if (!RobotBase.isSimulation()) return;
    HoodConstants.Tuner_Hood_Pos = clampPosition(HoodConstants.Tuner_Hood_Pos + 1);
    moveHood(HoodConstants.Tuner_Hood_Pos);
  }
  public void hoodDown() {
    //HoodConstants.Tuner_Hood_Pos -= 1;


    //hood.setControl(m_motmag.withPosition(HoodConstants.Tuner_Hood_Pos));
    if (!RobotBase.isSimulation()) return;
    HoodConstants.Tuner_Hood_Pos = clampPosition(HoodConstants.Tuner_Hood_Pos - 1);
    moveHood(HoodConstants.Tuner_Hood_Pos);
  }

  public void hoodUpPower() {
    //hood.set(0.1);


    //hood.setControl(m_motmag.withPosition(HoodConstants.Tuner_Hood_Pos));
    setSimDuty(0.1);
  }
  public void hoodDownPower() {
    //hood.set(-0.1);


    //hood.setControl(m_motmag.withPosition(HoodConstants.Tuner_Hood_Pos));
    setSimDuty(-0.1);
  }

  public void stopHood() {
    //hood.set(0);
    // Sim: hold the current position.
    setSimDuty(0.0);
  }

  /** Sim only: open-loop duty (note: 0.1 duty moves at 10% of kHoodSpeedUnitsPerSec). */
  private void setSimDuty(double duty) {
    if (!RobotBase.isSimulation()) return;
    m_simDuty = MathUtil.clamp(duty, -1.0, 1.0);
    m_simPositionControl = false;
  }

  private static double clampPosition(double position) {
    if (Double.isNaN(position)) return HoodConstants.Hood_Min_Position;
    return MathUtil.clamp(position, HoodConstants.Hood_Min_Position, HoodConstants.Hood_Max_Position);
  }

  /** Steps the simulated hood on the fixed 20 ms robot loop and publishes telemetry. */
  @Override
  public void simulationPeriodic() {
    double maxStep = SimConstants.kHoodSpeedUnitsPerSec * SimConstants.kPeriodSec;
    double step;
    if (m_simPositionControl) {
      step = MathUtil.clamp(m_simTarget - m_simPos, -maxStep, maxStep);
    } else {
      step = m_simDuty * maxStep;
    }
    if (DriverStation.isEnabled()) m_simPos = clampPosition(m_simPos + step);

    SmartDashboard.putNumber("Sim/Hood/Position", m_simPos);
    SmartDashboard.putNumber("Sim/Hood/Target", m_simPositionControl ? m_simTarget : m_simPos);
    SmartDashboard.putNumber("Sim/Hood/PitchDeg", Math.toDegrees(getSimPitchRadians()));
    SmartDashboard.putBoolean("Sim/Hood/AtMinLimit", m_simPos <= HoodConstants.Hood_Min_Position);
    SmartDashboard.putBoolean("Sim/Hood/AtMaxLimit", m_simPos >= HoodConstants.Hood_Max_Position);
  }

  /** @return simulated hood position, in HoodConstants position units. */
  public double getSimPosition() {
    return m_simPos;
  }

  /**
   * @return simulated launch pitch in radians: kShooterPitch at minimum position, plus up to
   *     kHoodPitchRangeDegrees as the hood travels to maximum position.
   */
  public double getSimPitchRadians() {
    double range = HoodConstants.Hood_Max_Position - HoodConstants.Hood_Min_Position;
    double fraction = range == 0 ? 0.0
        : MathUtil.clamp((m_simPos - HoodConstants.Hood_Min_Position) / range, 0.0, 1.0);
    return SimConstants.kShooterPitch.in(Radians)
        + fraction * Math.toRadians(SimConstants.kHoodPitchRangeDegrees);
  }

  /** Simulation reset: hood back to minimum position, stopped. */
  public void resetSimulation() {
    m_simPos = HoodConstants.Hood_Min_Position;
    m_simTarget = HoodConstants.Hood_Min_Position;
    m_simDuty = 0.0;
    m_simPositionControl = false;
  }

  @Override
  public void periodic() {
    // hood.setControl(m_motmag.withPosition(HoodConstants.Tuner_Hood_Pos));
    // //adding the value of the limit switch boolean
    // SmartDashboard.putBoolean("Hood Limit Switch", limitSwitch.get());
    // //System.out.println(limitSwitch.)
    // // This method will be called once per scheduler run
    // if(!limitSwitch.get()) {
    //   hood.setPosition(0);
    // }
    // SmartDashboard.putNumber("Hood Position", hood.getPosition().getValueAsDouble());
    // SmartDashboard.putNumber("Tuner Hood Position Set To", HoodConstants.Tuner_Hood_Pos);
  }
}
