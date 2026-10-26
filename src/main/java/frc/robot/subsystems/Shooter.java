// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import com.ctre.phoenix6.signals.InvertedValue;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.EquationConstants;
import frc.robot.FieldConstants;
import frc.robot.Constants.PresetShots;
import frc.robot.Constants.ShooterConstants;
import frc.robot.Constants.SimConstants;

import frc.robot.utils.simulation.TalonFXSimMotor;

public class Shooter extends SubsystemBase {
  /** Creates a new Shooter. */
  private TalonFX shooterLeft = new TalonFX(ShooterConstants.Shooter_Left_ID);
  //private TalonFX shooterRightBack = new TalonFX(ShooterConstants.Right_Back_Shooter_ID);
  private TalonFX shooterTop = new TalonFX(ShooterConstants.Top_Shooter_ID);
  private TalonFX shooterRight = new TalonFX(ShooterConstants.Shooter_Right_ID);

  //More info on debouncer: https://docs.wpilib.org/en/stable/docs/software/advanced-controls/filters/debouncer.html
  private final Debouncer velocityDebouncer = new Debouncer(0.1, DebounceType.kRising);

  final VelocityVoltage speedControl = new VelocityVoltage(0);
  Translation2d targetVec;
  double dist;
  CommandSwerveDrivetrain drivetrain;

  private final TalonFXSimMotor[] simMotors;
  private double targetRps;

  public Shooter(CommandSwerveDrivetrain drivetrain, Intake intake) {
    this.drivetrain = drivetrain;

    TalonFXConfiguration shooterConfigs = new TalonFXConfiguration();
    shooterConfigs.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;

    final MotionMagicVoltage m_motmag = new MotionMagicVoltage(0);


    shooterConfigs.CurrentLimits.StatorCurrentLimitEnable = true;
    shooterConfigs.CurrentLimits.StatorCurrentLimit = 70;//100  80

    shooterConfigs.CurrentLimits.SupplyCurrentLimitEnable = true;
    shooterConfigs.CurrentLimits.SupplyCurrentLimit = 35;//60  40
    
    var motionMagicConfigs = shooterConfigs.MotionMagic;
    motionMagicConfigs.MotionMagicCruiseVelocity = 220; // 80 rps cruise velocity //60 rps gets to L4 in 1.92s //100 //160 //220 before 3/20 bc elevator maltensioned //220 FRCC
    motionMagicConfigs.MotionMagicAcceleration = 260; // 160 rps/s acceleration (0.5 seconds) //220
    motionMagicConfigs.MotionMagicJerk = 3200; // 1600 rps/s^2 jerk (0.1 seconds)

    // set slot 0 gains
    var slot0Configs = shooterConfigs.Slot0;
    
    slot0Configs.kS = 0.26; // Voltage to break static friction (typical range 0.1 - 0.3)
    slot0Configs.kV = 0.11; // Voltage per RPS (approx 11-12V for ~100 RPS / 6000 RPM)
    slot0Configs.kP = 0.5; // Proportional gain (start low; 4 motors have massive torque)
    slot0Configs.kI = 0.0;  // Leave at 0 to avoid oscillation/overshoot
    slot0Configs.kD = 0.01; // Tiny bit of D can help dampen the 4-motor kickback

  
    m_motmag.EnableFOC = true;

    shooterTop.getConfigurator().apply(shooterConfigs);
    shooterRight.getConfigurator().apply(shooterConfigs);
    shooterLeft.getConfigurator().apply(shooterConfigs);
    //shooterRightBack.getConfigurator().apply(shooterConfigs);

    if (Utils.isSimulation()) {
      // Match the existing kV/kS calibration; inertia determines spin-up, not the requested setpoint.
      double kA = 2 * Math.PI * SimConstants.kFlywheelInertiaKgMetersSquared
          * DCMotor.getKrakenX60(1).rOhms / DCMotor.getKrakenX60(1).KtNMPerAmp;
      simMotors = new TalonFXSimMotor[] {
          new TalonFXSimMotor(shooterTop, slot0Configs.kV, slot0Configs.kS, kA),
          new TalonFXSimMotor(shooterRight, slot0Configs.kV, slot0Configs.kS, kA),
          new TalonFXSimMotor(shooterLeft, slot0Configs.kV, slot0Configs.kS, kA)
      };
    } else {
      simMotors = new TalonFXSimMotor[0];
    }
  }

  public void runAllShootersSpeed(double speed) {
    targetRps = 0;
    shooterTop.set(speed);
    shooterRight.set(speed);
    shooterLeft.set(speed);
  }

  public void setShooterRPS(double speed) {
    targetRps = speed;
    shooterTop.setControl(speedControl.withVelocity(speed));
    shooterRight.setControl(speedControl.withVelocity(speed));
    shooterLeft.setControl(speedControl.withVelocity(speed));
  }

  public void stopAllShooters() {
    targetRps = 0;
    shooterTop.set(0);
    shooterRight.set(0);
    shooterLeft.set(0);
  }

  public void upPower() {
    PresetShots.tunerPower += 0.25;
  }
  public void downPower() {
    PresetShots.tunerPower -= 0.25;
  }

  public double avgShooterSpeed() { //Three motors
    return (shooterTop.getVelocity().getValueAsDouble() + shooterRight.getVelocity().getValueAsDouble() + shooterLeft.getVelocity().getValueAsDouble()) / 3.0;
  }


  public boolean isAtVelocity(double targetRPS, double tolerance) {
    //original isAtVelocity:
    //double currentRPS = avgShooterSpeed();
    //return Math.abs(currentRPS - targetRPS) <= tolerance;
    // new isatvelocity:
      double currentRPS = avgShooterSpeed();
      boolean isWithinTolerance = Math.abs(currentRPS - targetRPS) <= tolerance;
      return velocityDebouncer.calculate(isWithinTolerance);
      //essentially starts a timer from when when isWithinTolerance is true and only returns true if it continues to be true for 0.1 seconds
     
  }

  @Override
  public void periodic() {

    SmartDashboard.putNumber("set shooter speed", EquationConstants.calculateRPS(FieldConstants.distToGoal));
    double[] FieldLocation = {FieldConstants.goalLocation.getMeasureX().baseUnitMagnitude(), FieldConstants.goalLocation.getMeasureY().baseUnitMagnitude()};
    SmartDashboard.putNumber("distance to goal", dist);
    SmartDashboard.putNumberArray("goal", FieldLocation);
    SmartDashboard.putNumber("Tuner Power", PresetShots.tunerPower);
    SmartDashboard.putNumber("Shooter Power", avgShooterSpeed());
    SmartDashboard.putNumber("Heading", drivetrain.getState().Pose.getRotation().getDegrees());
    // This method will be called once per scheduler run

    SmartDashboard.putNumber("Shooter/TargetRPS", targetRps);
  }

  @Override
  public void simulationPeriodic() {
    for (TalonFXSimMotor motor : simMotors) motor.update(SimConstants.kPeriodSec);
  }

  public void resetSimulation() {
    stopAllShooters();
    for (TalonFXSimMotor motor : simMotors) motor.reset();
    velocityDebouncer.calculate(false);
  }
}
