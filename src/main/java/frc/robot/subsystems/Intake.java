// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;

import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Constants.SimConstants;

import org.ironmaple.simulation.IntakeSimulation;
import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;

public class Intake extends SubsystemBase {
  /** Creates a new Intake. */
  private TalonFX intake = new TalonFX(IntakeConstants.Intake_Motor_ID);
  private TalonFX intakeLift = new TalonFX(IntakeConstants.Intake_Lift_Motor_ID);
  //private CANcoder liftEncoder = new CANcoder(IntakeConstants.Intake_Lift_Encoder_ID);
  //private final DigitalInput extendedSwitch = new DigitalInput(IntakeConstants.EXTENDED_SWITCH_DIO);
  //private final DigitalInput retractedSwitch = new DigitalInput(IntakeConstants.RETRACTED_SWITCH_DIO);

  final MotionMagicVoltage m_motmag = new MotionMagicVoltage(12);

  boolean out;

  /*
   * maple-sim over-the-bumper intake. Non-null only in simulation (created by initSim() from
   * RobotContainer). When running it expands the robot's collision space and vacuums up any "Fuel"
   * it touches, up to its capacity. On a real robot this stays null and every hook below no-ops.
   */
  private IntakeSimulation intakeSim = null;

  /*
   * ---- Simulation model state (only meaningful when RobotBase.isSimulation()) ----
   * The robot thread owns mechanism updates and arena stepping. Inventory helpers also synchronize
   * on the arena so callers such as desktop test tools can safely inspect or change fuel counts.
   */
  // Assumed roller free speed (Kraken X60 ~100 rps) and spin-up/coast-down slew for a simple response.
  private static final double kSimRollerFreeSpeedRps = 100.0;
  private static final double kSimRollerSlewRpsPerSec = 400.0;

  private final double m_simLiftMin =
      Math.min(IntakeConstants.intakeUpPosition, IntakeConstants.intakeLoweredPosition);
  private final double m_simLiftMax =
      Math.max(IntakeConstants.intakeUpPosition, IntakeConstants.intakeLoweredPosition);

  private double m_simRollerDuty = 0.0;             // commanded roller duty, clamped [-1, 1]
  private double m_simLiftDuty = 0.0;               // commanded open-loop lift duty, clamped [-1, 1]
  private boolean m_simLiftPositionControl = false; // true when the last lift command was setIntakeLift()
  private double m_simLiftTarget = IntakeConstants.intakeUpPosition; // clamped position target (rotations)
  private double m_simLiftPos = IntakeConstants.intakeUpPosition;    // current lift position; starts retracted
  private double m_simLiftVel = 0.0;                // rotations/sec
  private double m_simRollerRps = 0.0;              // simulated roller speed, rotations/sec
  private boolean m_simPickupActive = false;

  public Intake() {
      // final MotionMagicVoltage m_motmag = new MotionMagicVoltage(12);
      CANcoderConfiguration encoderConfigs = new CANcoderConfiguration();
      encoderConfigs.MagnetSensor.SensorDirection = SensorDirectionValue.Clockwise_Positive;
      //liftEncoder.getConfigurator().apply(encoderConfigs);

      TalonFXConfiguration liftConfig = new TalonFXConfiguration();
      liftConfig.CurrentLimits.StatorCurrentLimitEnable = true;
      liftConfig.CurrentLimits.StatorCurrentLimit = 80;//95
      liftConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
      // Explicit (this is the CTRE default, so no behavior change on the real robot).
      liftConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;

      liftConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
      liftConfig.CurrentLimits.SupplyCurrentLimit = 30;

      TalonFXConfiguration config = new TalonFXConfiguration();
      config.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive; // explicit CTRE default
      config.CurrentLimits.StatorCurrentLimitEnable = true;
      config.CurrentLimits.StatorCurrentLimit = 80;//105

      config.CurrentLimits.SupplyCurrentLimitEnable = true;
      config.CurrentLimits.SupplyCurrentLimit = 25;

      intakeLift.getConfigurator().apply(liftConfig);

      intake.getConfigurator().apply(config);

      var motionMagicConfigs = config.MotionMagic;
      motionMagicConfigs.MotionMagicCruiseVelocity = 50;//180 // 80 rps cruise velocity //60 rps gets to L4 in 1.92s //100 //160 //220 before 3/20 bc elevator maltensioned //220 FRCC
      motionMagicConfigs.MotionMagicAcceleration = 60; //260 // 160 rps/s acceleration (0.5 seconds) //220
      motionMagicConfigs.MotionMagicJerk = 3200; // 1600 rps/s^2 jerk (0.1 seconds)

      var slot0Configs = config.Slot0;
      slot0Configs.kS = 0.24; // add 0.24 V to overcome friction
      slot0Configs.kV = 0.12; // apply 12 V for a target velocity of 100 rps
      // PID runs on position
      slot0Configs.kP = 0.8; //4.8
      slot0Configs.kI = 0;
      slot0Configs.kD = 0.1;

      config.Slot0 = slot0Configs;
      //config.MotorOutput.NeutralMode = NeutralModeValue.Brake;

      m_motmag.EnableFOC = true;//from 2025 code


      intakeLift.getConfigurator().apply(motionMagicConfigs);
      intakeLift.getConfigurator().apply(slot0Configs);
      intake.getConfigurator().apply(slot0Configs);
      intakeLift.setNeutralMode(NeutralModeValue.Brake);

      if (RobotBase.isSimulation()) {
        // Match the (default) motor orientation so injected rotor values read with the same sign.
        intake.getSimState().Orientation = ChassisReference.CounterClockwise_Positive;
        intakeLift.getSimState().Orientation = ChassisReference.CounterClockwise_Positive;
        pushSimSensors();
      }
  }

  /**
   * Attaches a maple-sim intake to the drivetrain's physics body. Call this ONCE from
   * RobotContainer when running in simulation. Does nothing on a real robot (or if already
   * attached). The IntakeSimulation constructor registers itself with the arena, so there is no
   * separate register() call.
   *
   * @param drive the maple-sim drivetrain, from {@code drivetrain.getMapleSimDrive()}
   */
  public void initSim(SwerveDriveSimulation drive) {
    if (!RobotBase.isSimulation() || drive == null || intakeSim != null) return;
    synchronized (SimulatedArena.getInstance()) {
      intakeSim = IntakeSimulation.OverTheBumperIntake(
          "Fuel", drive,
          SimConstants.kIntakeWidth, SimConstants.kIntakeExtension,
          IntakeSimulation.IntakeSide.FRONT, SimConstants.kIntakeCapacity);
    }
  }

  /** @return the maple-sim intake (fuel count / consumption), or {@code null} on a real robot. */
  public IntakeSimulation getIntakeSim() {
    return intakeSim;
  }

  public void runIntake(double speed) {
    intake.set(speed);
    // Negative speed = intaking (see RobotContainer bindings, e.g. runIntake(-0.9)).
    // The maple intake itself is started/stopped in simulationPeriodic (gated on deploy/enable).
    m_simRollerDuty = clampDuty(speed);
  }

  public void stopIntake() {
    intake.set(0);
    m_simRollerDuty = 0.0;
  }

  public void runIntakeLift(double speed) {
    intakeLift.set(speed);
    m_simLiftDuty = clampDuty(speed);
    m_simLiftPositionControl = false;
  }

  public void stopIntakeLift() {
    intakeLift.set(0);
    m_simLiftDuty = 0.0;
    m_simLiftPositionControl = false; // brake mode: holds the current position
  }

  public void setIntakeLift(double Pos) {
    intakeLift.setControl(m_motmag.withPosition(Pos));
    m_simLiftTarget = MathUtil.clamp(Double.isNaN(Pos) ? m_simLiftPos : Pos, m_simLiftMin, m_simLiftMax);
    m_simLiftPositionControl = true;
  }

  public void stopAllIntake() {
    intakeLift.set(0);
    intake.set(0);
    m_simLiftDuty = 0.0;
    m_simLiftPositionControl = false;
    m_simRollerDuty = 0.0;
  }

  // public boolean isFullyExtended() {
  //   return !extendedSwitch.get();
  // }

  // public boolean isFullyIn() {
  //   return !retractedSwitch.get();
  // }

  public void raiseIntake() {
    setIntakeLift(IntakeConstants.intakeUpPosition);
  }

  public void lowerIntake() {
    setIntakeLift(IntakeConstants.intakeLoweredPosition);
  }


  @Override
  public void periodic() {
    // Implement when limit switches are put on (if)
    // if (isFullyIn()) {
    //   intakeLift.setPosition(0);
    // }
    // if(isFullyExtended()) {
    //   intakeLift.setPosition(IntakeConstants.intakeLoweredPosition);
    // }

    // SmartDashboard.putBoolean("Intake/Extended Switch", isFullyExtended());
    // SmartDashboard.putBoolean("Intake/Retracted Switch", isFullyIn());
    // This method will be called once per scheduler run
  }

  /**
   * Steps the simulated lift/roller on the fixed 20 ms robot loop, gates the maple pickup, injects
   * CTRE sim values, and publishes telemetry.
   */
  @Override
  public void simulationPeriodic() {
    final double dt = SimConstants.kPeriodSec;
    final boolean enabled = DriverStation.isEnabled();

    // --- Lift: finite-speed position model (kIntakeLiftSpeedRotationsPerSec at full duty). ---
    // Disabled = no motor output; brake mode holds position, so the lift just stops.
    final double maxSpeed = SimConstants.kIntakeLiftSpeedRotationsPerSec;
    double newPos = m_simLiftPos;
    if (enabled) {
      if (m_simLiftPositionControl) {
        double maxStep = maxSpeed * dt;
        newPos += MathUtil.clamp(m_simLiftTarget - m_simLiftPos, -maxStep, maxStep);
      } else {
        newPos += m_simLiftDuty * maxSpeed * dt;
      }
    }
    newPos = MathUtil.clamp(newPos, m_simLiftMin, m_simLiftMax);
    m_simLiftVel = (newPos - m_simLiftPos) / dt;
    m_simLiftPos = newPos;

    // --- Roller: slew-limited toward duty * free speed; coasts to zero when disabled. ---
    double rollerTarget = enabled ? m_simRollerDuty * kSimRollerFreeSpeedRps : 0.0;
    double maxRollerStep = kSimRollerSlewRpsPerSec * dt;
    m_simRollerRps += MathUtil.clamp(rollerTarget - m_simRollerRps, -maxRollerStep, maxRollerStep);

    // --- Pickup gating: enabled, intaking (negative duty), and deployed far enough. ---
    m_simPickupActive = enabled
        && m_simRollerDuty < 0
        && getSimDeploymentFraction() >= SimConstants.kIntakePickupDeployFraction;

    int fuel = 0;
    synchronized (SimulatedArena.getInstance()) {
      if (intakeSim != null) {
        if (m_simPickupActive) intakeSim.startIntake();
        else intakeSim.stopIntake();
        fuel = intakeSim.getGamePiecesAmount();
      }
    }

    pushSimSensors();

    SmartDashboard.putNumber("Sim/FuelInIntake", fuel);
    SmartDashboard.putNumber("Sim/Intake/FuelCount", fuel);
    SmartDashboard.putNumber("Sim/Intake/Capacity", SimConstants.kIntakeCapacity);
    SmartDashboard.putNumber("Sim/Intake/DeploymentFraction", getSimDeploymentFraction());
    SmartDashboard.putNumber("Sim/Intake/LiftPositionRot", m_simLiftPos);
    SmartDashboard.putNumber("Sim/Intake/LiftTargetRot",
        m_simLiftPositionControl ? m_simLiftTarget : m_simLiftPos);
    SmartDashboard.putNumber("Sim/Intake/LiftVelocityRps", m_simLiftVel);
    SmartDashboard.putNumber("Sim/Intake/RollerDuty", m_simRollerDuty);
    SmartDashboard.putNumber("Sim/Intake/RollerRps", m_simRollerRps);
    SmartDashboard.putBoolean("Sim/Intake/PickupActive", m_simPickupActive);
  }

  /** Injects simulated lift rotor position/velocity and roller velocity into the CTRE devices. */
  private void pushSimSensors() {
    double battery = RobotController.getBatteryVoltage();
    TalonFXSimState liftState = intakeLift.getSimState();
    liftState.setSupplyVoltage(battery);
    // No gear ratio is configured (SensorToMechanismRatio = 1), so rotor == mechanism rotations.
    liftState.setRawRotorPosition(Rotations.of(m_simLiftPos));
    liftState.setRotorVelocity(RotationsPerSecond.of(m_simLiftVel));

    TalonFXSimState rollerState = intake.getSimState();
    rollerState.setSupplyVoltage(battery);
    rollerState.setRotorVelocity(RotationsPerSecond.of(m_simRollerRps));
  }

  private static double clampDuty(double duty) {
    return Double.isNaN(duty) ? 0.0 : MathUtil.clamp(duty, -1.0, 1.0);
  }

  /** @return lift deployment in [0, 1]: 0 = fully retracted (up), 1 = fully lowered. */
  public double getSimDeploymentFraction() {
    double span = IntakeConstants.intakeLoweredPosition - IntakeConstants.intakeUpPosition;
    if (span == 0) return 0.0;
    return MathUtil.clamp((m_simLiftPos - IntakeConstants.intakeUpPosition) / span, 0.0, 1.0);
  }

  /** @return the last commanded roller duty, clamped to [-1, 1] (negative = intaking). */
  public double getRollerDemand() {
    return m_simRollerDuty;
  }

  /** @return simulated lift position in mechanism rotations. */
  public double getSimLiftPosition() {
    return m_simLiftPos;
  }

  /** @return fuel currently held by the simulated intake (0 if the sim intake is not attached). */
  public int getSimFuelCount() {
    synchronized (SimulatedArena.getInstance()) {
      return intakeSim == null ? 0 : intakeSim.getGamePiecesAmount();
    }
  }

  /** Sets the simulated held-fuel count (clamped to [0, capacity] by maple-sim). */
  public void setSimFuelCount(int count) {
    synchronized (SimulatedArena.getInstance()) {
      if (intakeSim != null) intakeSim.setGamePiecesCount(count);
    }
  }

  /** Simulation reset: stop outputs, clear fuel, retract the lift, and stop the maple intake. */
  public void resetSimulation() {
    if (!RobotBase.isSimulation()) return;
    stopAllIntake();
    m_simRollerDuty = 0.0;
    m_simLiftDuty = 0.0;
    m_simLiftPositionControl = false;
    m_simLiftTarget = IntakeConstants.intakeUpPosition;
    m_simLiftPos = IntakeConstants.intakeUpPosition;
    m_simLiftVel = 0.0;
    m_simRollerRps = 0.0;
    m_simPickupActive = false;
    synchronized (SimulatedArena.getInstance()) {
      if (intakeSim != null) {
        intakeSim.stopIntake();
        intakeSim.setGamePiecesCount(0);
      }
    }
    if (RobotBase.isSimulation()) pushSimSensors();
  }
}
