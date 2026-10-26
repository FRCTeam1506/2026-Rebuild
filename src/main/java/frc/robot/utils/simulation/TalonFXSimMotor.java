package frc.robot.utils.simulation;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.TalonFXSimState;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;

/** Voltage-driven motor model that feeds the same Phoenix sensors used by real commands. */
public class TalonFXSimMotor {
    private final TalonFXSimState sensor;
    private final FlywheelSim flywheel;
    private final double staticVoltage;
    private double positionRotations;

    /** kV is volts/RPS; kA is volts/(RPS/sec). These are rotor-side quantities. */
    public TalonFXSimMotor(TalonFX motor, double kV, double kS, double kA) {
        sensor = motor.getSimState();
        staticVoltage = kS;
        flywheel = new FlywheelSim(
            LinearSystemId.identifyVelocitySystem(kV / (2 * Math.PI), kA / (2 * Math.PI)),
            DCMotor.getKrakenX60(1));
    }

    public void update(double dtSeconds) {
        sensor.setSupplyVoltage(RobotController.getBatteryVoltage());
        double voltage = DriverStation.isEnabled() ? sensor.getMotorVoltage() : 0;
        double friction = Math.min(Math.abs(voltage), staticVoltage);
        flywheel.setInputVoltage(voltage - Math.copySign(friction, voltage));
        flywheel.update(dtSeconds);
        double rps = flywheel.getAngularVelocityRadPerSec() / (2 * Math.PI);
        positionRotations += rps * dtSeconds;
        sensor.setRawRotorPosition(positionRotations);
        sensor.setRotorVelocity(rps);
    }

    public void reset() {
        flywheel.setAngularVelocity(0);
        positionRotations = 0;
        sensor.setRawRotorPosition(0);
        sensor.setRotorVelocity(0);
    }
}
