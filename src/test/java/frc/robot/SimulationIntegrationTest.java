package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import java.time.Duration;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.BooleanSupplier;

import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.seasonspecific.rebuilt2026.RebuiltFuelOnField;
import org.junit.jupiter.api.Test;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants.SimConstants;
import frc.robot.utils.simulation.RobotSimulation;

/** Drives the actual TimedRobot loop with simulated DS/controller packets (no GUI or roboRIO). */
class SimulationIntegrationTest {
    private void waitFor(BooleanSupplier condition, double seconds, String failure) throws InterruptedException {
        long end = System.nanoTime() + (long) (seconds * 1e9);
        while (System.nanoTime() < end) {
            DriverStationSim.notifyNewData();
            if (condition.getAsBoolean()) return;
            Thread.sleep(20);
        }
        fail(failure);
    }

    private void runFor(double seconds) throws InterruptedException {
        long end = System.nanoTime() + (long) (seconds * 1e9);
        while (System.nanoTime() < end) {
            DriverStationSim.notifyNewData();
            Thread.sleep(20);
        }
    }

    @Test
    void fullRobotLoopSupportsMechanismsAndPublishesViewerPoses() {
        assertTimeoutPreemptively(Duration.ofSeconds(70), () -> {
            assertTrue(HAL.initialize(500, 0));
            DriverStationSim.resetData();
            DriverStationSim.setDsAttached(true);
            DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
            DriverStationSim.setJoystickAxisCount(0, 6);
            DriverStationSim.setJoystickButtonCount(0, 10);
            DriverStationSim.setJoystickIsXbox(0, true);
            for (int port = 0; port < 3; port++) {
                DriverStationSim.setJoystickAxisCount(port, 6);
                DriverStationSim.setJoystickButtonCount(port, 10);
                DriverStationSim.setJoystickPOVCount(port, 1);
                DriverStationSim.setJoystickPOV(port, 0, -1);
            }
            DriverStationSim.notifyNewData();
            Robot robot = new Robot();
            AtomicReference<Throwable> loopError = new AtomicReference<>();
            Thread loop = new Thread(() -> {
                try { robot.startCompetition(); }
                catch (Throwable error) { loopError.set(error); }
            }, "RobotSimulationIntegration");
            loop.setDaemon(true);
            loop.start();
            var nt = NetworkTableInstance.getDefault();
            try (var truth = nt.getStructTopic("MapleSim/GroundTruthPose", Pose2d.struct).subscribe(new Pose2d());
                 var fuel = nt.getStructArrayTopic("MapleSim/Fuel", Pose3d.struct).subscribe(new Pose3d[0]);
                 var held = nt.getStructArrayTopic("MapleSim/HeldFuel", Pose3d.struct).subscribe(new Pose3d[0])) {
                waitFor(() -> fuel.get().length > 10, 8, "Full field fuel should be published, not truncated");
                assertEquals(SimConstants.kPreloadedFuel, held.get().length);
                assertTrue(truth.get().getX() > 1);

                // Spin up with the existing X-button preset. This also exercises normal hopper readiness.
                DriverStationSim.setEnabled(true);
                DriverStationSim.setJoystickButton(0, 3, true);
                waitFor(() -> SmartDashboard.getNumber("Shooter Power", 0) > 40, 6,
                    "Phoenix shooter velocity sensors must respond to motor voltage");
                waitFor(() -> SmartDashboard.getNumber("Sim/ShotsFired", 0) >= 2, 6,
                    "Existing manual shooting command must feed and launch preloaded fuel");
                assertTrue(held.get().length < SimConstants.kPreloadedFuel);
                DriverStationSim.setJoystickButton(0, 3, false);
                runFor(0.25);
                double stoppedShots = SmartDashboard.getNumber("Sim/ShotsFired", 0);
                runFor(0.4);
                assertEquals(stoppedShots, SmartDashboard.getNumber("Sim/ShotsFired", -1),
                    "Coasting flywheels must not fire when the hopper stops");

                // Reset and exercise chassis-aim plus auto-speed calculation, using right bumper.
                DriverStationSim.setEnabled(false);
                SmartDashboard.putBoolean("Sim/ResetField", true);
                waitFor(() -> !SmartDashboard.getBoolean("Sim/ResetField", true), 3, "Disabled reset should complete");
                DriverStationSim.setEnabled(true);
                DriverStationSim.setJoystickButton(0, 6, true);
                waitFor(() -> SmartDashboard.getNumber("Sim/ShotsFired", 0) >= 1, 8,
                    "Stationary auto-aim and automatic shooting must run through existing commands");
                waitFor(() -> SmartDashboard.getNumber("Sim/BlueScore", 0) >= 1, 4,
                    "Rear-facing shot should reach MapleSim's blue hub and score");
                DriverStationSim.setJoystickButton(0, 6, false);
                runFor(0.15);

                // Shoot-on-move retains driver translation rather than switching to a fake drive mode.
                SmartDashboard.putBoolean("Sim/ReloadFuel", true);
                Pose2d beforeMove = truth.get();
                DriverStationSim.setJoystickAxis(0, 0, 0.35);
                DriverStationSim.setJoystickAxis(0, 3, 1.0);
                runFor(1.5);
                assertTrue(truth.get().getTranslation().getDistance(beforeMove.getTranslation()) > 0.25,
                    "SOTM must allow translation while aiming");
                assertTrue(SmartDashboard.getNumber("Sim/ShotsFired", 0) >= 2);
                DriverStationSim.setJoystickAxis(0, 0, 0);
                DriverStationSim.setJoystickAxis(0, 3, 0);
                runFor(0.15);

                // Empty the inventory with preloads=0, then collect one real contact-based field piece.
                DriverStationSim.setEnabled(false);
                SmartDashboard.putNumber("Sim/PreloadedFuel", 0);
                SmartDashboard.putBoolean("Sim/ResetField", true);
                waitFor(() -> !SmartDashboard.getBoolean("Sim/ResetField", true), 3, "Second reset should complete");
                assertEquals(0, held.get().length);
                Pose2d pickupPose = truth.get();
                Translation2d pickup = pickupPose.getTranslation().plus(new Translation2d(0.47, 0)
                    .rotateBy(pickupPose.getRotation()));
                SimulatedArena.getInstance().addGamePiece(new RebuiltFuelOnField(pickup));
                DriverStationSim.setEnabled(true);
                DriverStationSim.setJoystickAxis(0, 2, 1.0);
                waitFor(() -> held.get().length > 0, 4,
                    "Left-trigger deploy and roller must pick up actual field fuel");
                DriverStationSim.setJoystickAxis(0, 2, 0);
                DriverStationSim.setJoystickButton(1, 5, true);
                waitFor(() -> held.get().length == 0, 3, "Operator outtake should eject held fuel");
                DriverStationSim.setJoystickButton(1, 5, false);

                // Existing autonomous chooser and NamedCommands must also run with these mechanisms.
                DriverStationSim.setEnabled(false);
                DriverStationSim.setAutonomous(true);
                nt.getTable("SmartDashboard").getSubTable("Auto Mode").getEntry("selected").setString("CenterDepotNew");
                runFor(0.3);
                assertEquals("CenterDepotNew", nt.getTable("SmartDashboard").getSubTable("Auto Mode")
                    .getEntry("active").getString(""));
                DriverStationSim.setEnabled(true);
                runFor(0.3);
                Pose2d afterAutoStart = truth.get();
                runFor(2.7);
                assertTrue(truth.get().getTranslation().getDistance(afterAutoStart.getTranslation()) > 0.3,
                    "Selected PathPlanner autonomous must move the physics body after its initial pose reset");
                assertNull(loopError.get(), () -> "TimedRobot loop threw: " + loopError.get());
            } finally {
                DriverStationSim.setEnabled(false);
                DriverStationSim.notifyNewData();
                robot.endCompetition();
                loop.join(2000);
                robot.close();
            }
        });
    }

    @Test
    void rearShotUsesChassisVelocityAndShooterOffset() {
        assertTrue(HAL.initialize(500, 0));
        Pose2d pose = new Pose2d(2, 4, Rotation2d.kZero);
        var still = RobotSimulation.createShot(pose, new ChassisSpeeds(), 50, Math.toRadians(65));
        var moving = RobotSimulation.createShot(pose, new ChassisSpeeds(1, 2, 3), 50, Math.toRadians(65));
        assertEquals(1.8, still.getPose3d().getX(), 1e-8);
        assertTrue(still.getVelocity3dMPS().getX() < 0, "Shooter is rear-facing");
        assertEquals(1, moving.getVelocity3dMPS().getX() - still.getVelocity3dMPS().getX(), 1e-8);
        assertEquals(1.4, moving.getVelocity3dMPS().getY() - still.getVelocity3dMPS().getY(), 1e-8,
            "Angular chassis motion contributes omega x shooter offset");
    }
}
