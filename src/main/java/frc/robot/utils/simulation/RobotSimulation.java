package frc.robot.utils.simulation;

import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Radians;

import java.util.Arrays;

import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.seasonspecific.rebuilt2026.Arena2026Rebuilt;
import org.ironmaple.simulation.seasonspecific.rebuilt2026.RebuiltFuelOnFly;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Commands.Align.AlignOnTheMoveNew;
import frc.robot.Commands.Align.StationaryAutoAimContinuous;
import frc.robot.Constants.HoodConstants;
import frc.robot.Constants.SimConstants;
import frc.robot.FieldConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.Hood;
import frc.robot.subsystems.Hopper;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.Shooter;

/** Owns the single world clock, inventory/feed behavior, vision, and viewer-independent poses. */
public class RobotSimulation implements AutoCloseable {
    private final CommandSwerveDrivetrain drivetrain;
    private final Intake intake;
    private final Shooter shooter;
    private final Hopper hopper;
    private final Hood hood;
    private final Arena2026Rebuilt arena;
    private final LimelightSimulation vision = new LimelightSimulation();
    private final Field2d field = new Field2d();
    private final StructPublisher<Pose2d> groundTruth;
    private final StructArrayPublisher<Pose3d> fuel;
    private final StructArrayPublisher<Pose3d> heldFuel;
    private final StructArrayPublisher<Pose3d> components;
    private final StructPublisher<Pose3d> shooterPose;
    private final StructPublisher<Pose2d> goal;
    private final StructPublisher<Pose2d> movingGoal;
    private double lastShot = Double.NEGATIVE_INFINITY;
    private double lastOuttake = Double.NEGATIVE_INFINITY;
    private int shotsFired;

    /** Must run before any drivetrain or intake is constructed. Never called on the roboRIO. */
    public static void configureArena() {
        var arena = new Arena2026Rebuilt(SimConstants.kBlockBumps);
        arena.setEfficiencyMode(SimConstants.kEfficiencyMode);
        SimulatedArena.overrideInstance(arena);
        if (DriverStation.getAlliance().isEmpty()) {
            DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
            DriverStationSim.notifyNewData();
        }
    }

    public RobotSimulation(CommandSwerveDrivetrain drivetrain, Intake intake, Shooter shooter,
            Hopper hopper, Hood hood) {
        this.drivetrain = drivetrain;
        this.intake = intake;
        this.shooter = shooter;
        this.hopper = hopper;
        this.hood = hood;
        arena = (Arena2026Rebuilt) SimulatedArena.getInstance();
        var nt = NetworkTableInstance.getDefault();
        groundTruth = nt.getStructTopic("MapleSim/GroundTruthPose", Pose2d.struct).publish();
        fuel = nt.getStructArrayTopic("MapleSim/Fuel", Pose3d.struct).publish();
        heldFuel = nt.getStructArrayTopic("MapleSim/HeldFuel", Pose3d.struct).publish();
        components = nt.getStructArrayTopic("MapleSim/Components", Pose3d.struct).publish();
        shooterPose = nt.getStructTopic("MapleSim/ShooterPose", Pose3d.struct).publish();
        goal = nt.getStructTopic("MapleSim/Goal", Pose2d.struct).publish();
        movingGoal = nt.getStructTopic("MapleSim/MovingGoal", Pose2d.struct).publish();
        SmartDashboard.putData("Sim/Field", field);
        SmartDashboard.putBoolean("Sim/ResetField", false);
        SmartDashboard.putBoolean("Sim/ReloadFuel", false);
        SmartDashboard.putBoolean("Sim/VisionEnabled", true);
        SmartDashboard.putBoolean("Sim/RunHubClock", false);
        SmartDashboard.putNumber("Sim/PreloadedFuel", SimConstants.kPreloadedFuel);
        reset(false);
    }

    public void periodic() {
        if (SmartDashboard.getBoolean("Sim/ResetField", false) && DriverStation.isDisabled()) {
            reset(true);
            SmartDashboard.putBoolean("Sim/ResetField", false);
        }
        if (SmartDashboard.getBoolean("Sim/ReloadFuel", false)) {
            intake.setSimFuelCount(SimConstants.kIntakeCapacity);
            SmartDashboard.putBoolean("Sim/ReloadFuel", false);
        }
        arena.setShouldRunClock(SmartDashboard.getBoolean("Sim/RunHubClock", false));
        feedFuel();
        drivetrain.updateSimulation();
        Pose2d truth = drivetrain.getSimulatedPose();
        if (SmartDashboard.getBoolean("Sim/VisionEnabled", true)) vision.update(truth);
        else vision.reset();
        publish(truth);
    }

    private void feedFuel() {
        if (!DriverStation.isEnabled()) return;
        double now = Timer.getFPGATimestamp();
        var inventory = intake.getIntakeSim();
        if (inventory == null) return;
        if (hopper.isFeeding() && shooter.avgShooterSpeed() > SimConstants.kShootRpsThreshold
                && now - lastShot >= SimConstants.kShotPeriodSec
                && inventory.obtainGamePieceFromIntake()) {
            arena.addGamePieceProjectile(createShot(drivetrain.getSimulatedPose(),
                drivetrain.getMapleSimDrive().getDriveTrainSimulatedChassisSpeedsFieldRelative(),
                shooter.avgShooterSpeed(), hood.getSimPitchRadians()));
            lastShot = now;
            shotsFired++;
        }
        if (intake.getRollerDemand() > 0.05
                && intake.getSimDeploymentFraction() >= SimConstants.kIntakePickupDeployFraction
                && now - lastOuttake >= SimConstants.kOuttakePeriodSec
                && inventory.obtainGamePieceFromIntake()) {
            Pose2d truth = drivetrain.getSimulatedPose();
            // Place the release just outside the front bumper/intake so it cannot spawn inside the body.
            Translation2d release = new Translation2d(0.65, 0).rotateBy(truth.getRotation())
                .plus(truth.getTranslation());
            arena.addGamePieceProjectile(new RebuiltFuelOnFly(release, new Translation2d(),
                drivetrain.getMapleSimDrive().getDriveTrainSimulatedChassisSpeedsFieldRelative(),
                truth.getRotation(), edu.wpi.first.units.Units.Meters.of(0.15),
                MetersPerSecond.of(1), Radians.of(0)));
            lastOuttake = now;
        }
    }

    /** Ballistics depends on measured wheel speed and chassis motion, never on the desired target. */
    public static RebuiltFuelOnFly createShot(Pose2d robotPose, ChassisSpeeds fieldSpeeds,
            double measuredRps, double pitchRadians) {
        Rotation2d yaw = robotPose.getRotation().plus(SimConstants.kShooterYawOnRobot);
        Translation2d release = SimConstants.kShooterOffsetOnRobot.rotateBy(robotPose.getRotation())
            .plus(robotPose.getTranslation());
        Translation2d offsetField = SimConstants.kShooterOffsetOnRobot.rotateBy(robotPose.getRotation());
        // Include omega x shooter offset. Passing an already-transformed release avoids MapleSim's
        // assumption that chassis yaw and shooter yaw are identical (ours shoots out the rear).
        ChassisSpeeds releaseSpeeds = new ChassisSpeeds(
            fieldSpeeds.vxMetersPerSecond - fieldSpeeds.omegaRadiansPerSecond * offsetField.getY(),
            fieldSpeeds.vyMetersPerSecond + fieldSpeeds.omegaRadiansPerSecond * offsetField.getX(), 0);
        return new RebuiltFuelOnFly(release, new Translation2d(), releaseSpeeds, yaw,
            SimConstants.kShooterHeight,
            MetersPerSecond.of(measuredRps * SimConstants.kLaunchSpeedPerRps), Radians.of(pitchRadians));
    }

    public void reset(boolean resetPose) {
        intake.resetSimulation();
        shooter.resetSimulation();
        hopper.resetSimulation();
        hood.resetSimulation();
        HoodConstants.Tuner_Hood_Pos = HoodConstants.Hood_Min_Position;
        arena.resetFieldForAuto();
        // MapleSim 0.4 resetFieldForAuto does not clear score totals/breakdowns.
        arena.blueScoringBreakdown.clear();
        arena.redScoringBreakdown.clear();
        arena.addToScore(true, -arena.getScore(true));
        arena.addToScore(false, -arena.getScore(false));
        intake.setSimFuelCount((int) SmartDashboard.getNumber("Sim/PreloadedFuel", SimConstants.kPreloadedFuel));
        lastShot = Double.NEGATIVE_INFINITY;
        lastOuttake = Double.NEGATIVE_INFINITY;
        shotsFired = 0;
        StationaryAutoAimContinuous.atGoal = false;
        AlignOnTheMoveNew.atGoal = false;
        vision.reset();
        if (resetPose) drivetrain.resetPose(SimConstants.kSimStartingPose);
        FieldConstants.updateActiveGoal(drivetrain.getState().Pose);
        FieldConstants.updateMovingTarget(drivetrain.getState().Pose, new ChassisSpeeds());
    }

    private void publish(Pose2d truth) {
        groundTruth.set(truth);
        field.setRobotPose(truth);
        // Includes floor fuel, projectiles, and pieces in the outposts. Do not truncate the array.
        Pose3d[] pieces = arena.getGamePiecesArrayByType("Fuel");
        fuel.set(pieces);
        field.getObject("Fuel").setPoses(Arrays.stream(pieces).map(Pose3d::toPose2d).toList());
        Pose3d robot3d = new Pose3d(truth);
        Pose3d[] held = new Pose3d[intake.getSimFuelCount()];
        for (int i = 0; i < held.length; i++) {
            held[i] = robot3d.transformBy(new Transform3d(
                new Translation3d(-0.15 + (i % 3) * 0.15, -0.12 + (i / 3) * 0.15, 0.4),
                Rotation3d.kZero));
        }
        heldFuel.set(held);
        // Robot-relative component poses: intake first, hood second. Independent of the viewer's CAD.
        Pose3d intakeComponent = new Pose3d(0.32, 0, 0.22,
            new Rotation3d(0, Math.toRadians(-90 + 90 * intake.getSimDeploymentFraction()), 0));
        Pose3d hoodComponent = new Pose3d(SimConstants.kShooterOffsetOnRobot.getX(),
            SimConstants.kShooterOffsetOnRobot.getY(), SimConstants.kShooterHeight.in(edu.wpi.first.units.Units.Meters),
            new Rotation3d(0, -hood.getSimPitchRadians(), SimConstants.kShooterYawOnRobot.getRadians()));
        components.set(new Pose3d[] {intakeComponent, hoodComponent});
        shooterPose.set(robot3d.transformBy(new Transform3d(hoodComponent.getTranslation(), hoodComponent.getRotation())));
        goal.set(new Pose2d(FieldConstants.goalLocation, Rotation2d.kZero));
        movingGoal.set(new Pose2d(FieldConstants.vTarget, Rotation2d.kZero));
        SmartDashboard.putNumber("Sim/ShotsFired", shotsFired);
        SmartDashboard.putNumber("Sim/FuelHeld", held.length);
        SmartDashboard.putNumber("Sim/BlueScore", arena.getScore(true));
        SmartDashboard.putNumber("Sim/RedScore", arena.getScore(false));
        SmartDashboard.putBoolean("Sim/HopperFeeding", hopper.isFeeding());
        SmartDashboard.putBoolean("Sim/StationaryAligned", StationaryAutoAimContinuous.atGoal);
        SmartDashboard.putBoolean("Sim/MovingAligned", AlignOnTheMoveNew.atGoal);
    }

    public int getShotsFired() {
        return shotsFired;
    }

    @Override
    public void close() {
        groundTruth.close();
        fuel.close();
        heldFuel.close();
        components.close();
        shooterPose.close();
        goal.close();
        movingGoal.close();
        field.close();
    }
}
