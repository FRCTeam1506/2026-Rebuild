// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import java.util.Arrays;

import com.ctre.phoenix6.HootAutoReplay;
import com.ctre.phoenix6.Utils;
import com.pathplanner.lib.commands.PathfindingCommand;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.networktables.StructSubscriber;
import edu.wpi.first.networktables.TimestampedObject;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.FieldConstants;
import frc.robot.Constants.VisionConstants;

import org.ironmaple.simulation.SimulatedArena;

public class Robot extends TimedRobot {
    //VIO for OpenVINS
    private static boolean justReset = false;

    private static final Transform3d ROBOT_TO_CAM =
        new Transform3d(
            new Translation3d(-0.25, 0.25, 0),
            new Rotation3d(0.0, Units.degreesToRadians(-20.0), Units.degreesToRadians(180))); //roll, pitch, yaw



    private static final StructPublisher<Pose2d> vioFieldPosePub =
    NetworkTableInstance.getDefault()
        .getTable("OpenVINS")
        .getStructTopic("fieldPose", Pose2d.struct)
        .publish();

    private static final StructSubscriber<Pose3d> vioSub =
        NetworkTableInstance.getDefault()
            .getTable("OpenVINS")
            .getStructTopic("pose3d", Pose3d.struct)
            .subscribe(new Pose3d());
    private static Pose2d vioOrigin = new Pose2d();
    private long lastTimestampUs = 0;

    private Command m_autonomousCommand;

    private final RobotContainer m_robotContainer;

    /* log and replay timestamp and joystick data */
    private final HootAutoReplay m_timeAndJoystickReplay = new HootAutoReplay()
        .withTimestampReplay()
        .withJoystickReplay();

    private final boolean kUseLimelight = true;

    /*
     * Publishes maple-sim's ground-truth robot pose to NetworkTables so AdvantageScope can draw the
     * "actual" robot. The odometry ESTIMATE is already published on DriveState/Pose by Telemetry;
     * showing both side-by-side is how you see pose-estimation drift. Only written in simulation.
     */
    private final StructPublisher<Pose2d> m_simGroundTruthPosePublisher =
        NetworkTableInstance.getDefault().getStructTopic("MapleSim/GroundTruthPose", Pose2d.struct).publish();

    /*
     * Sim-only visualization of the maple-sim "Fuel" game pieces. m_simField draws them as 2D
     * markers in the simgui/Glass Field2d widget; m_fuelPublisher exposes full 3D poses on
     * NetworkTables for AdvantageScope. Both are only written in simulation.
     */
    private final Field2d m_simField = new Field2d();
    private final StructArrayPublisher<Pose3d> m_fuelPublisher =
        NetworkTableInstance.getDefault().getStructArrayTopic("MapleSim/Fuel", Pose3d.struct).publish();

    private final edu.wpi.first.math.filter.LinearFilter xFilter = edu.wpi.first.math.filter.LinearFilter.movingAverage(5);
    private final edu.wpi.first.math.filter.LinearFilter yFilter = edu.wpi.first.math.filter.LinearFilter.movingAverage(5);



    public Robot() {
        m_robotContainer = new RobotContainer();
        SmartDashboard.putData("Sim/Field", m_simField);

        // Seed starting Fuel immediately in sim, so it's on the field before autonomousInit()
        // ever runs (autonomousInit() also calls this to reset between auto runs).
        if (Utils.isSimulation()) {
            SimulatedArena.getInstance().resetFieldForAuto();
        }
    }

    public void robotInit() {
        PathfindingCommand.warmupCommand().schedule();
    }

    public static void setFieldPose(Pose2d knownFieldPose) {
        Pose2d robotInVio = getRawRobotInVio();
        Rotation2d rotOffset = knownFieldPose.getRotation().minus(robotInVio.getRotation());
        Translation2d transOffset =
            knownFieldPose.getTranslation().minus(robotInVio.getTranslation().rotateBy(rotOffset));
        vioOrigin = new Pose2d(transOffset, rotOffset);
        justReset = true;
        vioFieldPosePub.set(knownFieldPose);
    }
    private static final Transform2d ROBOT_TO_CAM_2D =
        new Transform2d(new Translation2d(-0.25, 0.25), Rotation2d.fromDegrees(180.0));

    private static Pose2d getRawRobotInVio() {
        return vioSub.get().toPose2d().transformBy(ROBOT_TO_CAM_2D.inverse());
    }

    @Override
    public void robotPeriodic() {
        
        //SmartDashboard.putNumber("auto align heading", m_robotContainer.drivetrain.getState().Pose.getRotation().getDegrees());
        //SmartDashboard.putNumber("heading", );


        m_timeAndJoystickReplay.update();
        CommandScheduler.getInstance().run();

        /*
         * This example of adding Limelight is very simple and may not be sufficient for on-field use.
         * Users typically need to provide a standard deviation that scales with the distance to target
         * and changes with number of tags available.
         *
         * This example is sufficient to show that vision integration is possible, though exact implementation
         * of how to use vision should be tuned per-robot and to the team's specification.
         */
        if (kUseLimelight) {
        var driveState = m_robotContainer.drivetrain.getState();
        double headingDeg = driveState.Pose.getRotation().getDegrees();
        double pigeonYaw = m_robotContainer.drivetrain.getPigeon2().getYaw().getValueAsDouble();
        double omegaRps = Units.radiansToRotations(driveState.Speeds.omegaRadiansPerSecond);
        double yawRateDegPerSec = Math.toDegrees(driveState.Speeds.omegaRadiansPerSecond);
        //m_robotContainer.drivetrain.setVisionMeasurementStdDevs(VecBuilder.fill(999999, 999999, 999999)); //consider 0.15

        SmartDashboard.putNumber("Pigeon Yaw LL", pigeonYaw);
        SmartDashboard.putNumber("Pose Yaw LL", headingDeg);

        LimelightHelpers.SetRobotOrientation(VisionConstants.LL_LEFT, headingDeg, 0, 0, 0, 0, 0); 
        var llMeasurement_left = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(VisionConstants.LL_LEFT); //TEST THIS //mt2

        LimelightHelpers.SetRobotOrientation(VisionConstants.LL_RIGHT, headingDeg, 0, 0, 0, 0, 0);
        var llMeasurement_right = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(VisionConstants.LL_RIGHT); //mt2

        //LimelightHelpers.SetRobotOrientation(VisionConstants.LL_BACK, headingDeg, 0, 0, 0, 0, 0);
        var llMeasurement_back = LimelightHelpers.getBotPoseEstimate_wpiBlue(VisionConstants.LL_BACK);
        
        //note to self: currently testing that adding limelight pose estimates to pose works at all - bring back if they don't.
        // if (llMeasurement_left != null && llMeasurement_left.tagCount > 0 && Math.abs(omegaRps) < 2.0 && LimelightHelpers.getTA(VisionConstants.LL_LEFT) > 0.05)  { //0.1 //&& LimelightHelpers.getTA(VisionConstants.LL_LEFT) > 0.33
        //     m_robotContainer.drivetrain.addVisionMeasurement(llMeasurement_left.pose, llMeasurement_left.timestampSeconds);
        // } else if (llMeasurement_right != null && llMeasurement_right.tagCount > 0 && Math.abs(omegaRps) < 2.0 && LimelightHelpers.getTA(VisionConstants.LL_RIGHT) > 0.05 ) { //0.1
        //     m_robotContainer.drivetrain.addVisionMeasurement(llMeasurement_right.pose, llMeasurement_right.timestampSeconds);
        // }

        // if (llMeasurement_back != null && llMeasurement_back.tagCount > 0 && Math.abs(omegaRps) < 2.0 && LimelightHelpers.getTA(VisionConstants.LL_BACK) > 0.05) {
        //     //m_robotContainer.drivetrain.addVisionMeasurement(llMeasurement_back.pose, llMeasurement_back.timestampSeconds);
        // }

    }
    
        TimestampedObject<Pose3d> sample = vioSub.getAtomic();
    if (sample.timestamp != 0 && sample.timestamp != lastTimestampUs) {
        lastTimestampUs = sample.timestamp;

        Pose2d robotInVio = sample.value.toPose2d().transformBy(ROBOT_TO_CAM_2D.inverse());
        Pose2d fieldPose = vioOrigin.transformBy(new Transform2d(Pose2d.kZero, robotInVio));
        Pose2d currentRobotPose = m_robotContainer.drivetrain.getState().Pose;

        // Run justReset check BEFORE the jump guard so manual resets aren't overwritten
        double distError = fieldPose.getTranslation().getDistance(currentRobotPose.getTranslation());
        if (justReset) {
            justReset = false;
        } else if (Double.isNaN(distError) || distError > 0.5) {
            setFieldPose(currentRobotPose);
            return;
        }

        double timestampSec = Utils.fpgaToCurrentTime(sample.timestamp / 1_000_000.0);
        m_robotContainer.drivetrain.addVisionMeasurement(
            fieldPose, timestampSec, VecBuilder.fill(0.08, 0.08, 999999.0));
        vioFieldPosePub.set(fieldPose);
    }


    var state = m_robotContainer.drivetrain.getState();
    
    
    //consider this to help smooth out speeds
    ChassisSpeeds rawFieldSpeeds = ChassisSpeeds.fromRobotRelativeSpeeds(state.Speeds, state.Pose.getRotation());

    double smoothVX = xFilter.calculate(rawFieldSpeeds.vxMetersPerSecond);
    double smoothVY = yFilter.calculate(rawFieldSpeeds.vyMetersPerSecond);
    ChassisSpeeds filteredSpeeds = new ChassisSpeeds(smoothVX, smoothVY, rawFieldSpeeds.omegaRadiansPerSecond);

    //FieldConstants.updateMovingTarget(state.Pose, filteredSpeeds);
    
    FieldConstants.updateActiveGoal(m_robotContainer.drivetrain.getState().Pose);

    FieldConstants.updateMovingTarget(state.Pose, ChassisSpeeds.fromRobotRelativeSpeeds(state.Speeds, state.Pose.getRotation()));


    SmartDashboard.putString("Zone/Current", FieldConstants.currentZone.toString());
    SmartDashboard.putBoolean("Zone/isHub", FieldConstants.currentZone == FieldConstants.FieldZone.HUB);
    SmartDashboard.putBoolean("Zone/isMailing", 
        FieldConstants.currentZone == FieldConstants.FieldZone.MAILING_LEFT || 
        FieldConstants.currentZone == FieldConstants.FieldZone.MAILING_RIGHT);
    
    SmartDashboard.putNumber("Zone/DistToActiveGoal", FieldConstants.distToGoal);
    }

    @Override
    public void disabledInit() {}

    @Override
    public void disabledPeriodic() {}

    @Override
    public void disabledExit() {}

    @Override
    public void autonomousInit() {
        //FieldConstants.allianceColor = DriverStation.getAlliance().isPresent() && DriverStation.getAlliance().get() == Alliance.Red;
        // Not needed: goal locattion is updated in shooter periodic
        //boolean isRed = DriverStation.getAlliance().isPresent() && DriverStation.getAlliance().get() == Alliance.Red;
        //  FieldConstants.goalLocation = isRed ? 
        //     new Translation2d(FieldConstants.goalRedX, FieldConstants.goalRedY) : 
        //     new Translation2d(FieldConstants.goalBlueX, FieldConstants.goalBlueY);
        
        // In sim, reset the field so all Fuel returns to its match-start layout each auto run.
        if (Utils.isSimulation()) {
            SimulatedArena.getInstance().resetFieldForAuto();
        }

        m_autonomousCommand = m_robotContainer.getAutonomousCommand();

        if (m_autonomousCommand != null) {
            CommandScheduler.getInstance().schedule(m_autonomousCommand);
        }
    }

    @Override
    public void autonomousPeriodic() {}

    @Override
    public void autonomousExit() {}

    @Override
    public void teleopInit() {
    //FieldConstants.allianceColor = DriverStation.getAlliance().isPresent() && DriverStation.getAlliance().get() == Alliance.Red;
    //boolean isRed = DriverStation.getAlliance().isPresent() && DriverStation.getAlliance().get() == Alliance.Red;
        // FieldConstants.goalLocation = isRed ? 
        // new Translation2d(FieldConstants.goalRedX, FieldConstants.goalRedY) : 
        // new Translation2d(FieldConstants.goalBlueX, FieldConstants.goalBlueY);

        if (m_autonomousCommand != null) {
            CommandScheduler.getInstance().cancel(m_autonomousCommand);
        }

    }

    @Override
    public void teleopPeriodic() {

    }

    @Override
    public void teleopExit() {}

    @Override
    public void testInit() {
        CommandScheduler.getInstance().cancelAll();
    }

    @Override
    public void testPeriodic() {}

    @Override
    public void testExit() {}

    @Override
    public void simulationPeriodic() {
        /*
         * maple-sim steps its physics on the drivetrain's own notifier thread (see
         * CommandSwerveDrivetrain.startSimThread). Here we just read the resulting ground-truth pose
         * and publish it for visualization. getSimulatedPose() returns null outside of sim, but
         * simulationPeriodic() only ever runs in sim, so it will be non-null here.
         */
        Pose2d groundTruth = m_robotContainer.drivetrain.getSimulatedPose();
        if (groundTruth != null) {
            m_simGroundTruthPosePublisher.set(groundTruth);
        }

        /*
         * Publish the Fuel game pieces that maple-sim is already simulating. The 2026 arena spawns
         * a full field of Fuel on construction; this just makes it visible. Pose3d[] -> NT for
         * AdvantageScope, and 2D markers -> the Field2d widget for simgui/Glass.
         */
        Pose3d[] fuel = SimulatedArena.getInstance().getGamePiecesArrayByType("Fuel");
        Pose3d[] fuelFiltered = Arrays.copyOf(fuel, Math.min(fuel.length, 10));
        m_fuelPublisher.set(fuelFiltered);
        m_simField.getObject("Fuel").setPoses(
            Arrays.stream(fuelFiltered).map(Pose3d::toPose2d).toList());
    }
}
