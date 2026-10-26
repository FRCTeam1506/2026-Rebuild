package frc.robot.utils.simulation;

import java.util.ArrayDeque;
import java.util.Queue;
import java.util.Random;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.Constants.SimConstants;
import frc.robot.Constants.VisionConstants;

/** Approximate tag visibility and delayed noisy poses using the existing Limelight NT interface. */
public class LimelightSimulation {
    private record Frame(double capturedAt, double[] pose, int tags, double area) {}

    private final AprilTagFieldLayout layout = AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded);
    private final Random noise = new Random(1506);
    private final NetworkTable[] cameras = {
        NetworkTableInstance.getDefault().getTable(VisionConstants.LL_LEFT),
        NetworkTableInstance.getDefault().getTable(VisionConstants.LL_RIGHT),
        NetworkTableInstance.getDefault().getTable(VisionConstants.LL_BACK)
    };
    private final java.util.List<Queue<Frame>> pending = java.util.List.of(
        new ArrayDeque<>(), new ArrayDeque<>(), new ArrayDeque<>());
    private double lastCapture = Double.NEGATIVE_INFINITY;

    public void update(Pose2d truth) {
        double now = Timer.getFPGATimestamp();
        if (now - lastCapture >= SimConstants.kVisionPeriodSec) {
            lastCapture = now;
            for (int i = 0; i < cameras.length; i++) {
                double yaw = truth.getRotation().getRadians() + Math.toRadians(SimConstants.kCameraYawDegrees[i]);
                int count = 0;
                double nearest = SimConstants.kCameraRangeMeters;
                for (var tag : layout.getTags()) {
                    var delta = tag.pose.getTranslation().toTranslation2d().minus(truth.getTranslation());
                    double angle = MathUtil.angleModulus(delta.getAngle().getRadians() - yaw);
                    if (delta.getNorm() <= SimConstants.kCameraRangeMeters
                            && Math.abs(angle) < Math.toRadians(SimConstants.kCameraFovDegrees / 2)) {
                        count++;
                        nearest = Math.min(nearest, delta.getNorm());
                    }
                }
                double area = count > 0 ? Math.max(0.06, 2 / Math.max(1, nearest * nearest)) : 0;
                double sigma = SimConstants.kVisionTranslationNoiseMeters;
                double[] pose = {truth.getX() + noise.nextGaussian() * sigma,
                    truth.getY() + noise.nextGaussian() * sigma, 0, 0, 0,
                    truth.getRotation().getDegrees(), 0, count, 0, nearest, area};
                pending.get(i).add(new Frame(now, pose, count, area));
            }
        }
        for (int i = 0; i < cameras.length; i++) {
            Queue<Frame> queue = pending.get(i);
            while (!queue.isEmpty() && now - queue.peek().capturedAt >= SimConstants.kVisionLatencySec) {
                Frame frame = queue.remove();
                // Timestamp is publication time; the helper subtracts total capture-to-publish latency.
                frame.pose[6] = (now - frame.capturedAt) * 1000;
                cameras[i].getEntry("botpose_orb_wpiblue").setDoubleArray(frame.pose);
                cameras[i].getEntry("botpose_wpiblue").setDoubleArray(frame.pose);
                cameras[i].getEntry("ta").setDouble(frame.area);
                cameras[i].getEntry("tv").setDouble(frame.tags > 0 ? 1 : 0);
            }
        }
    }

    public void reset() {
        pending.forEach(Queue::clear);
        lastCapture = Double.NEGATIVE_INFINITY;
        for (NetworkTable camera : cameras) {
            camera.getEntry("botpose_orb_wpiblue").setDoubleArray(new double[0]);
            camera.getEntry("botpose_wpiblue").setDoubleArray(new double[0]);
            camera.getEntry("ta").setDouble(0);
            camera.getEntry("tv").setDouble(0);
        }
    }
}
