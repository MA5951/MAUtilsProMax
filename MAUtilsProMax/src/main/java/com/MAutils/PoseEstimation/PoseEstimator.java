package com.MAutils.PoseEstimation;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.NavigableMap;
import java.util.TreeMap;

import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;

import com.MAutils.Logger.MALog;
import com.MAutils.Logger.TelemetryLogger;
import com.MAutils.PoseEstimation.Helpers.HistoryEntry;
import com.MAutils.PoseEstimation.Helpers.Measurement;
import com.MAutils.Utils.Constants;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.Robot;
import frc.robot.Util.Field;

public class PoseEstimator {

    private static final double MAX_TRANSLATION_VEL_MPS = 8.0;
    private static final double MAX_ANGULAR_VEL_RADPS = 14.0;

    private static final List<PoseEstimatorSource> sources = new ArrayList<>();

    private static SwerveDriveSimulation swerveSim = null;
    private static boolean outOfFieldBool = false;

    private static Pose2d poseBeforeHistory = new Pose2d();

    private static final NavigableMap<Double, HistoryEntry> history = new TreeMap<>();

    private static Pose2d currentPose = new Pose2d();
    private static double lastUpdateTime;

    public static void setSwerveSim(SwerveDriveSimulation sim) {
        swerveSim = sim;
    }

    public static void resetOutOfFieldFlag() {
        outOfFieldBool = false;
    }

    public static boolean isOutOfFieldFlag() {
        return outOfFieldBool;
    }

    public static void resetPose(Pose2d newPose) {
        double now = Timer.getFPGATimestamp();
        history.clear();
        poseBeforeHistory = newPose;
        currentPose = newPose;
        lastUpdateTime = now;

        TelemetryLogger.logPoseEstimator(
            "Pose reset - X:" + newPose.getX()
            + " Y:" + newPose.getY()
            + " O:" + newPose.getRotation().getDegrees()
        );

        if (!Robot.isReal() && swerveSim != null) {
            swerveSim.setSimulationWorldPose(newPose);
        }
    }

    public static void addSource(PoseEstimatorSource src) {
        TelemetryLogger.logPoseEstimator("Added source: " + src.name);
        sources.add(src);
    }

    public static void update() {
        applyAtTime(Timer.getFPGATimestamp());
    }

    public static Pose2d getCurrentPose() {
        if (currentPose == null) {
            return new Pose2d(-1, -1, new Rotation2d());
        }
        return currentPose;
    }

    public static Pose2d getPoseLookAhead(double time, ChassisSpeeds speedsRobotRelative) {
        return currentPose.exp(
            new Twist2d(
                speedsRobotRelative.vxMetersPerSecond * time,
                speedsRobotRelative.vyMetersPerSecond * time,
                speedsRobotRelative.omegaRadiansPerSecond * time
            )
        );
    }

    public static Pose2d getPoseAt(double queryTime) {
        Pose2d pose = poseBeforeHistory;

        MALog.log("PE/poseBeforeHistory", pose);

        for (HistoryEntry entry : history.headMap(queryTime, true).values()) {
            pose = pose.exp(entry.twist);
        }

        return pose;
    }

    private static void applyAtTime(double timestamp) {
        Twist2d fusedTwist = calculateTwist2d(timestamp);
        Pose2d candidate = currentPose.exp(fusedTwist);

        MALog.log("Pose Estimator/Candidate", candidate);
        MALog.log("PE/ isInHubBlue", Field.HUB_BLUE.contains(candidate.getTranslation()));
        MALog.log("PE/ isInHubRed", Field.HUB_RED.contains(candidate.getTranslation()));
        MALog.log("PE/ isOutField", !Field.ALLOWED_FIELD.contains(candidate.getTranslation()));

        if (Field.ALLOWED_FIELD.contains(candidate.getTranslation())
            && !Field.HUB_BLUE.contains(candidate.getTranslation())
            && !Field.HUB_RED.contains(candidate.getTranslation())) {

            currentPose = candidate;
            history.put(timestamp, new HistoryEntry(timestamp, fusedTwist));
            lastUpdateTime = timestamp;

            cleanupHistory(Timer.getFPGATimestamp());
            MALog.log("Pose Estimator/Current Pose", currentPose);
            MALog.log("Pose Estimator/update?", true);
        } else {
            outOfFieldBool = true;
            MALog.log("Pose Estimator/update?, outside of field boundries", false);
        }
    }

    private static Twist2d calculateTwist2d(double timestamp) {
        double sumFomXY = 0.0;
        double sumFomTheta = 0.0;

        double dx = 0.0;
        double dy = 0.0;
        double dTheta = 0.0;

        Rotation2d robotHeading = currentPose.getRotation();

        for (PoseEstimatorSource src : sources) {
            Measurement meas = src.getMeasurement(timestamp);
            if (meas == null) {
                continue;
            }

            double fXY = Math.max(0.0, meas.fomXY);
            double fTh = Math.max(0.0, meas.fomTheta);

            if (meas.canReaset && meas.pose != null) {
                // ההפרש במערכת הצירים של המגרש: מיקום הליימלייט פחות המיקום הנוכחי
                Translation2d fieldDelta = meas.pose.getTranslation().minus(currentPose.getTranslation());
                // המרה למערכת הצירים של הרובוט עבור Pose2d.exp
                Translation2d robotDelta = fieldDelta.rotateBy(robotHeading.unaryMinus());

                if (fXY > Constants.MIN_FOM_VALUE) {
                    dx += robotDelta.getX() * fXY;
                    dy += robotDelta.getY() * fXY;
                    sumFomXY += fXY;
                }

                // אם בעתיד תרצה גם תיקון זווית מהליימלייט עם FOM > 0:
                if (fTh > Constants.MIN_FOM_VALUE) {
                    double angleErrorRad = meas.pose.getRotation().minus(robotHeading).getRadians();
                    dTheta += angleErrorRad * fTh;
                    sumFomTheta += fTh;
                }
            } else if (meas.twist != null) {
                if (fXY > Constants.MIN_FOM_VALUE) {
                    dx += meas.twist.dx * fXY;
                    dy += meas.twist.dy * fXY;
                    sumFomXY += fXY;
                }

                if (fTh > Constants.MIN_FOM_VALUE) {
                    dTheta += meas.twist.dtheta * fTh;
                    sumFomTheta += fTh;
                }
            }
        }

        final boolean hasXY = sumFomXY > Constants.MIN_FOM_VALUE;
        final boolean hasTh = sumFomTheta > Constants.MIN_FOM_VALUE;

        MALog.log("Pose Estimator/sumofFOM/XY", sumFomXY);
        MALog.log("Pose Estimator/sumofFOM/Theta", sumFomTheta);

        double outDx = hasXY ? (dx / sumFomXY) : 0.0;
        double outDy = hasXY ? (dy / sumFomXY) : 0.0;
        double outDTh = hasTh ? (dTheta / sumFomTheta) : 0.0;

        Twist2d result = new Twist2d(outDx, outDy, outDTh);
        if (lastUpdateTime > 0.0 && timestamp > lastUpdateTime) {
            result = clampTwistByDt(result, timestamp - lastUpdateTime);
        }

        MALog.log("Pose Estimator/Total Twist/X", result.dx);
        MALog.log("Pose Estimator/Total Twist/Y", result.dy);
        MALog.log("Pose Estimator/Total Twist/Theta", result.dtheta);

        return result;
    }

    private static Twist2d clampTwistByDt(Twist2d t, double dt) {
        if (dt <= 0.0) return t;

        double maxDx = MAX_TRANSLATION_VEL_MPS * dt;
        double maxDy = MAX_TRANSLATION_VEL_MPS * dt;
        double maxDTheta = MAX_ANGULAR_VEL_RADPS * dt;

        double dx = Math.max(-maxDx, Math.min(maxDx, t.dx));
        double dy = Math.max(-maxDy, Math.min(maxDy, t.dy));
        double dtheta = Math.max(-maxDTheta, Math.min(maxDTheta, t.dtheta));

        return new Twist2d(dx, dy, dtheta);
    }

    private static void cleanupHistory(double currentTime) {
        double oldestAllowedTime = currentTime - PoseEstimatorSource.BUFFER_DURATION;

        if (history.isEmpty()) return;

        Double firstValidTime = history.ceilingKey(oldestAllowedTime);
        if (firstValidTime == null) {
            return;
        }

        Map.Entry<Double, HistoryEntry> lastRemoved = history.lowerEntry(firstValidTime);
        if (lastRemoved != null) {
            poseBeforeHistory = getPoseAt(lastRemoved.getKey());
        }

        history.headMap(firstValidTime, false).clear();
    }
}