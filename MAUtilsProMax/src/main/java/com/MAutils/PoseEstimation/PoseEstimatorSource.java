package com.MAutils.PoseEstimation;

import com.MAutils.Logger.MALog;
import com.MAutils.PoseEstimation.Helpers.Measurement;
import com.MAutils.Utils.Constants;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.interpolation.TimeInterpolatableBuffer;

public class PoseEstimatorSource {

    public static final double BUFFER_DURATION = 1.5; // seconds

    private final TimeInterpolatableBuffer<Measurement> buffer =
        TimeInterpolatableBuffer.createBuffer(
            (startValue, endValue, t) -> {
                Twist2d interpolatedTwist = new Twist2d(
                    MathUtil.interpolate(startValue.twist.dx, endValue.twist.dx, t),
                    MathUtil.interpolate(startValue.twist.dy, endValue.twist.dy, t),
                    MathUtil.interpolate(startValue.twist.dtheta, endValue.twist.dtheta, t)
                );

                double interpolatedFomXY = MathUtil.interpolate(startValue.fomXY, endValue.fomXY, t);
                double interpolatedFomTheta = MathUtil.interpolate(startValue.fomTheta, endValue.fomTheta, t);
                double interpolatedTimestamp = MathUtil.interpolate(startValue.timestamp, endValue.timestamp, t);
                boolean canReaset = endValue.canReaset;
                Pose2d pose = endValue.pose;

                return new Measurement(
                    interpolatedTwist,
                    interpolatedFomXY,
                    interpolatedFomTheta,
                    interpolatedTimestamp,
                    canReaset,
                    pose
                );
            },
            BUFFER_DURATION
        );

    private final Double fomXY;
    private final Double fomTheta;
    public final String name;
    public static boolean reaset;


    public PoseEstimatorSource(String name, Double fomXY, Double fomTheta) {
        this.fomXY = fomXY;
        this.fomTheta = fomTheta;
        this.name = name;
    }

    private final void addMeasurement(Twist2d delta, double fomXY, double fomTheta, double timestamp, boolean canReaset, Pose2d pose) {
        if (fomXY <= Constants.MIN_FOM_VALUE) fomXY = 0.0;
        if (fomTheta <= Constants.MIN_FOM_VALUE) fomTheta = 0.0;
        Measurement p = new Measurement(delta, fomXY, fomTheta, timestamp, canReaset, pose);
        buffer.addSample(timestamp, p);
    }

    public void capture(Twist2d twist2d, double timestamp, double fomTheta, double fomXY, boolean isHardReset, Pose2d p, boolean canReaset) {
        if (isHardReset && p != null) {
            PoseEstimator.resetPose(p);
            reaset = isHardReset;
            MALog.log("Pose Estimator/Sources/" + name + "/HardReaset", true);
            return;
        }

        Twist2d delta = safeTwist(twist2d);
        double fxy = safeFom(fomXY);
        double fth = safeFom(fomTheta);

        MALog.log("Pose Estimator/Sources/" + name + "/Twist/X", delta.dx);
        MALog.log("Pose Estimator/Sources/" + name + "/Twist/Y", delta.dy);
        MALog.log("Pose Estimator/Sources/" + name + "/Twist/Theta", delta.dtheta);
        MALog.log("Pose Estimator/Sources/" + name + "/FOM XY", fxy);
        MALog.log("Pose Estimator/Sources/" + name + "/FOM Theta", fth);
        MALog.log("Pose Estimator/Sources/" + name + "/Timestemp", timestamp);
        MALog.log("Pose Estimator/Sources/" + name + "/HardReaset", isHardReset);

        addMeasurement(delta, fxy, fth, timestamp, canReaset, p);
    }

    public void capture(Twist2d twist2d, double timestamp, double fomTheta, double fomXY, Pose2d p, boolean canReaset) {
        capture(twist2d, timestamp, fomTheta, fomXY, false, p, canReaset);
    }

    private Twist2d safeTwist(Twist2d t) {
        if (t == null) return new Twist2d(0.0, 0.0, 0.0);
        double dx = Double.isFinite(t.dx) ? t.dx : 0.0;
        double dy = Double.isFinite(t.dy) ? t.dy : 0.0;
        double dth = Double.isFinite(t.dtheta) ? t.dtheta : 0.0;
        return new Twist2d(dx, dy, dth);
    }

    private double safeFom(Double v) {
        if (v == null || !Double.isFinite(v) || v < 0.0) return 0.0;
        return v;
    }

    public Measurement getMeasurement(double timestamp) {
        return buffer.getSample(timestamp).orElse(null);
    }

    public static boolean isReaset() {
        return reaset;
    }
}