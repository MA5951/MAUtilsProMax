
package com.MAutils.PoseEstimation.Helpers;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Twist2d;

public class Measurement {

    public final Twist2d twist;
    public final double fomXY, fomTheta, timestamp;
    public final boolean canReaset;
    public final Pose2d pose;


        public Measurement(Twist2d t, double fXY, double fTh, double ts, boolean canReaset, Pose2d p) {
            twist = t; 
            fomXY = fXY; 
            fomTheta = fTh; 
            timestamp = ts;
            this.canReaset = canReaset;
            pose = p;
        }
}
