
package com.MAutils.Swerve.Controllers;

import java.util.function.Supplier;

import com.MAutils.Logger.MALog;
import com.MAutils.Swerve.SwerveSystem;
import com.MAutils.Swerve.SwerveSystemConstants;
import com.MAutils.Swerve.Utils.SwerveController;
import com.pathplanner.lib.util.GeometryUtil;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import frc.robot.Subsystems.Vision.VisionConstants;

public class AngleAdjustController extends SwerveController {

    private PIDController pidController;
    private Supplier<Double> angleSupplier = () -> 0d;;
    private Supplier<Double> setPointSupplier = () -> 0d;;
    private double angleOffset = 0;
    private boolean isToggleSetPoint;
    private boolean atPoint = false;



    public AngleAdjustController(SwerveSystemConstants swerveSystem, PIDController pidController, boolean isToggleSetPoint) {
        super("Angle Adjust Controller");
        this.pidController = pidController;

        pidController.setSetpoint(angleOffset);
        //withGyroSupplier(() -> SwerveSystem.getInstance(swerveSystem).getAbsYaw()); //TODO GALDO
        //TODO just make it look lika a normal code init angleSupplier like a normal person

        this.isToggleSetPoint = isToggleSetPoint;
    }

    public AngleAdjustController(PIDController pidController, Supplier<Double> angleSupplier, boolean isToggleSetPoint) {
        super("Angle Adjust Controller");
        this.pidController = pidController;
        this.angleSupplier = angleSupplier;

        pidController.setSetpoint(angleOffset);
        this.isToggleSetPoint = isToggleSetPoint;

    }

    public AngleAdjustController withGyroSupplier(Supplier<Double> angleSupplier) { //TODO rename to setAngleSupplier
        this.angleSupplier = angleSupplier;
        return this;
    }

    public AngleAdjustController withPIDController(PIDController pidController) {
        this.pidController = pidController;
        return this;
    }

    public AngleAdjustController withSetPoint(double setPoint) {
        setPointSupplier = () -> setPoint;
        return this;
    }

    public AngleAdjustController withSetPoint(Supplier<Double> setPoint) {
        setPointSupplier = setPoint;
        return this;
    }

    public AngleAdjustController withAngleOffset(double angleOffset) {
        this.angleOffset = angleOffset;
        return this;
    }

    public void updateSpeeds() {
        pidController.setSetpoint(setPointSupplier.get() + angleOffset);
        double tempAngle = pidController.calculate(angleSupplier.get());
        if(isToggleSetPoint && atSetpoint()) {
            speeds.omegaRadiansPerSecond = 0;
        } else {
            speeds.omegaRadiansPerSecond = tempAngle ;
        }  
    }

    public boolean atSetpoint() {
        return atPoint = pidController.atSetpoint();
    }

    public double getSetpoint() {
        return pidController.getSetpoint();
    }

    @Override
    public void logController() {
        super.logController();
        MALog.log("Subsystems/Swerve/Controllers/Angle Adjust Controller/Set Point", pidController.getSetpoint());
        MALog.log("Subsystems/Swerve/Controllers/Angle Adjust Controller/At Point", pidController.atSetpoint());
    }
}
