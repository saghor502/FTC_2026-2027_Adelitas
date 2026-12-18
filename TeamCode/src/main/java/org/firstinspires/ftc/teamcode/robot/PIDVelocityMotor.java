package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

public class PIDVelocityMotor {
    private final DcMotorEx motor;
    private double targetVelocity = 0;  // ticks/sec
    private double kP, kI, kD, kF;

    public PIDVelocityMotor(HardwareMap hardwareMap, String name, DcMotorSimple.Direction direction,
                            double kP, double kI, double kD, double kF) {
        motor = hardwareMap.get(DcMotorEx.class, name);
        motor.setDirection(direction);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // let the flywheel coast
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        applyPIDF(kP, kI, kD, kF);
    }

    /** Updates the PIDF gains. Only talks to the hub when a value changed. */
    public void setPIDF(double kP, double kI, double kD, double kF) {
        if (kP != this.kP || kI != this.kI || kD != this.kD || kF != this.kF) {
            applyPIDF(kP, kI, kD, kF);
        }
    }

    private void applyPIDF(double kP, double kI, double kD, double kF) {
        this.kP = kP; this.kI = kI; this.kD = kD; this.kF = kF;
        motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(kP, kI, kD, kF));
    }

    /** Sets the target speed in encoder ticks per second. 0 stops the motor. */
    public void setTargetVelocity(double ticksPerSecond) {
        targetVelocity = ticksPerSecond;
        motor.setVelocity(ticksPerSecond);
    }

    public double getTargetVelocity() {
        return targetVelocity;
    }

    /** Current measured speed in ticks per second. */
    public double getVelocity() {
        return motor.getVelocity();
    }

    /** True when the motor has reached at least {@code minPercent} (0..1) of its target. */
    public boolean isAtTarget(double minPercent) {
        if (targetVelocity == 0) return false;
        return Math.abs(getVelocity()) >= Math.abs(targetVelocity) * minPercent;
    }

    public void stop() {
        setTargetVelocity(0);
    }
}
