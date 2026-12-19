package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

// Speeding up is immediate. Slowing down ramps the target so the PID doesn't brake hard.
// Stopping (target 0) just cuts power and lets the flywheel coast.
// Call update() every loop.
public class PIDVelocityMotor {
    private final DcMotorEx motor;
    private double targetVelocity = 0;     // ticks/sec the caller asked for
    private double commandedVelocity = 0;  // ticks/sec actually sent to the hub (ramps down to target)
    private double maxDeceleration = 500;  // ticks/sec per second
    private boolean coasting = true;
    private final ElapsedTime rampTimer = new ElapsedTime();
    private double kP, kI, kD, kF;

    public PIDVelocityMotor(HardwareMap hardwareMap, String name, DcMotorSimple.Direction direction,
                            double kP, double kI, double kD, double kF) {
        motor = hardwareMap.get(DcMotorEx.class, name);
        motor.setDirection(direction);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // let the flywheel coast
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPower(0);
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

    /** How fast the target is allowed to drop, in ticks/sec per second. */
    public void setMaxDeceleration(double ticksPerSecondSquared) {
        maxDeceleration = ticksPerSecondSquared;
    }

    /** Sets the target speed in encoder ticks per second. 0 stops the motor (coasting). */
    public void setTargetVelocity(double ticksPerSecond) {
        if (ticksPerSecond == targetVelocity) return;
        targetVelocity = ticksPerSecond;

        if (ticksPerSecond == 0) {
            coast();
            return;
        }

        if (coasting) {
            // Flywheel may still be spinning: ramp down from its real speed if it's above target
            motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            coasting = false;
            commandedVelocity = Math.max(ticksPerSecond, Math.abs(getVelocity()));
        } else if (ticksPerSecond > commandedVelocity) {
            commandedVelocity = ticksPerSecond;  // speeding up: go straight there
        }
        // Slowing down: update() lowers commandedVelocity gradually
        rampTimer.reset();
        motor.setVelocity(commandedVelocity);
    }

    /** Call every loop. Ramps the commanded speed down toward the target. */
    public void update() {
        double dt = rampTimer.seconds();
        rampTimer.reset();
        if (coasting || commandedVelocity <= targetVelocity) return;

        commandedVelocity = Math.max(targetVelocity, commandedVelocity - maxDeceleration * dt);
        motor.setVelocity(commandedVelocity);
    }

    private void coast() {
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPower(0);
        commandedVelocity = 0;
        coasting = true;
    }

    public double getTargetVelocity() {
        return targetVelocity;
    }

    /** Current measured speed in ticks per second. */
    public double getVelocity() {
        return motor.getVelocity();
    }

    /** True when the speed is within (1 - minPercent) of the target, above or below. */
    public boolean isAtTarget(double minPercent) {
        if (targetVelocity == 0) return false;
        double error = Math.abs(Math.abs(getVelocity()) - Math.abs(targetVelocity));
        return error <= Math.abs(targetVelocity) * (1 - minPercent);
    }

    public void stop() {
        setTargetVelocity(0);
    }
}
