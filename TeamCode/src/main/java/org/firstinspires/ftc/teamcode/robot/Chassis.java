package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

// Mecanum drivetrain. Hardware config names: "lf", "rf", "lb", "rb"
public class Chassis {
    private Telemetry chassisTelemetry;
    private DcMotor leftFrontDrive, rightFrontDrive, leftBackDrive, rightBackDrive;

    // Internal power values kept as fields so they can be read for telemetry if needed
    private double leftFrontPower, rightFrontPower, leftBackPower, rightBackPower;

    // Initializes all 4 drive motors and sets their directions.
    // Call once in OpMode.init().
    public Chassis(HardwareMap hardwareMap, Telemetry telemetry){
        leftFrontDrive = hardwareMap.get(DcMotor.class, "lf");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "rf");
        leftBackDrive = hardwareMap.get(DcMotor.class, "lb");
        rightBackDrive = hardwareMap.get(DcMotor.class, "rb");

        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        // BRAKE stops the wheels from coasting past a PID target on momentum, which is what
        // causes oscillation ("dancing") right at the setpoint in ImuTurning/Odometry.
        leftFrontDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFrontDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBackDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBackDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // PERFORMANCE: bulk reads. With 6 encoder-bearing devices (4 drive motors +
        // 2 odometry pods) polled every loop, individual getCurrentPosition() calls
        // create one I2C/USB transaction each. AUTO caching reads everything on a
        // hub in a single transaction per loop instead.
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        this.chassisTelemetry = telemetry;
    }

    // Full mecanum drive. forward/strafe/rotate are in range [-1, 1].
    // Powers are normalized so no motor ever exceeds 1.0.
    // Set slow = true to cap all motors at 50% (useful for precise TeleOp movement).
    public void mecanumDrive(double forward, double strafe, double rotate, boolean slow){
        double denominator = Math.max(Math.abs(forward) + Math.abs(strafe) + Math.abs(rotate), 1);

        leftFrontPower = (forward + strafe + rotate) / denominator;
        rightFrontPower = (forward - strafe - rotate) / denominator;
        leftBackPower = (forward - strafe + rotate) / denominator;
        rightBackPower = (forward + strafe - rotate) / denominator;

        if(slow){
            leftFrontDrive.setPower(leftFrontPower * 0.5);
            rightFrontDrive.setPower(rightFrontPower * 0.5);
            leftBackDrive.setPower(leftBackPower * 0.5);
            rightBackDrive.setPower(rightBackPower * 0.5);
        }else{
            leftFrontDrive.setPower(leftFrontPower);
            rightFrontDrive.setPower(rightFrontPower);
            leftBackDrive.setPower(leftBackPower);
            rightBackDrive.setPower(rightBackPower);
        }
    }

    // Mecanum wheels strafe slower than they drive forward; this compensates in field-centric mode.
    private static final double STRAFE_CORRECTION = 1.1;

    // Field-centric mecanum drive: "forward" is always away from the driver, no matter
    // which way the robot faces. Chassis does not own the IMU — pass the heading in
    // from ImuTurning.getHeadingRadians().
    //   forward/strafe/rotate in range [-1, 1], powerCap in range [0, 1].
    public void fieldCentricDrive(double forward, double strafe, double rotate,
                                  double headingRadians, double powerCap){
        // Rotate the joystick vector by -heading (field frame -> robot frame)
        double cos = Math.cos(-headingRadians);
        double sin = Math.sin(-headingRadians);
        double robotStrafe  = (strafe * cos - forward * sin) * STRAFE_CORRECTION;
        double robotForward =  strafe * sin + forward * cos;

        mecanumDrive(robotForward * powerCap, robotStrafe * powerCap, rotate * powerCap, false);
    }

    // Drives all 4 motors at the same power. Positive = forward, negative = backward.
    public void move(double power){
        leftFrontDrive.setPower(power);
        rightFrontDrive.setPower(power);
        leftBackDrive.setPower(power);
        rightBackDrive.setPower(power);
    }
    // Strafes (slides) the robot sideways. Positive = right, negative = left.
    public void strafe(double power){
        leftFrontDrive.setPower(power);
        rightFrontDrive.setPower(-power);
        leftBackDrive.setPower(-power);
        rightBackDrive.setPower(power);
    }
    // Turns the robot in place. Positive = clockwise, negative = counterclockwise.
    // Used by ImuTurning for PID-controlled rotation.
    public void turn(double power){
        leftFrontDrive.setPower(power);
        rightFrontDrive.setPower(-power);
        leftBackDrive.setPower(power);
        rightBackDrive.setPower(-power);
    }

    // Cuts power to all motors immediately. Call at the end of any movement routine.
    public void stopChasis(){
        leftFrontDrive.setPower(0);
        rightFrontDrive.setPower(0);
        leftBackDrive.setPower(0);
        rightBackDrive.setPower(0);
    }
    // Encoder tick readers — used by Odometry for pose tracking.
    public int getLF() { return leftFrontDrive.getCurrentPosition(); }
    public int getRF() { return rightFrontDrive.getCurrentPosition(); }
    public int getLB() { return leftBackDrive.getCurrentPosition(); }
    public int getRB() { return rightBackDrive.getCurrentPosition(); }

    // Resets all encoder counts to 0 and puts motors back in RUN_WITHOUT_ENCODER mode.
    // Call before any odometry session starts.
    public void resetEncoders() {
        leftFrontDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightFrontDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftBackDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightBackDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        leftFrontDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightFrontDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftBackDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightBackDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }
}
