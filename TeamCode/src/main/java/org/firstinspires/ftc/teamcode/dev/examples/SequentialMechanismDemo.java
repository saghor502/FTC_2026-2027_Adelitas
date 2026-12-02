package org.firstinspires.ftc.teamcode.dev.examples;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.robot.Chassis;
import org.firstinspires.ftc.teamcode.robot.ImuTurning;
import org.firstinspires.ftc.teamcode.robot.Odometry;
import org.firstinspires.ftc.teamcode.robot.Robot;

// DELETE THIS FILE when the real autonomous is written.
//
// Unlike the OpMode/state-machine examples (ImuTurningTuner, OdometryNavigationExample), this one
// extends LinearOpMode: the whole routine is just one method, top to bottom, with blocking calls
// like sleep() allowed. There's no "current state" to track — the next line only runs once the
// previous one is done. Read this file like a script/recipe, not like a switch(state).
//
// Purpose: a minimal demo of driving the chassis AND the non-drive mechanisms (intake, launcher)
// from the same simple sequential script, so it's obvious how Chassis/ImuTurning/Odometry/Robot
// compose together without any BFS/PID navigation complexity getting in the way.
//
// SEQUENCE:
//   1. Drive straight forward WHILE running the intake at the same time (concurrent, not
//      sequential — the intake starts the instant navigatePath() starts, both stop together).
//      Driven by Odometry's planPath()/navigatePath(), not blind power+sleep() driving.
//   2. Turn 90 degrees left (via ImuTurning's PID point-turn).
//   3. Spin up the launcher flywheel, hold it for 5 seconds, then turn it off.
@Disabled
@Autonomous(name = "Sequential Mechanism Demo", group = "Adelitas Examples")
public class SequentialMechanismDemo extends LinearOpMode {

    private static final long LAUNCHER_HOLD_MS = 5000;
    private static final double INTAKE_POWER    = 1.0;

    // Step 1 target, relative to wherever the robot physically is at START (see resetPose(0,0,0)
    // below) — not inches on the real field, this demo doesn't know where it's actually placed.
    private static final double STEP1_TARGET_X_INCHES = 24;

    @Override
    public void runOpMode() {
        Chassis    chassis    = new Chassis(hardwareMap, telemetry);
        ImuTurning imuTurning = new ImuTurning(hardwareMap, telemetry, chassis);
        Odometry   odometry   = new Odometry(hardwareMap, telemetry, chassis, imuTurning);
        Robot      robot      = new Robot(hardwareMap, telemetry);

        telemetry.addLine("Sequential Mechanism Demo — ready. Point the robot the way you want to call \"forward\".");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        // (0,0,0) now means "wherever the robot is physically positioned/pointed" — not a stale
        // reading left over from a previous run. resetPose() also calls imuTurning.resetYaw()
        // internally, so this covers both odometry pose and IMU heading in one call.
        odometry.resetPose(0, 0, 0);

        // 1. Drive straight forward and run the intake at the same time — both start together,
        //    both stop together, instead of one finishing before the other starts.
        telemetry.addLine("Step 1: driving forward with intake running...");
        telemetry.update();
        robot.setIntakePower(INTAKE_POWER);
        odometry.planPath(STEP1_TARGET_X_INCHES, 0, 0);
        while (opModeIsActive()) {
            odometry.update();
            if (!odometry.navigatePath()) break;
            telemetry.addData("Pose", "(%.2f\", %.2f\") %.1f°", odometry.getX(), odometry.getY(), odometry.getHeadingDeg());
            telemetry.update();
        }
        robot.setIntakePower(robot.STOP_SPEED);

        // 2. Turn 90 degrees left. startTurn() once, then update() every loop until it settles —
        //    same usage pattern as ImuTurningTuner, just called inline instead of via a state.
        telemetry.addLine("Step 2: turning 90 degrees left...");
        telemetry.update();
        imuTurning.startTurn(90);
        while (opModeIsActive() && imuTurning.update()) {
            telemetry.addData("Heading", "%.1f°", imuTurning.getHeading());
            telemetry.update();
        }

        // 3. Spin up the launcher, hold it at speed for 5 seconds, then turn it off.
        //    setLauncherVelocity() spins the flywheel directly — no feeding/firing involved here,
        //    this demo is only about the flywheel motor itself turning on and off.
        telemetry.addLine("Step 3: spinning up launcher...");
        telemetry.update();
        robot.setLauncherVelocity(Robot.LAUNCHER_VELOCITY_LEJOS);
        sleep(LAUNCHER_HOLD_MS);
        robot.setLauncherVelocity(robot.STOP_SPEED);

        telemetry.addLine("Sequence complete.");
        telemetry.update();
    }
}
