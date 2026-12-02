// =============================================================================
// FILE:    Odometry.java
// PACKAGE: org.firstinspires.ftc.teamcode.robot
// =============================================================================
// DESCRIPTION:
//   Tracks the robot's position (X, Y) and heading on the FTC field using
//   3 dead-wheel encoders and the IMU. Plans paths to target positions using
//   Breadth-First Search (BFS) on a 2"-resolution grid, then drives the robot
//   along that path using PID control.
//   If another robot shoves yours off course, it automatically replans.
//
// HOW DEAD WHEELS WORK:
//   Two parallel wheels (left + right) measure forward movement and help
//   calculate heading change. One perpendicular wheel (center) measures
//   sideways (strafe) movement. Together with the IMU, they give a full
//   pose: X, Y, and heading (θ).
//
// HARDWARE OWNERSHIP RULE:
//   - PARALLEL and CENTER pods are goBILDA Swingarm Odometry Pods on dedicated motor ports.
//     This class owns those two ports directly via hardwareMap.get().
//   - Chassis motor encoder ports are NOT used for odometry.
//   - Heading is read through ImuTurning — this class does NOT own the IMU.
//   - No OpMode should ever call hardwareMap.get() for any encoder or IMU port.
//
// HARDWARE REQUIRED:
//   Parallel pod (forward/back)   → one free encoder port  (set PARALLEL_ENCODER_NAME)
//   Center pod   (strafe)         → one free encoder port  (set CENTER_ENCODER_NAME)
//   ImuTurning instance           → heading source (no second IMU setup needed)
//   Chassis instance              → drive power only (no encoder reads)
//
// USED BY:
//   - OdometryNavigationExample.java  (usage reference)
//   - Any autonomous OpMode that needs position tracking
//
// HOW TO USE:
//   1. Create ImuTurning first, then pass it to Odometry in OpMode.init():
//        imuTurning = new ImuTurning(hardwareMap, telemetry, chassis);
//        odometry   = new Odometry(hardwareMap, telemetry, chassis, imuTurning);
//   2. Set starting pose (where the robot physically is on the field):
//        odometry.resetPose(72, 72, 0);  // X inches, Y inches, heading degrees
//   3. Plan a path to a target:
//        odometry.planPath(96, 72, 0);   // targetX, targetY, targetHeading
//   4. Execute the path every loop (returns false when arrived):
//        while (opModeIsActive() && odometry.navigatePath()) {
//            odometry.update();
//            telemetry.update();
//        }
//   IMPORTANT: always call odometry.update() every loop, even outside navigation.
//
// TUNING — see TODO comments on the PID constants and physical measurements below.
// =============================================================================
package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.List;

public class Odometry {

    // =========================================================
    // HARDWARE NAMES
    // =========================================================
    // Hardware-map port names for the two Swingarm pods, confirmed against the Driver Station
    // config and verified end-to-end with a manual push test (see CLAUDE.md). Neither port is
    // shared with Chassis ("lf", "rf", "lb", "rb").
    private static final String PARALLEL_ENCODER_NAME = "ptr";
    private static final String CENTER_ENCODER_NAME   = "ctr";

    // =========================================================
    // ROBOT PHYSICAL MEASUREMENTS
    // =========================================================
    // Both pods are goBILDA Swingarm Odometry Pods (48mm Wheel): 2000 ticks/rev, 48mm wheel.
    // The parallel and center pods are the same model — one set of constants covers both.
    // TODO: update if the pods are swapped for a different encoder model.
    private static final double TICKS_PER_REV      = 2000.0;
    private static final double WHEEL_DIAMETER_INCHES = 48.0 / 25.4; // 48 mm → inches
    private static final double TICKS_PER_INCH     = TICKS_PER_REV / (Math.PI * WHEEL_DIAMETER_INCHES);

    // TODO: Measure before competition-level autonomous.
    //       = perpendicular distance from the robot's center of rotation (geometric center of
    //         the four drive wheels) to the center pod's ground contact point, in inches.
    //       Positive if the pod is in front of center, negative if behind.
    //       Wrong value → every turn adds phantom strafe to the position estimate.
    //       3.0" is a reasonable placeholder for initial directional testing.
    private static final double LATERAL_OFFSET_INCHES = 3.0;

    // =========================================================
    // FIELD GRID — FTC field is 144" x 144"
    // Origin (0, 0) = robot starting corner. Grid covers the full field.
    // =========================================================
    private static final double GRID_RESOLUTION = 2.0; // inches per BFS cell
    private static final int    GRID_SIZE        = 72;  // 144" / 2" = 72 cells per axis

    // =========================================================
    // PID CONSTANTS — TRANSLATION (X/Y movement toward each waypoint)
    // Tuning order: set kI_XY = 0, kD_XY = 0 first.
    //   1. Raise kP_XY until the robot moves toward waypoints but starts to oscillate.
    //   2. Raise kD_XY to dampen the oscillation.
    //   3. Add kI_XY only if the robot consistently stops short of the waypoint.
    // =========================================================

    // TODO: kP_XY — increase if the robot moves too slowly toward each waypoint.
    //               decrease if the robot oscillates or overshoots the waypoint.
    private static final double kP_XY = 0.05;

    // TODO: kI_XY — add only if the robot consistently stops inches short after kP and kD are tuned.
    //               keep at 0 for all initial test runs — integral windup hides tuning problems.
    private static final double kI_XY = 0;

    // TODO: kD_XY — increase only if the robot overshoots/oscillates around the true final
    //               destination once CRUISE_TRANSLATE_POWER/TRANSLATE_DECEL_INCHES are tuned.
    //       BFS waypoints are only ~2" apart, so this term sees a fresh "approaching zero" error
    //       against each tiny intermediate waypoint every ~10 loops — confirmed from both
    //       odometry_drive6.txt and odometry_drive7.txt/odometry_drive8.txt that any nonzero value
    //       here "anticipates" arrival at each one of those and fires a real reverse-thrust kick,
    //       producing a continuous surge/reverse sawtooth down the whole leg (worse the higher
    //       CRUISE_TRANSLATE_POWER is, since the floor amplifies whatever direction this produces).
    //       Deceleration into the actual end of the path is now handled by the distance-to-final
    //       ramp instead, so this term has no job left to do at 0 intermediate-waypoint spacing.
    private static final double kD_XY = 0.0;

    // =========================================================
    // PID CONSTANTS — HEADING (rotation to final target angle)
    // Same tuning order as translation: kP first, then kD, kI last.
    // =========================================================

    // TODO: kP_HEADING — increase if the robot rotates too slowly to the target angle.
    //                    decrease if it overshoots and spins back and forth.
    //                    0.04 keeps output proportional up to ~10° error before hitting MAX_ROTATE_POWER.
    private static final double kP_HEADING = 0.04;

    // TODO: kI_HEADING — add only if the robot consistently stops a few degrees short after kP/kD are tuned.
    //                    keep at 0 for all initial test runs.
    private static final double kI_HEADING = 0.0;

    // TODO: kD_HEADING — increase if the robot oscillates (wiggles) when settling on the target angle.
    //                    decrease if it slows down too early and barely reaches the target.
    //       Was 0.05 (higher than kP_HEADING itself) before this had ever been tested — confirmed
    //       from odometry_drive5.txt that this let the derivative term dominate and flip the rotate
    //       sign back and forth every loop even with a large, one-directional error (~30-34°), so the
    //       robot got stuck oscillating in a band instead of ever closing the error. Dropped to be
    //       well under kP_HEADING, similar to ImuTurning's tuned kP=0.012/kD=0.001 ratio.
    private static final double kD_HEADING = 0.005;

    // TODO: XY_TOLERANCE_INCHES — how close to the TRUE FINAL destination counts as "arrived".
    //                             smaller = more precise final stop, larger = faster but sloppier.
    private static final double XY_TOLERANCE_INCHES = 1.0;

    // TODO: INTERMEDIATE_XY_TOLERANCE_INCHES — how close to each in-between BFS waypoint (not the
    //       final one) counts as "close enough, move on". Confirmed from odometry_drive9.txt that
    //       fully settling to XY_TOLERANCE_INCHES on every single ~2"-apart intermediate waypoint
    //       burns real time on corrections that don't matter, since the path re-corrects at the
    //       next waypoint anyway. Loosened so the robot flies through intermediate checkpoints and
    //       only slows down to settle precisely once, at the real final destination.
    private static final double INTERMEDIATE_XY_TOLERANCE_INCHES = 3.0;

    // TODO: HEADING_TOLERANCE_DEG — how many degrees off counts as "aligned".
    //                               smaller = more precise heading, larger = faster.
    private static final double HEADING_TOLERANCE_DEG = 2.0;

    // TODO: MAX_TRANSLATE_POWER — clamps top speed during waypoint following.
    //                             lower if the robot overshoots waypoints at full speed.
    private static final double MAX_TRANSLATE_POWER = 0.7;

    // TODO: MIN_TRANSLATE_POWER — power floor right at the end, near the true final destination.
    //       BFS waypoints are only GRID_RESOLUTION (2") apart, so driveToPoint() almost never
    //       sees a large error against the *next* waypoint — kP_XY * (~2") alone isn't enough to
    //       overcome the drivetrain's static friction, so without a floor the robot creeps a
    //       fraction of an inch and stalls with the motors humming at near-zero power. Lower if
    //       the robot lurches/overshoots the final destination; raise if it stalls before arriving.
    private static final double MIN_TRANSLATE_POWER = 0.25;

    // TODO: CRUISE_TRANSLATE_POWER — power floor while still far (beyond TRANSLATE_DECEL_INCHES)
    //       from the true final destination of the whole path, not just the next BFS waypoint.
    //       Without this, the flat MIN_TRANSLATE_POWER floor above ends up governing the entire
    //       drive (confirmed from odometry_drive7.txt — commanded power sat at ~0.25 the whole
    //       way, since each 2" hop's own error is always small), making the robot crawl at one
    //       constant slow speed the whole leg instead of actually cruising. Raise for faster
    //       overall travel; lower if it's too aggressive approaching the first few waypoints.
    private static final double CRUISE_TRANSLATE_POWER = 0.55;

    // TODO: TRANSLATE_DECEL_INCHES — distance from the true final destination at which the power
    //       floor starts ramping down from CRUISE_TRANSLATE_POWER to MIN_TRANSLATE_POWER, so the
    //       robot decelerates smoothly into the actual end of the path instead of holding cruise
    //       power right up to the last waypoint and cutting to zero (the "went sideways right
    //       before the turn" symptom — it wasn't slowing down, it just stopped abruptly).
    //       Widen if it still lurches/overshoots the final destination; narrow if it slows too early.
    private static final double TRANSLATE_DECEL_INCHES = 12.0;

    // TODO: MAX_ROTATE_POWER — clamps top speed during final heading alignment.
    //                          lower if the robot overshoots the target angle.
    private static final double MAX_ROTATE_POWER = 0.4;

    // TODO: REPLAN_THRESHOLD_INCHES — how far the robot must be shoved off the current waypoint
    //                                 before BFS replans the path from scratch.
    //                                 lower = more reactive to pushes, higher = less replanning noise.
    private static final double REPLAN_THRESHOLD_INCHES = 6.0;

    // 8-directional BFS move offsets (mecanum can move in any direction)
    private static final int[][] DIRS = {
        { 1,  0}, {-1,  0}, { 0,  1}, { 0, -1},
        { 1,  1}, { 1, -1}, {-1,  1}, {-1, -1}
    };

    // =========================================================
    // HARDWARE
    // =========================================================
    private final DcMotor    parallelEncoder; // Swingarm pod — parallel (forward/backward)
    private final DcMotor    centerEncoder;   // Swingarm pod — center (strafe)
    private final ImuTurning imuTurning;      // shared IMU — configured once in ImuTurning
    private final Chassis    chassis;
    private final Telemetry  telemetry;

    // =========================================================
    // POSE STATE  (inches, inches, radians)
    // =========================================================
    private double x, y, headingRad;
    private int prevLeft, prevRight, prevCenter; // previous encoder tick counts

    // =========================================================
    // PID STATE
    // =========================================================
    private double integralX, integralY, prevErrorX, prevErrorY;
    private double integralH, prevErrorH;
    private final ElapsedTime pidTimer = new ElapsedTime();

    // =========================================================
    // PATH STATE
    // =========================================================
    private List<int[]> path      = new ArrayList<>();
    private int         pathIndex = 0;
    private boolean     navigating = false;
    private double      targetHeadingDeg = 0;

    // =========================================================
    // CONSTRUCTOR
    // =========================================================
    // imuTurning must be created before Odometry and passed in here.
    // This way both classes share the same IMU — no duplicate initialization.
    public Odometry(HardwareMap hardwareMap, Telemetry telemetry, Chassis chassis, ImuTurning imuTurning) {
        this.chassis    = chassis;
        this.telemetry  = telemetry;
        this.imuTurning = imuTurning;

        parallelEncoder = hardwareMap.get(DcMotor.class, PARALLEL_ENCODER_NAME);
        parallelEncoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        parallelEncoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        centerEncoder = hardwareMap.get(DcMotor.class, CENTER_ENCODER_NAME);
        centerEncoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        centerEncoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        resetPose(0, 0, 0);
    }

    // =========================================================
    // POSE TRACKING  — call update() every loop iteration
    // =========================================================

    /**
     * Updates X, Y, and heading from dead wheels + IMU.
     * Must be called every loop iteration (TeleOp and Autonomous).
     */
    public void update() {
        int leftNow   = getLeft();
        int rightNow  = getRight();
        int centerNow = centerEncoder.getCurrentPosition();

        double dLeft   = (leftNow   - prevLeft)   / TICKS_PER_INCH;
        double dRight  = (rightNow  - prevRight)  / TICKS_PER_INCH;
        double dCenter = (centerNow - prevCenter) / TICKS_PER_INCH;

        prevLeft   = leftNow;
        prevRight  = rightNow;
        prevCenter = centerNow;

        // IMU is primary heading source; read through ImuTurning (single shared instance)
        double newHeading = Math.toRadians(imuTurning.getHeading());
        double dTheta     = angleWrapRad(newHeading - headingRad);
        double midHeading = headingRad + dTheta / 2.0; // midpoint angle for arc integration

        headingRad = newHeading;

        double dForward = (dLeft + dRight) / 2.0;
        double dStrafe  = dCenter - (LATERAL_OFFSET_INCHES * dTheta); // remove heading-induced strafe

        // Rotate robot-local deltas into global field frame
        x += dForward * Math.cos(midHeading) - dStrafe * Math.sin(midHeading);
        y += dForward * Math.sin(midHeading) + dStrafe * Math.cos(midHeading);

        telemetry.addData("Pose", "(%.2f\", %.2f\") %.1f°", x, y, Math.toDegrees(headingRad));

        // Mirrored to logcat (tag OdometryDebug) for capture over `adb logcat`.
        // Raw ticks included so encoder direction can be verified against a manual push test.
        RobotLog.ii("OdometryDebug",
                "pose x=%.2f y=%.2f heading=%.1f | raw left=%d right=%d center=%d | d fwd=%.3f strafe=%.3f",
                x, y, Math.toDegrees(headingRad), leftNow, rightNow, centerNow, dForward, dStrafe);
    }

    /**
     * Resets the stored pose. Call at the start of autonomous with the robot's known field position.
     *
     * @param startX          starting X in inches
     * @param startY          starting Y in inches
     * @param startHeadingDeg starting heading in degrees
     */
    public void resetPose(double startX, double startY, double startHeadingDeg) {
        x          = startX;
        y          = startY;
        headingRad = Math.toRadians(startHeadingDeg);
        prevLeft   = getLeft();
        prevRight  = getRight();
        prevCenter = centerEncoder.getCurrentPosition();
        resetPidState();
        imuTurning.resetYaw();
        pidTimer.reset();
    }

    public double getX()          { return x; }
    public double getY()          { return y; }
    public double getHeadingDeg() { return Math.toDegrees(headingRad); }

    // =========================================================
    // PATHFINDING — BFS + PID navigation
    // =========================================================

    /**
     * Plans a BFS path from the current pose to the target position.
     * Then call navigatePath() every loop to execute it.
     *
     * @param targetX          destination X in inches
     * @param targetY          destination Y in inches
     * @param targetHeadingDeg heading the robot should face upon arrival
     */
    public void planPath(double targetX, double targetY, double targetHeadingDeg) {
        this.targetHeadingDeg = targetHeadingDeg;

        int startCol = worldToGrid(x);
        int startRow = worldToGrid(y);
        int goalCol  = worldToGrid(targetX);
        int goalRow  = worldToGrid(targetY);

        path       = bfs(startCol, startRow, goalCol, goalRow);
        pathIndex  = 0;
        navigating = !path.isEmpty();
        resetPidState();
        pidTimer.reset();
    }

    /**
     * Executes the current path one step per loop iteration.
     * If the robot is shoved off course, replans automatically.
     *
     * @return true while still navigating, false when the destination and heading are reached.
     */
    public boolean navigatePath() {
        if (!navigating || path.isEmpty()) return false;

        if (pathIndex < path.size()) {
            int[]  cell = path.get(pathIndex);
            double wpX  = gridToWorld(cell[0]);
            double wpY  = gridToWorld(cell[1]);
            double dist = Math.hypot(wpX - x, wpY - y);

            // Replan if another robot shoved us far off the current waypoint
            if (dist > REPLAN_THRESHOLD_INCHES) {
                int[] goal = path.get(path.size() - 1);
                planPath(gridToWorld(goal[0]), gridToWorld(goal[1]), targetHeadingDeg);
                return true;
            }

            boolean isFinalWaypoint = pathIndex == path.size() - 1;
            double  tolerance = isFinalWaypoint ? XY_TOLERANCE_INCHES : INTERMEDIATE_XY_TOLERANCE_INCHES;

            if (dist < tolerance) {
                pathIndex++;
                // Deliberately NOT calling resetPidState()/pidTimer.reset() here. Resetting the
                // timer and then immediately calling driveToPoint() in the same loop made dt read
                // as ~0, so the derivative term (which divides by dt) spiked to a huge, essentially
                // random-direction power for one loop — at every single 2"-apart waypoint along the
                // path. Letting the timer and prevError/integral carry over between waypoints keeps
                // the derivative term sane. Full reset still happens in planPath() for a fresh path.
            }
        }

        if (pathIndex >= path.size()) {
            // All waypoints reached — align final heading
            if (alignHeading(targetHeadingDeg)) {
                chassis.stopChasis();
                navigating = false;
                return false;
            }
            return true;
        }

        int[]  cell = path.get(pathIndex);
        driveToPoint(gridToWorld(cell[0]), gridToWorld(cell[1]));
        return true;
    }

    public boolean isNavigating() { return navigating; }

    // =========================================================
    // PRIVATE — BFS
    // =========================================================

    private List<int[]> bfs(int startCol, int startRow, int goalCol, int goalRow) {
        List<int[]> result = new ArrayList<>();
        if (!inBounds(startCol, startRow) || !inBounds(goalCol, goalRow)) return result;

        int total    = GRID_SIZE * GRID_SIZE;
        int[][] prev = new int[total][2];
        boolean[] visited = new boolean[total];
        for (int[] p : prev) { p[0] = -1; p[1] = -1; }

        ArrayDeque<int[]> queue = new ArrayDeque<>();
        queue.add(new int[]{startCol, startRow});
        visited[idx(startCol, startRow)] = true;

        boolean found = false;
        while (!queue.isEmpty()) {
            int[] cur = queue.poll();
            if (cur[0] == goalCol && cur[1] == goalRow) { found = true; break; }
            for (int[] d : DIRS) {
                int nc = cur[0] + d[0];
                int nr = cur[1] + d[1];
                if (inBounds(nc, nr) && !visited[idx(nc, nr)]) {
                    visited[idx(nc, nr)] = true;
                    prev[idx(nc, nr)]    = cur.clone();
                    queue.add(new int[]{nc, nr});
                }
            }
        }

        if (!found) return result;

        // Reconstruct path from goal back to start, skip the start cell itself
        int[] cur = new int[]{goalCol, goalRow};
        while (cur[0] != startCol || cur[1] != startRow) {
            result.add(0, cur);
            cur = prev[idx(cur[0], cur[1])];
        }
        return result;
    }

    // =========================================================
    // PRIVATE — PID drive
    // =========================================================

    private void driveToPoint(double targetX, double targetY) {
        double dt = pidTimer.seconds();
        pidTimer.reset();
        if (dt <= 0) dt = 0.02;

        double errX = targetX - x;
        double errY = targetY - y;

        integralX += errX * dt;
        integralY += errY * dt;

        double forward = kP_XY * errX + kI_XY * integralX + kD_XY * ((errX - prevErrorX) / dt);
        double strafe  = kP_XY * errY + kI_XY * integralY + kD_XY * ((errY - prevErrorY) / dt);

        prevErrorX = errX;
        prevErrorY = errY;

        // Rotate global drive vector into robot-local frame
        double h = headingRad;
        double localForward = forward * Math.cos(h) + strafe * Math.sin(h);
        double localStrafe  = -forward * Math.sin(h) + strafe * Math.cos(h);

        // Ramp the power floor by distance to the TRUE final destination of the whole path (not
        // just the next 2"-away BFS waypoint) — see CRUISE_TRANSLATE_POWER/TRANSLATE_DECEL_INCHES.
        double floor = MIN_TRANSLATE_POWER;
        if (!path.isEmpty()) {
            int[]  finalCell   = path.get(path.size() - 1);
            double distToFinal = Math.hypot(gridToWorld(finalCell[0]) - x, gridToWorld(finalCell[1]) - y);
            floor = (distToFinal < TRANSLATE_DECEL_INCHES)
                    ? MIN_TRANSLATE_POWER + (CRUISE_TRANSLATE_POWER - MIN_TRANSLATE_POWER) * (distToFinal / TRANSLATE_DECEL_INCHES)
                    : CRUISE_TRANSLATE_POWER;
        }

        // Boost the commanded vector up to that floor (keeping its direction) so small
        // waypoint-following errors still produce enough power to overcome static friction, and
        // so the robot actually cruises instead of crawling at MIN_TRANSLATE_POWER the whole leg.
        double mag = Math.hypot(localForward, localStrafe);
        if (mag > 1e-6 && mag < floor) {
            double scale = floor / mag;
            localForward *= scale;
            localStrafe  *= scale;
        }

        // Chassis.mecanumDrive()'s strafe parameter is positive = right, but errY/strafe here are
        // computed in the "positive Y = left" convention confirmed by the push test (pushing the
        // robot left measured as +y). Feeding strafe straight in used the wrong sign — the "correction"
        // pushed the robot further off course instead of back toward the path (confirmed from
        // odometry_drive3.txt: errY grew from -0.16 to -5.16 instead of shrinking). Negate it here.
        chassis.mecanumDrive(
            clamp(localForward, MAX_TRANSLATE_POWER),
            clamp(-localStrafe, MAX_TRANSLATE_POWER),
            0,
            false
        );

        telemetry.addData("WP target", "(%.1f\", %.1f\")", targetX, targetY);
        telemetry.addData("WP error",  "(%.2f\", %.2f\")", errX, errY);

        RobotLog.ii("OdometryDebug",
                "driveToPoint target=(%.1f,%.1f) err=(%.2f,%.2f) global(fwd=%.3f,strafe=%.3f) local(fwd=%.3f,strafe=%.3f)",
                targetX, targetY, errX, errY, forward, strafe, localForward, localStrafe);
    }

    /** @return true when heading is within tolerance */
    private boolean alignHeading(double targetDeg) {
        double dt = pidTimer.seconds();
        pidTimer.reset();
        if (dt <= 0) dt = 0.02;

        double errH = angleWrapDeg(targetDeg - Math.toDegrees(headingRad));
        if (Math.abs(errH) < HEADING_TOLERANCE_DEG) return true;

        integralH += errH * dt;
        double rotate = kP_HEADING * errH + kI_HEADING * integralH + kD_HEADING * ((errH - prevErrorH) / dt);
        prevErrorH = errH;

        // mecanumDrive()'s rotate parameter follows the same "positive = clockwise" convention as
        // Chassis.turn() (same wheel-power pattern), which decreases IMU heading. errH/rotate here
        // are computed as "positive = heading needs to increase", so this needs the same negation
        // ImuTurning.update() required — confirmed from odometry_drive4.txt, where heading diverged
        // further from the target every loop instead of converging.
        chassis.mecanumDrive(0, 0, clamp(-rotate, MAX_ROTATE_POWER), false);

        RobotLog.ii("OdometryDebug", "alignHeading target=%.1f current=%.1f err=%.2f rotate=%.3f",
                targetDeg, Math.toDegrees(headingRad), errH, rotate);

        return false;
    }

    // =========================================================
    // PRIVATE — helpers
    // =========================================================

    private void resetPidState() {
        integralX = integralY = prevErrorX = prevErrorY = 0;
        integralH = prevErrorH = 0;
    }

    // Both reads use the same physical pod. Left = right = parallel pod reading.
    // Heading comes from IMU, so differential tracking between left/right isn't needed.
    private int getLeft()  { return parallelEncoder.getCurrentPosition(); }
    private int getRight() { return parallelEncoder.getCurrentPosition(); }

    private int    worldToGrid(double inches) { return (int) Math.round(inches / GRID_RESOLUTION); }
    private double gridToWorld(int cell)      { return cell * GRID_RESOLUTION; }
    private boolean inBounds(int c, int r)   { return c >= 0 && c < GRID_SIZE && r >= 0 && r < GRID_SIZE; }
    private int    idx(int c, int r)          { return r * GRID_SIZE + c; }

    private double angleWrapRad(double rad) {
        while (rad >  Math.PI) rad -= 2 * Math.PI;
        while (rad < -Math.PI) rad += 2 * Math.PI;
        return rad;
    }

    private double angleWrapDeg(double deg) {
        while (deg >  180) deg -= 360;
        while (deg < -180) deg += 360;
        return deg;
    }

    private double clamp(double val, double max) {
        return Math.max(-max, Math.min(max, val));
    }
}
