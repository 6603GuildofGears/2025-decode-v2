package org.firstinspires.ftc.teamcode.pedroPathing.Pipelines;

import static org.firstinspires.ftc.teamcode.pedroPathing.TeleOp.TurretConfig.*;

import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Field-locked turret tracker.
 *
 *  - TAG VISIBLE: steers directly off the camera's tx (pure visual servo,
 *    no gearbox geometry involved - it physically cannot run away from the
 *    tag). Velocity braking stops it from overshooting.
 *  - TAG LOST: holds the goal's last known field bearing using IMU + encoder
 *    so it is already aimed when the tag reappears.
 *
 * Sign conventions:
 *  - IMU yaw: counter-clockwise positive (FTC standard)
 *  - Turret encoder ticks: positive = turret rotates RIGHT (clockwise)
 *  - Limelight tx: positive = target is RIGHT of crosshair
 */
public class Turret_Tracker {

    // Field bearing of the goal (degrees, CCW positive)
    private static double goalBearingDeg = 0;
    private static boolean hasLock = false;

    // Control state
    private static double filteredErrorDeg = 0;
    private static double integratedError = 0;
    private static boolean firstSample = true;
    private static final ElapsedTime pidTimer = new ElapsedTime();

    // Turret velocity in ticks/s (geometry-independent damping signal)
    private static int lastTicksSample = 0;
    private static boolean hasVelSample = false;
    private static final ElapsedTime velTimer = new ElapsedTime();

    /** Forget the goal position and clear all control state. */
    public static void reset() {
        hasLock = false;
        goalBearingDeg = 0;
        filteredErrorDeg = 0;
        integratedError = 0;
        firstSample = true;
        hasVelSample = false;
        pidTimer.reset();
    }

    /** Encoder ticks per degree of TURRET rotation (motor ticks x gear ratio / 360). */
    public static double ticksPerDegree() {
        return TICKS_PER_MOTOR_REV * TURRET_GEAR_RATIO / 360.0;
    }

    public static boolean hasLock() { return hasLock; }
    public static double getGoalBearing() { return goalBearingDeg; }
    public static double getFilteredError() { return filteredErrorDeg; }
    public static double getIntegratedError() { return integratedError; }

    /**
     * Call once per loop. Returns the turret motor power.
     *
     * @param yawDeg      robot heading from the IMU, degrees, CCW positive
     * @param turretTicks turret motor encoder position
     * @param tagVisible  is the goal AprilTag currently detected
     * @param txDeg       Limelight tx for the goal (ignored when !tagVisible)
     */
    public static double update(double yawDeg, int turretTicks, boolean tagVisible, double txDeg) {
        double tpd = ticksPerDegree();
        double turretDeg = turretTicks / tpd;

        // Measure turret speed in ticks/s
        double turretVelTps = 0;
        if (hasVelSample) {
            double vdt = velTimer.seconds();
            if (vdt > 0.005) turretVelTps = (turretTicks - lastTicksSample) / vdt;
        }
        lastTicksSample = turretTicks;
        hasVelSample = true;
        velTimer.reset();

        double errorDeg;
        if (tagVisible) {
            // DIRECT VISUAL SERVO - error is exactly what the camera sees.
            errorDeg = txDeg;
            hasLock = true;
            // Remember the goal bearing for when the tag goes out of view.
            // Skip updates mid-swing: those camera frames are stale.
            if (Math.abs(turretVelTps) < VISION_FREEZE_VEL) {
                goalBearingDeg = wrap(yawDeg - turretDeg - txDeg);
            }
        } else if (hasLock) {
            // MEMORY HOLD - aim at the remembered field bearing (gyro compensated)
            double desiredTicks = wrap(yawDeg - goalBearingDeg) * tpd;
            desiredTicks = Math.max(TURRET_MIN_TICKS, Math.min(TURRET_MAX_TICKS, desiredTicks));
            errorDeg = (desiredTicks - turretTicks) / tpd;
        } else {
            return 0; // never seen the tag - nothing to aim at
        }

        // --- Control ---
        if (firstSample) {
            filteredErrorDeg = errorDeg;
            firstSample = false;
            pidTimer.reset();
        } else {
            filteredErrorDeg = FILTER_ALPHA * errorDeg + (1 - FILTER_ALPHA) * filteredErrorDeg;
        }

        double dt = pidTimer.seconds();
        pidTimer.reset();

        // Velocity braking - always opposes motion, prevents overshoot
        double brake = -turretVelTps * KV_TURRET;

        if (Math.abs(filteredErrorDeg) <= TURRET_DEADBAND) {
            // On target: just bleed off any remaining speed
            integratedError = 0;
            return clampPower(brake);
        }

        double pTerm = filteredErrorDeg * TURRET_GEAR_RATIO * KP_TURRET;

        if (dt > 0 && dt < 0.5) {
            integratedError += filteredErrorDeg * dt;
            integratedError = Math.max(-MAX_INTEGRAL, Math.min(MAX_INTEGRAL, integratedError));
        }
        double iTerm = integratedError * KI_TURRET;

        return clampPower(pTerm + iTerm + brake);
    }

    private static double clampPower(double p) {
        return Math.max(-MAX_TURRET_SPEED, Math.min(MAX_TURRET_SPEED, p));
    }

    /** Normalize an angle to [-180, 180] degrees. */
    private static double wrap(double deg) {
        while (deg > 180) deg -= 360;
        while (deg < -180) deg += 360;
        return deg;
    }
}
