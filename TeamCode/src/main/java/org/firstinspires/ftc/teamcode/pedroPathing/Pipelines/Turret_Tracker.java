package org.firstinspires.ftc.teamcode.pedroPathing.Pipelines;

import static org.firstinspires.ftc.teamcode.pedroPathing.TeleOp.TurretConfig.*;

import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Field-locked turret tracker.
 *
 * Keeps the turret pointed at the goal AprilTag even when the robot gets
 * knocked around, by combining three sources:
 *
 *  1. GYRO FEEDFORWARD - The IMU senses robot rotation instantly. The moment
 *     the robot gets spun, the turret target counter-rotates - no waiting
 *     for the camera to catch up.
 *
 *  2. VISION CORRECTION - When the AprilTag is visible, the Limelight's tx
 *     reading trims the stored field bearing of the goal (smoothed with a
 *     low-pass filter to reject camera noise).
 *
 *  3. MEMORY HOLD - If the tag leaves the camera's view (big hit, or another
 *     robot blocks it), the turret holds the goal's last known FIELD bearing
 *     using the gyro + encoder, so it is already aimed when the tag reappears.
 *
 * Sign conventions:
 *  - IMU yaw: counter-clockwise positive (FTC standard)
 *  - Turret encoder ticks: positive = turret rotates RIGHT (clockwise)
 *  - Limelight tx: positive = target is RIGHT of crosshair
 */
public class Turret_Tracker {

    // Field bearing of the goal (degrees, CCW positive). Remembered even
    // when the tag is not visible.
    private static double goalBearingDeg = 0;
    private static boolean hasLock = false;

    // PID state
    private static double filteredErrorDeg = 0;
    private static double lastErrorDeg = 0;
    private static double integratedError = 0;
    private static boolean firstSample = true;
    private static final ElapsedTime pidTimer = new ElapsedTime();

    // Turret angular velocity estimate (for vision-freeze during fast swings)
    private static double lastTurretDegSample = 0;
    private static boolean hasVelSample = false;
    private static final ElapsedTime velTimer = new ElapsedTime();

    /** Forget the goal position and clear all PID state. */
    public static void reset() {
        hasLock = false;
        goalBearingDeg = 0;
        filteredErrorDeg = 0;
        lastErrorDeg = 0;
        integratedError = 0;
        firstSample = true;
        hasVelSample = false;
        pidTimer.reset();
    }

    /** Encoder ticks per degree of TURRET rotation (motor ticks x gear ratio / 360). */
    public static double ticksPerDegree() {
        return TICKS_PER_MOTOR_REV * TURRET_GEAR_RATIO / 360.0;
    }

    /** True once the tag has been seen at least once since the last reset. */
    public static boolean hasLock() {
        return hasLock;
    }

    public static double getGoalBearing() {
        return goalBearingDeg;
    }

    public static double getFilteredError() {
        return filteredErrorDeg;
    }

    public static double getIntegratedError() {
        return integratedError;
    }

    /**
     * Call once per loop. Returns the turret motor power.
     *
     * @param yawDeg      robot heading from the IMU, degrees, CCW positive
     * @param turretTicks turret motor encoder position
     * @param tagVisible  is the goal AprilTag currently detected
     * @param txDeg       Limelight tx for the goal (ignored when !tagVisible)
     */
    public static double update(double yawDeg, int turretTicks, boolean tagVisible, double txDeg) {
        double turretDeg = turretTicks / ticksPerDegree(); // CW positive

        // Estimate turret angular velocity so we can ignore laggy camera
        // frames taken mid-swing (they cause frantic hunting)
        double turretVelDps = 0;
        if (hasVelSample) {
            double vdt = velTimer.seconds();
            if (vdt > 0.005) {
                turretVelDps = (turretDeg - lastTurretDegSample) / vdt;
            }
        }
        lastTurretDegSample = turretDeg;
        hasVelSample = true;
        velTimer.reset();

        if (tagVisible && (!hasLock || Math.abs(turretVelDps) < VISION_FREEZE_VEL)) {
            // Where the tag actually is in field coordinates right now.
            // Turret points at (yaw - turretDeg); tag is txDeg right of that.
            double measuredBearing = yawDeg - turretDeg - txDeg;

            if (!hasLock) {
                goalBearingDeg = measuredBearing;
                hasLock = true;
            } else {
                // Low-pass blend so camera noise doesn't jitter the turret
                goalBearingDeg += wrap(measuredBearing - goalBearingDeg) * FILTER_ALPHA;
            }
        }

        if (!hasLock) {
            // Tag never seen yet - nothing to aim at
            return 0;
        }

        // GYRO FEEDFORWARD: yaw changes shift this target instantly,
        // even with zero camera updates.
        double desiredTurretDeg = wrap(yawDeg - goalBearingDeg);

        // Don't command past the physical wire limits
        double minDeg = TURRET_MIN_TICKS / ticksPerDegree();
        double maxDeg = TURRET_MAX_TICKS / ticksPerDegree();
        desiredTurretDeg = Math.max(minDeg, Math.min(maxDeg, desiredTurretDeg));

        // When the tag is visible this error works out to ~tx, so the PID
        // gains in TurretConfig behave the same as the old vision-only loop.
        double errorDeg = desiredTurretDeg - turretDeg;

        return pid(errorDeg);
    }

    private static double pid(double errorDeg) {
        if (firstSample) {
            filteredErrorDeg = errorDeg;
            lastErrorDeg = errorDeg;
            firstSample = false;
            pidTimer.reset();
        } else {
            filteredErrorDeg = FILTER_ALPHA * errorDeg + (1 - FILTER_ALPHA) * filteredErrorDeg;
        }

        if (Math.abs(filteredErrorDeg) <= TURRET_DEADBAND) {
            // Close enough - hold position
            lastErrorDeg = filteredErrorDeg;
            pidTimer.reset();
            return 0;
        }

        double dt = pidTimer.seconds();

        // Gear ratio compensation - motor must turn 6.55x the turret angle
        double pTerm = filteredErrorDeg * TURRET_GEAR_RATIO * KP_TURRET;

        double dTerm = 0;
        if (dt > 0.01 && dt < 1.0) {
            dTerm = ((filteredErrorDeg - lastErrorDeg) / dt) * KD_TURRET;
        }

        integratedError += filteredErrorDeg * dt;
        integratedError = Math.max(-MAX_INTEGRAL, Math.min(MAX_INTEGRAL, integratedError));
        double iTerm = integratedError * KI_TURRET;

        double power = pTerm + iTerm + dTerm;
        power = Math.max(-MAX_TURRET_SPEED, Math.min(MAX_TURRET_SPEED, power));

        lastErrorDeg = filteredErrorDeg;
        pidTimer.reset();
        return power;
    }

    /** Normalize an angle to [-180, 180] degrees. */
    private static double wrap(double deg) {
        while (deg > 180) deg -= 360;
        while (deg < -180) deg += 360;
        return deg;
    }
}
