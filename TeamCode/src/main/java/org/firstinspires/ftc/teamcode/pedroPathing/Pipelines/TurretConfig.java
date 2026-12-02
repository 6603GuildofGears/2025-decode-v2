package org.firstinspires.ftc.teamcode.pedroPathing.TeleOp;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Configuration class for Turret PID Control
 * Adjust these values live via Pedro Pathing Panels
 * 
 * BASELINE VALUES (Always active, even without Panels):
 * These are your tested starting values that will be used by default
 */
@Configurable
public class TurretConfig {
    // ===== PID GAINS =====
    // These stay constant unless modified via Panels
    public static double KP_TURRET = 0.010;     // Proportional gain - smooth tracking
    public static double KI_TURRET = 0.0002;       // Integral gain - Start at 0, tune up if needed
    public static double KV_TURRET = 0.0002;    // Velocity braking (power per tick/s) - stops overshoot
    
    // ===== CONTROL LIMITS =====
    public static double TURRET_DEADBAND = 1.0;    // Degrees - How close is "good enough"
    public static double MAX_TURRET_SPEED = 0.25;  // Maximum motor power (0-1)
    public static double MAX_INTEGRAL = 0.2;       // Anti-windup limit for integral
    
    // ===== FILTERING =====
    public static double FILTER_ALPHA = 0.5;       // Low-pass filter (0=smooth, 1=responsive)

    // Don't update the remembered goal bearing while the turret spins faster
    // than this (ticks/s) - camera frames lag and mid-swing data is stale
    public static double VISION_FREEZE_VEL = 250.0;

    // ===== TURRET GEOMETRY (used by Turret_Tracker for gyro lock-on) =====
    public static double TURRET_GEAR_RATIO = 131.0 / 20.0; // Motor 20T -> Turret 131T = 6.55:1

    // Encoder ticks per MOTOR revolution - SET THIS FOR YOUR TURRET MOTOR:
    //   goBILDA 5202/5203 312 RPM = 537.7 | 435 RPM = 384.5 | 1150 RPM = 145.1
    // Verify: with tracking ON, spin the robot ~90 deg by hand. If the turret
    // under-corrects, lower this value; if it over-corrects, raise it.
    public static double TICKS_PER_MOTOR_REV = 537.7;

    // ===== SPINDEXER (CR servo "spindexerCR") =====
    public static double SPINDEXER_INTAKE_POWER = 0.2;  // Slow spin while intaking
    public static double SPINDEXER_INDEX_POWER = 0.4;   // Rotate-to-next-ball during shooting

    // Physical wire limits in encoder ticks (found with TurretLimitFinder)
    public static double TURRET_MIN_TICKS = -275;  // Left limit
    public static double TURRET_MAX_TICKS = 630;   // Right limit
}
