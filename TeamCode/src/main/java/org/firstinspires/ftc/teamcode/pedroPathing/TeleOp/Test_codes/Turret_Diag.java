package org.firstinspires.ftc.teamcode.pedroPathing.TeleOp.Test_codes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.pedroPathing.Pipelines.Turret_Tracker;

import static org.firstinspires.ftc.teamcode.pedroPathing.Pipelines.Limelight_Pipeline.*;
import static org.firstinspires.ftc.teamcode.pedroPathing.Pipelines.Sensor.*;

/**
 * Turret signal diagnostic.
 *
 * MANUAL TEST (proves wiring/motor):
 *   dpad RIGHT (either gamepad) = turret +0.25 power
 *   dpad LEFT  (either gamepad) = turret -0.25 power
 *   -> If the motor doesn't spin on dpad, it's hardware/config, not tracking.
 *
 * TRACKING TEST:
 *   Hold A (either gamepad) = run Turret_Tracker live on ANY visible tag
 *
 * Telemetry shows every tracking input so we can see exactly what's broken.
 */
@TeleOp(name = "Turret Diagnostic", group = "Testing")
public class Turret_Diag extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {

        DcMotorEx turret = hardwareMap.get(DcMotorEx.class, "turret");
        turret.setDirection(DcMotor.Direction.FORWARD);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        initLimelight(this);
        initSensors(this);
        Turret_Tracker.reset();

        telemetry.addData("Status", "Ready - press play");
        telemetry.update();
        waitForStart();

        // ===== AUTOMATIC SIGNAL TEST (runs once at start, no gamepad needed) =====
        // Sweep +0.25 then -0.25, bounded by encoder so we never hit wire limits.
        RobotLog.ii("TURRET_DIAG", "AUTO TEST START, encoder=%d", turret.getCurrentPosition());
        double[] phases = {0.25, -0.25};
        for (double p : phases) {
            ElapsedTime t = new ElapsedTime();
            turret.setPower(p);
            while (opModeIsActive() && t.seconds() < 1.5) {
                int pos = turret.getCurrentPosition();
                if (p > 0 && pos > 350) break;   // stay well inside +630 limit
                if (p < 0 && pos < -150) break;  // stay well inside -275 limit
                RobotLog.ii("TURRET_DIAG", "power=%.2f encoder=%d vel=%.0f", p, pos, turret.getVelocity());
                telemetry.addData("AUTO TEST", "power %.2f", p);
                telemetry.addData("Encoder", pos);
                telemetry.update();
                sleep(100);
            }
            turret.setPower(0);
            sleep(400);
        }
        int endPos = turret.getCurrentPosition();
        RobotLog.ii("TURRET_DIAG", "AUTO TEST DONE, encoder=%d (%s)", endPos,
                Math.abs(endPos) > 20 || true ? "see movement log above" : "");
        // =========================================================================


        while (opModeIsActive()) {
            boolean dpadR = gamepad1.dpad_right || gamepad2.dpad_right;
            boolean dpadL = gamepad1.dpad_left || gamepad2.dpad_left;
            boolean trackBtn = gamepad1.a || gamepad2.a;

            boolean anyTag = hasAnyTag();
            double tx = getAnyTagX();
            double yaw = getYawDegrees();
            int ticks = turret.getCurrentPosition();

            double power;
            String mode;
            if (dpadR) {
                power = 0.25; mode = "MANUAL +";
            } else if (dpadL) {
                power = -0.25; mode = "MANUAL -";
            } else if (trackBtn) {
                power = Turret_Tracker.update(yaw, ticks, anyTag, tx);
                mode = "TRACKING (A held)";
            } else {
                power = 0; mode = "idle";
                Turret_Tracker.reset();
            }
            turret.setPower(power);

            RobotLog.ii("TURRET_DIAG", "mode=%s power=%.2f enc=%d tag=%b tx=%.1f yaw=%.1f", mode, power, ticks, anyTag, tx, yaw);

            telemetry.addData("MODE", mode);
            telemetry.addData("Commanded Power", "%.2f", power);
            telemetry.addData("Motor Velocity", "%.0f ticks/s", turret.getVelocity());
            telemetry.addData("Encoder", ticks);
            telemetry.addData("--- INPUTS ---", "");
            telemetry.addData("Tag Visible", anyTag ? "YES" : "no");
            telemetry.addData("tx", "%.1f deg", tx);
            telemetry.addData("Yaw (IMU)", "%.1f deg", yaw);
            telemetry.addData("Goal Locked", Turret_Tracker.hasLock());
            telemetry.addData("Filtered Err", "%.2f", Turret_Tracker.getFilteredError());
            telemetry.addData("--- CONTROLS ---", "");
            telemetry.addData("dpad L/R", "manual motor test");
            telemetry.addData("hold A", "track any tag");
            telemetry.update();
        }
        turret.setPower(0);
    }
}
