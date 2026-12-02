package org.firstinspires.ftc.teamcode.pedroPathing.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;


import static org.firstinspires.ftc.teamcode.pedroPathing.Pipelines.Motor_PipeLine.*;
import static org.firstinspires.ftc.teamcode.pedroPathing.Pipelines.Servo_Pipeline.*;
import static org.firstinspires.ftc.teamcode.pedroPathing.Pipelines.Limelight_Pipeline.*;
import static org.firstinspires.ftc.teamcode.pedroPathing.Pipelines.Sensor.*;
import static org.firstinspires.ftc.teamcode.pedroPathing.TeleOp.TurretConfig.*;
import org.firstinspires.ftc.teamcode.pedroPathing.Pipelines.Turret_Tracker;



@TeleOp(name="Cassius Blue", group="TeleOp")
public class Cassius_Blue extends LinearOpMode {



    @Override 
    public void runOpMode() throws InterruptedException {

        // pipelines 

        intMotors(this);
        intServos(this);
        initLimelight(this);
        initSensors(this);
        
        // Reset turret encoder to 0 at current position (should be centered manually before init)
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        
        
  

        telemetry.addData("Status", "Hardware initialized");
        telemetry.update();


        // put all initlization code here

        double gear = 1.25; // speed modifier for drive train
        double F1Rest = 0.1; // flicker 1 rest position
        double F1Shoot = 0.5; // flicker 1 shoot position
        double servoTolerance = 0.05; // How close servo needs to be to target (tolerance)
        
        // Simple shooting sequence - only sShot and timer
        ElapsedTime shootTimer = new ElapsedTime();
        int sShot = 0; // 0=idle, 1=shot1, 2=shot2, 3=shot3
        
        // Spindexer rotation during intake
        
        // Turret tracking toggle
        boolean autoTrackingEnabled = true; // Default to manual
        boolean y2Pressed = false; // Debounce for Y button
        boolean demoTracking = false; // Bench-test: track ANY tag (X on gamepad 2)
        boolean x2Pressed = false; // Debounce for X button
        flicker.setPosition(F1Rest);


       



        double rpm = 3000; // target RPM for shooter (NOTE: 'intake' variable is actually the shooter motor)
      
        // Turret gear ratio - Motor has 20 teeth, Turret gear has 131 teeth
        double turretGearRatio = 131.0 / 20.0; // = 6.55:1 (motor turns 6.55x for each turret rotation)
        
        // Turret safety limits (FOUND FROM TESTING!)
        int turretMinLimit = -275; // Left limit
        int turretMaxLimit = 630;  // Right limit
        boolean limitsEnabled = true; // Limits are now active
        
        // Mag sensor calibration position
        int magSensorPosition = -149; // Turret position when mag sensor triggers (-145 to -153 range)
        boolean lastMagState = false; // Track mag sensor state changes

        // double p1 = 0.25;
        // double p2 = 0.425;
        // double p3 = 1;


        int startSpindexer = 0;

        // Turret PID values are now in TurretConfig.java for live tuning via Pedro Pathing Panels
        
        Turret_Tracker.reset(); // Clear tracking state (gyro+vision lock lives in Turret_Tracker)



        waitForStart();
        while (opModeIsActive()) {

           
            // put all TeleOp code here

            //buttons and joysticks

               boolean LStickIn2 = gamepad2.left_stick_button;
                boolean RStickIn2 = gamepad2.right_stick_button;
                boolean LBumper1 = gamepad1.left_bumper;
                boolean RBumper1 = gamepad1.right_bumper;


// talk withe parker abou how to fix controls
                double LStickY =- gamepad1.right_stick_x;       //   inverted
                double LStickX = -gamepad1.left_stick_x;
                double RStickY = -gamepad1.right_stick_y;
                double RStickX = gamepad1.left_stick_y;//inverted

                double LTrigger1 = gamepad1.left_trigger; // need to be a value between 0 and 1
                double RTrigger1 = gamepad1.right_trigger; // need to be a value between 0 and 1

                boolean a1 = gamepad1.a;
                boolean b1 = gamepad1.b;
                boolean x1 = gamepad1.x;
                boolean y1 = gamepad1.y;

                boolean a2 = gamepad2.a;
                boolean b2 = gamepad2.b;
                boolean x2 = gamepad2.x;
                boolean y2 = gamepad2.y;

                double LTrigger2 = gamepad2.left_trigger;
                double RTrigger2 = gamepad2.right_trigger;
                boolean LBumper2 = gamepad2.left_bumper;
                boolean RBumper2 = gamepad2.right_bumper;

                double RStickY2 = -gamepad2.right_stick_y;
                double RStickX2 = gamepad2.right_stick_x;
                double LStickY2 = -gamepad2.left_stick_y;
                double LStickX2 = gamepad2.left_stick_x;

                boolean dpadUp1 = gamepad1.dpad_up;
                boolean dpadDown1 = gamepad1.dpad_down;
                boolean dpadRight1 = gamepad1.dpad_right;
                boolean dpadLeft1 = gamepad1.dpad_left;

                boolean dpadUp2 = gamepad2.dpad_up;
                boolean dpadDown2 = gamepad2.dpad_down;
                boolean dpadRight2 = gamepad2.dpad_right;
                boolean dpadLeft2 = gamepad2.dpad_left;


            // Drive code 

      
               if (Math.abs(LStickX) > 0 || Math.abs(LStickY) > 0 || Math.abs(RStickX) > 0) {
                    //Orientation angles = imu.getAngularOrientation();
                    double rotation = 0; //Math.toRadians(angles.firstAngle);
                /*
                if (Math.abs(LStickX) < .05 && Math.abs(RStickX) < .05) {
                    SetPower(LStickY, LStickY, LStickY, LStickY);
                }
                else if (Math.abs(LStickY) < .05 && Math.abs(RStickX) < .05) {
                    SetPower(LStickX, -LStickX, -LStickX, LStickX);//+--+
                }
                */

                  

                    double r = Math.hypot(LStickX, LStickY);
                    double robotAngle = Math.atan2(LStickY, LStickX) - Math.PI / 4;
                    double rightX = RStickX;

                    double v1 = r * Math.cos(robotAngle) + rightX * gear; //lf
                    double v2 = r * Math.sin(robotAngle) - rightX * gear; //rf
                    double v3 = r * Math.sin(robotAngle) + rightX * gear; //lb
                    double v4 = r * Math.cos(robotAngle) -rightX * gear; //rb



                  SetPower(v1, v3, v2, v4);




                } else if (LBumper1) {
                    SetPower(gear, -gear, gear, -gear);

                } else if (LTrigger1 > 0.25) {
                    SetPower(gear, -gear, gear, -gear);

                }  else if (dpadUp1) {
                    SetPower(1 , 1 , 1 , 1 ); //0.3
                } else if (dpadRight1) {
                    SetPower(1, -1, -1, 1); //0.5
                } else if (dpadLeft1) {
                    SetPower(-1, 1, 1, -1);
                } else if (dpadDown1) {
                    SetPower(-1, -1, -1, -1);


                } else {
                    frontLeft.setPower(0);
                    backLeft.setPower(0);
                    frontRight.setPower(0);
                    backRight.setPower(0);
                }





                // AUXILIARY CODE


            
            spindexer.setPower(0); // default: stopped unless a mode below spins it
            telemetry.addData("spindexer power", spindexer.getPower());
            if(dpadRight2){
                spindexer.setPower(0.25); // manual jog
            } else if (dpadLeft2){
                spindexer.setPower(-0.25); // manual jog
            }


            // intake with spindexer slow rotation

            if (RTrigger1 > 0.1) {
                intake.setPower(0.75); // intake in
                
                spindexer.setPower(SPINDEXER_INTAKE_POWER); // slow CR spin while intaking

            } else if (RBumper1) {
                intake.setPower(-1); // intake out
            } else {
                intake.setPower(0);
            }


            // Shooting sequence - fully timer based, no state variables
            // RBumper2 to start, runs through all 3 shots automatically
            // LBumper2 as KILL SWITCH to stop sequence immediately
            if (LBumper2 && sShot != 0) {
                // KILL SWITCH - Emergency stop of shooting sequence
                sShot = 0;
                flywheel.setVelocity(0);
                flicker.setPosition(F1Rest);
                shootTimer.reset();
            } 
            if (RBumper2 && sShot == 0) {
                // Start sequence
                sShot = 1;
                shootTimer.reset();
                spindexer.setPower(0); // CR spindexer - hold still
            }
            
            // Run shooting sequence based purely on sShot and timer
            // FAIL-SAFE: Each case has a maximum timeout to prevent jamming from breaking the sequence
            switch(sShot) {
                case 0: // Idle
                    flywheel.setVelocity(0);
                    flicker.setPosition(F1Rest);
                    break;
                    
                case 1: // First shot at p1
                    flywheel.setVelocity(getTickSpeed(rpm));
                    if (shootTimer.milliseconds() < 1500) {
                        // Wait for flywheel to spin up
                    } else if (shootTimer.milliseconds() < 1900) {
                        // Fire - command servos
                        flicker.setPosition(F1Shoot);
                    } else if (shootTimer.milliseconds() < 2100) {
                        // Check if flickers reached target OR timeout
                        boolean f1Ready = Math.abs(flicker.getPosition() - F1Shoot) < servoTolerance;
                        
                        if (f1Ready || shootTimer.milliseconds() > 2000) {
                            // Reset flickers (either reached target or timed out)
                            flicker.setPosition(F1Rest);
                        }
                    } else if (shootTimer.milliseconds() < 3200) {
                        // Move spindexer to p2
                        spindexer.setPower(SPINDEXER_INDEX_POWER); // rotate toward next ball (time-based)
                    } else if (shootTimer.milliseconds() < 4000) {
                        // Wait for spindexer to finish
                        spindexer.setPower(0);
                    } else {
                        // Next shot OR timeout fail-safe (4 seconds max)
                        sShot = 2;
                        shootTimer.reset();
                    }
                    break;
                    
                case 2: // Second shot at p2
                    flywheel.setVelocity(getTickSpeed(rpm));
                    if (shootTimer.milliseconds() < 600) {
                        // Fire - command servos
                        flicker.setPosition(F1Shoot);
                    } else if (shootTimer.milliseconds() < 1000) {
                        // Check if flickers reached target OR timeout
                        boolean f1Ready = Math.abs(flicker.getPosition() - F1Shoot) < servoTolerance;
                        
                        if (f1Ready || shootTimer.milliseconds() > 900) {
                            // Reset flickers (either reached target or timed out)
                            flicker.setPosition(F1Rest);
                        }
                    } else if (shootTimer.milliseconds() < 2500) {
                        // Move spindexer to p3
                        spindexer.setPower(SPINDEXER_INDEX_POWER); // rotate toward next ball (time-based)
                    } else if (shootTimer.milliseconds() < 3200) {
                        // Wait for spindexer to finish
                        spindexer.setPower(0);
                    } else {
                        // Next shot OR timeout fail-safe (3.5 seconds max)
                        sShot = 3;
                        shootTimer.reset();
                    }
                    break;
                    
                case 3: // Third shot at p3
                    flywheel.setVelocity(getTickSpeed(rpm));
                    if (shootTimer.milliseconds() < 300) {
                        // Fire - command servos
                        flicker.setPosition(F1Shoot);
                    } else if (shootTimer.milliseconds() < 1000) {
                        // Check if flickers reached target OR timeout
                        boolean f1Ready = Math.abs(flicker.getPosition() - F1Shoot) < servoTolerance;
                        
                        if (f1Ready || shootTimer.milliseconds() > 900) {
                            // Reset flickers (either reached target or timed out)
                            flicker.setPosition(F1Rest);
                        }
                    } else if (shootTimer.milliseconds() < 2000) {
                        // Extra time buffer for final shot
                    } else {
                        // Sequence complete OR timeout fail-safe (2 seconds max)
                        sShot = 0;
                    }
                    break;
            }

                // Hood control - slide up/down incrementally
                double currentHoodPos = hood.getPosition();
                if (dpadUp2){
                     hood.setPosition(Math.min(1.0, currentHoodPos + 0.01)); // Slide up
                 } else if (dpadDown2){
                     hood.setPosition(Math.max(0.0, currentHoodPos - 0.01)); // Slide down
                 } 

            // Toggle turret auto-tracking with Y button (gamepad2)
            if (y2 && !y2Pressed) {
                autoTrackingEnabled = !autoTrackingEnabled;
                // Forget the goal and clear PID state when toggling
                Turret_Tracker.reset();
                y2Pressed = true;
            } else if (!y2) {
                y2Pressed = false;
            }

            // DEMO MODE toggle (X on gamepad 2): turret tracks ANY AprilTag,
            // including motif cards - for bench testing without a goal tag.
            // Leave OFF in matches (goal-only tracking).
            if (x2 && !x2Pressed) {
                demoTracking = !demoTracking;
                Turret_Tracker.reset();
                x2Pressed = true;
            } else if (!x2) {
                x2Pressed = false;
            }

          

            // Mag sensor calibration - Reset turret encoder if sensor triggered
            boolean currentMagState = isMagPressed();
            if (currentMagState && !lastMagState) {
                // Mag sensor just triggered - check if turret position needs correction
                int currentPos = turret.getCurrentPosition();
                int positionError = Math.abs(currentPos - magSensorPosition);
                
                if (positionError > 5) {
                    // Position is off by more than 5 ticks - recalibrate
                    turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                    turret.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                    // Manually set the position by moving to the calibration point
                    int offsetNeeded = magSensorPosition;
                    // Note: Since we just reset to 0, we need to track this offset
                    telemetry.addData("TURRET CALIBRATED", "Reset to %d", magSensorPosition);
                }
            }
            lastMagState = currentMagState;
            
            // Turret control - Manual override or automatic tracking
            int turretPosition = turret.getCurrentPosition();
            double turretPower = 0;
            
            // Manual turret control with dpad left/right on gamepad 2
            // if (dpadLeft2) {
            //     turretPower = -0.5; // Turn left
            //     // Reset tracking when manual override
            //     lastTurretError = 0;
            //     filteredTurretError = 0;
            // } else if (dpadRight2) {
            //     turretPower = 0.5; // Turn right
            //     // Reset tracking when manual override
            //     lastTurretError = 0;
            //     filteredTurretError = 0;
            // } else 
            if (autoTrackingEnabled) {
                // Field-locked tracking (Turret_Tracker):
                //  - IMU gyro counter-rotates the turret INSTANTLY when the robot is bumped
                //  - Limelight tx trims the aim whenever the tag is visible
                //  - If the tag leaves the camera view, holds the goal's last known
                //    field bearing so we're already aimed when it reappears
                turretPower = Turret_Tracker.update(
                        getYawDegrees(),
                        turretPosition,
                        demoTracking ? hasAnyTag() : hasBlueGoal(),
                        demoTracking ? getAnyTagX() : getBlueGoalX());
            } else {
                // Tracking off - forget the goal so we re-acquire fresh next time
                Turret_Tracker.reset();
            }

            // Apply safety limits to prevent wire damage
            if (limitsEnabled) {
                if (turretPosition <= turretMinLimit && turretPower < 0) {
                    turretPower = 0; // Stop at left limit
                }
                if (turretPosition >= turretMaxLimit && turretPower > 0) {
                    turretPower = 0; // Stop at right limit
                }
            }

            turret.setPower(turretPower);

            // Display telemetry
            telemetry.addData("=== LIMELIGHT STATUS ===", "");
            telemetry.addData("LL Connected", hasTarget() ? "YES" : "CHECKING...");
            telemetry.addData("Blue Goal Visible", hasBlueGoal() ? "YES" : "NO");
            if (hasBlueGoal()) {
                telemetry.addData("Target X Error", String.format("%.2f°", getBlueGoalX()));
            }
            
            telemetry.addData("=== TURRET ===", "");
            telemetry.addData("Turret Position", turret.getCurrentPosition());
            telemetry.addData("Turret Power", String.format("%.2f", turretPower));
            telemetry.addData("Auto Tracking", autoTrackingEnabled ? "ON" : "OFF");
            telemetry.addData("Demo (any tag)", demoTracking ? "ON - X to disable" : "off (X to enable)");
            telemetry.addData("Goal Locked", Turret_Tracker.hasLock() ? "YES" : "NO (searching)");
            telemetry.addData("Robot Yaw", String.format("%.1f\u00b0", getYawDegrees()));
            telemetry.addData("Goal Bearing", String.format("%.1f\u00b0", Turret_Tracker.getGoalBearing()));
            telemetry.addData("Filtered Error", String.format("%.2f\u00b0", Turret_Tracker.getFilteredError()));
            telemetry.addData("--- PID TUNING (Panels) ---", "");
            telemetry.addData("KP", String.format("%.3f", KP_TURRET));
            telemetry.addData("KI", String.format("%.3f", KI_TURRET));
            telemetry.addData("KV", String.format("%.4f", KV_TURRET));
            
            telemetry.addData("=== SHOOTER ===", "");
            telemetry.addData("Shot State", sShot == 0 ? "IDLE" : "Shot " + sShot);
            telemetry.addData("Shoot Timer", String.format("%.0fms", shootTimer.milliseconds()));
            telemetry.addData("Flywheel Velocity", String.format("%.0f", flywheel.getVelocity()));
            
            telemetry.addData("=== SERVOS ===", "");
            telemetry.addData("Spindexer Power", String.format("%.2f", spindexer.getPower()));
            telemetry.addData("Flicker", String.format("%.2f", flicker.getPosition()));
            
            displayTelemetry(this); // Shows Limelight FPS and additional info
            telemetry.update();
 
        }

    }

    // Helper method to convert RPM to ticks per second
    private double getTickSpeed(double rpm) {
        return rpm * 28 / 60; // 28 ticks per revolution, 60 seconds per minute
    }

 }