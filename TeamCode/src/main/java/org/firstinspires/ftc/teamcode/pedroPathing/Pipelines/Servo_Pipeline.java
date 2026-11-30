package org.firstinspires.ftc.teamcode.pedroPathing.Pipelines;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * Servo mappings - matched to the active robot configuration (Cassius.xml):
 *   hood      - Servo   "hood"
 *   flicker   - Servo   "flicker"      (robot has ONE flicker servo)
 *   spindexer - CRServo "spindexerCR"  (continuous rotation - power control,
 *                                       setPosition does not exist on it)
 */
public class Servo_Pipeline {

    public static Servo hood;
    public static Servo flicker;
    public static CRServo spindexer;

    public Servo_Pipeline(OpMode opMode) {
        intServos(opMode);
    }

    public static void intServos(OpMode opMode) {
        hood = opMode.hardwareMap.get(Servo.class, "hood");
        flicker = opMode.hardwareMap.get(Servo.class, "flicker");
        spindexer = opMode.hardwareMap.get(CRServo.class, "spindexerCR");

        hood.setDirection(Servo.Direction.FORWARD);
        flicker.setDirection(Servo.Direction.FORWARD);
        spindexer.setDirection(CRServo.Direction.FORWARD);
    }
}
