package org.firstinspires.ftc.teamcode.pedroPathing.Pipelines;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.TouchSensor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class Sensor {
    
    // Touch sensor for magnetic detection
    public static TouchSensor mag;

    // Control Hub IMU - used by Turret_Tracker to hold lock when robot is bumped
    public static IMU imu;

    public Sensor(OpMode opMode) {
        initSensors(opMode);
    }
    
    /**
     * Static initialization method for use in LinearOpMode
     */
    public static void initSensors(OpMode opMode) {
        mag = opMode.hardwareMap.get(TouchSensor.class, "mag");

        // IMPORTANT: Set these to match how the Control Hub is mounted on the robot
        imu = opMode.hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));
        imu.resetYaw();
    }

    /**
     * Robot heading in degrees, counter-clockwise positive, 0 = direction at init
     */
    public static double getYawDegrees() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }
    
    /**
     * Check if magnetic sensor is pressed/triggered
     * @return true if sensor is pressed
     */
    public static boolean isMagPressed() {
        return mag.isPressed();
    }
}
