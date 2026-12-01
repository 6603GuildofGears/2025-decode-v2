package org.firstinspires.ftc.teamcode.pedroPathing.Pipelines;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;

public class Limelight_Pipeline {

    public static Limelight3A limelight;
    private static boolean isInitialized = false;

    // Pipeline slots on the Limelight:
    //   0 = ball color pipeline (don't touch - used by ball detection)
    //   9 = "DECODE AprilTags" (36h11, 165.1mm) - goals + motif tags
    public static final int APRILTAG_PIPELINE = 9;

    // DECODE motif tags on the obelisk
    public static final int TAG_MOTIF_GPP = 21;
    public static final int TAG_MOTIF_PGP = 22;
    public static final int TAG_MOTIF_PPG = 23;

    /**
     * Initialize the Limelight in AprilTag mode
     */
    public static void initLimelight(OpMode opMode) {
        try {
            if (!isInitialized) {
                limelight = opMode.hardwareMap.get(Limelight3A.class, "limelight");
                isInitialized = true;
            }
            
            // Stop first to reset
            limelight.stop();
            
            // Set to the AprilTag pipeline
            limelight.pipelineSwitch(APRILTAG_PIPELINE);
            
            // Set polling mode to enable camera streaming
            limelight.setPollRateHz(100); // 100Hz polling for smooth tracking
            
            // Start the Limelight
            limelight.start();
            
            // Give it a moment to initialize
            try { Thread.sleep(100); } catch (InterruptedException e) {}
            
            // Force an initial poll
            LLResult testResult = limelight.getLatestResult();
            
            opMode.telemetry.addData("Limelight", "Initialized - AprilTag Mode");
            opMode.telemetry.addData("LL Streaming", "Enabled at 100Hz");
            opMode.telemetry.addData("LL Status", testResult != null ? "Connected" : "No Data");
            opMode.telemetry.update();
        } catch (Exception e) {
            opMode.telemetry.addData("LL ERROR", e.getMessage());
            opMode.telemetry.update();
        }
    }

    /**
     * Get the latest result from the Limelight
     */
    public static LLResult getLatestResult() {
        if (limelight != null) {
            return limelight.getLatestResult();
        }
        return null;
    }

    /**
     * Check if a target is detected
     */
    public static boolean hasTarget() {
        LLResult result = getLatestResult();
        return result != null && result.isValid();
    }

    /**
     * Get the horizontal offset (tx) of the target
     */
    public static double getTargetX() {
        LLResult result = getLatestResult();
        if (result != null && result.isValid() && result.getFiducialResults() != null && !result.getFiducialResults().isEmpty()) {
            return result.getFiducialResults().get(0).getTargetXDegrees();
        }
        return 0.0;
    }

    /**
     * Get the vertical offset (ty) of the target
     */
    public static double getTargetY() {
        LLResult result = getLatestResult();
        if (result != null && result.isValid() && result.getFiducialResults() != null && !result.getFiducialResults().isEmpty()) {
            return result.getFiducialResults().get(0).getTargetYDegrees();
        }
        return 0.0;
    }

    /**
     * Check if blue goal (ID 20) is detected
     */
    public static boolean hasBlueGoal() {
        LLResult result = getLatestResult();
        if (result != null && result.isValid() && result.getFiducialResults() != null) {
            for (int i = 0; i < result.getFiducialResults().size(); i++) {
                if ((int) result.getFiducialResults().get(i).getFiducialId() == 20) {
                    return true;
                }
            }
        }
        return false;
    }

    /**
     * Check if red goal (ID 24) is detected
     */
    public static boolean hasRedGoal() {
        LLResult result = getLatestResult();
        if (result != null && result.isValid() && result.getFiducialResults() != null) {
            for (int i = 0; i < result.getFiducialResults().size(); i++) {
                if ((int) result.getFiducialResults().get(i).getFiducialId() == 24) {
                    return true;
                }
            }
        }
        return false;
    }

    /**
     * Get horizontal offset (tx) for blue goal (ID 20)
     */
    public static double getBlueGoalX() {
        LLResult result = getLatestResult();
        if (result != null && result.isValid() && result.getFiducialResults() != null) {
            for (int i = 0; i < result.getFiducialResults().size(); i++) {
                if ((int) result.getFiducialResults().get(i).getFiducialId() == 20) {
                    return result.getFiducialResults().get(i).getTargetXDegrees();
                }
            }
        }
        return 0.0;
    }

    /**
     * Get horizontal offset (tx) for red goal (ID 24)
     */
    public static double getRedGoalX() {
        LLResult result = getLatestResult();
        if (result != null && result.isValid() && result.getFiducialResults() != null) {
            for (int i = 0; i < result.getFiducialResults().size(); i++) {
                if ((int) result.getFiducialResults().get(i).getFiducialId() == 24) {
                    return result.getFiducialResults().get(i).getTargetXDegrees();
                }
            }
        }
        return 0.0;
    }

    /**
     * Check if ANY AprilTag is detected (demo/bench-test tracking)
     */
    public static boolean hasAnyTag() {
        LLResult result = getLatestResult();
        return result != null && result.isValid() && result.getFiducialResults() != null && !result.getFiducialResults().isEmpty();
    }

    /**
     * Get horizontal offset (tx) of the first visible tag (demo/bench-test tracking)
     */
    public static double getAnyTagX() {
        LLResult result = getLatestResult();
        if (result != null && result.isValid() && result.getFiducialResults() != null && !result.getFiducialResults().isEmpty()) {
            return result.getFiducialResults().get(0).getTargetXDegrees();
        }
        return 0.0;
    }

    /**
     * Read the DECODE motif from the obelisk tags.
     * @return "GPP", "PGP", "PPG", or "" if no motif tag is visible
     */
    public static String getMotif() {
        LLResult result = getLatestResult();
        if (result != null && result.isValid() && result.getFiducialResults() != null) {
            for (int i = 0; i < result.getFiducialResults().size(); i++) {
                int id = (int) result.getFiducialResults().get(i).getFiducialId();
                if (id == TAG_MOTIF_GPP) return "GPP";
                if (id == TAG_MOTIF_PGP) return "PGP";
                if (id == TAG_MOTIF_PPG) return "PPG";
            }
        }
        return "";
    }

    /**
     * Display telemetry for detected AprilTags
     */
    public static void displayTelemetry(OpMode opMode) {
        LLResult result = getLatestResult();
        
        opMode.telemetry.addData("LL Connected", result != null);
        
        if (result != null && result.isValid() && result.getFiducialResults() != null) {
            opMode.telemetry.addData("LL Targets", result.getFiducialResults().size());
            
            for (int i = 0; i < result.getFiducialResults().size(); i++) {
                int tagId = (int) result.getFiducialResults().get(i).getFiducialId();
                double tx = result.getFiducialResults().get(i).getTargetXDegrees();
                
                String goalName = "";
                if (tagId == 20) goalName = " (BLUE GOAL)";
                else if (tagId == 24) goalName = " (RED GOAL)";
                else if (tagId == TAG_MOTIF_GPP) goalName = " (MOTIF GPP)";
                else if (tagId == TAG_MOTIF_PGP) goalName = " (MOTIF PGP)";
                else if (tagId == TAG_MOTIF_PPG) goalName = " (MOTIF PPG)";
                
                opMode.telemetry.addData("Tag " + tagId + goalName, String.format("X: %.2f°", tx));
            }
        } else {
            opMode.telemetry.addData("LL Status", "No targets");
        }
    }
}
