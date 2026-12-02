package org.firstinspires.ftc.teamcode.vision;

/**
 * Configuration for Larplight (Arducam UC-852) AprilTag cluster detector.
 * All values are static and public; tune as needed.
 */
public class LarplightVisionConfig {

    private LarplightVisionConfig() {}

    // ---------------- camera ----------------

    /** Webcam name as configured in the Robot Configuration. */
    public static String WEBCAM_NAME = "LarpLight";   // Arducam UC-852 REVA

    /** Camera resolution (must match calibration). */
    public static int WIDTH = 1280;
    public static int HEIGHT = 800;

    /** Use MJPEG for lower USB bandwidth (vs YUY2). */
    public static boolean USE_MJPEG = true;

    /** Show live view on the Driver Station. */
    public static boolean LIVE_VIEW = true;

    /** Fixed exposure (ms). <= 0 = use camera default. */
    public static double EXPOSURE_MS = 6.0;

    /** Fixed gain. -1 = use camera default. */
    public static int GAIN = -1;

    // ---------------- camera mounting ----------------

    /** Lens height above floor (inches). */
    public static double CAM_HEIGHT_IN = 15.0;

    /** Camera pitch, positive = nose UP from horizontal (degrees). */
    public static double CAM_PITCH_DEG = 24.67;

    // ---------------- detector ----------------

    /** Tag family in BIOBUZZ. */
    public static float DECIMATION = 2.0f;   // 1 = longest range, slowest
    public static int THREADS = 3;

    // ---------------- calibration ----------------
    // FIX_K1_K2_K3 model, 10 frames, 28mm checkerboard, 1280x800, reproj error 0.317 px
    public static double FX = 595.8569, FY = 614.3948, CX = 766.5500, CY = 397.7143;

    // ---------------- filtering ----------------

    public static double MIN_DECISION_MARGIN = 20.0;
    public static double STALE_MS = 250.0;
    public static double CLUSTER_CONSISTENCY_IN = 2.0;
    public static double CLUSTER_HEADING_DEG = 15.0;
    public static double CROSS_CELL_DY_MAX_IN = 50.0;
    public static double SMOOTHING_ALPHA = 0.3;
}