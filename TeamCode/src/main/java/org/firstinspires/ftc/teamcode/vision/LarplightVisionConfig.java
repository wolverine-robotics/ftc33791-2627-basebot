package org.firstinspires.ftc.teamcode.vision;

public final class LarplightVisionConfig {
    private LarplightVisionConfig() {}

// Camera
    public static String WEBCAM_NAME = "LarpLight"; // aka arducam UC852 REVA
    public static int WIDTH = 1280;
    public static int HEIGHT = 800;
    public static boolean USE_MJPEG = true;
    public static boolean LIVE_VIEW = true;
    public static double EXPOSURE_MS = 6.0;
    public static int GAIN = -1;

    // Camera mounting
    public static double CAM_HEIGHT_IN = 15.0;
    public static double CAM_PITCH_DEG = 24.67;   // positive = nose UP from horizontal

    // Detector
    public static float DECIMATION = 2.0f;
    public static int THREADS = 3;

    // Calibration (FIX_K1_K2_K3 model, 10 frames, 28mm checkerboard, 1280x800, reproj error 0.317 px)
    public static double FX = 595.8569, FY = 614.3948, CX = 766.5500, CY = 397.7143;

    // Filtering
    public static double MIN_DECISION_MARGIN = 20.0;
    public static double STALE_MS = 250.0;
    public static double CLUSTER_CONSISTENCY_IN = 2.0;
    public static double CLUSTER_HEADING_DEG = 15.0;
    public static double CROSS_CELL_DY_MAX_IN = 50.0;
    public static double SMOOTHING_ALPHA = 0.3;
}