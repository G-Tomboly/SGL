package frc.robot.sharks.sgl;

/**
 * SGL tuning for the 2026 test chassis. Hardware calibration is deliberately separate from
 * search policy: a detector's bounding box is not a measured field position.
 */
public final class SglConfig {
  private SglConfig() {}

  public static final double MEMORY_TTL_S = 15.0;
  public static final double FRAME_MAX_AGE_S = 0.20;
  public static final double ASSOCIATION_RADIUS_M = 0.35;
  public static final int MAX_TRACKS = 64;
  public static final int MIN_MEMORY_HITS = 2;
  public static final double MIN_MEMORY_CONFIDENCE = 0.35;
  public static final double MAX_RANGE_M = 5.0;
  public static final double HALF_FOV_RAD = Math.toRadians(35);
  public static final double SEARCH_TIMEOUT_S = 3.0;
  public static final double MEMORY_TURN_TIMEOUT_S = 1.4;
  public static final double CONFIRM_TIMEOUT_S = 0.30;
  // A confirmed missing piece permits one local scan, never translation. The global auto
  // timeout still wins; holding R1 in teleop does not restart an exhausted scan.
  public static final double CLOCKWISE_SCAN_TIMEOUT_S = 2.0;
  public static final double CLOCKWISE_SCAN_RAD_S = 2.0;
  public static final double ALIGN_TOLERANCE_RAD = Math.toRadians(4);
  public static final double MAX_APPROACH_ANGLE_RAD = Math.toRadians(20);
  public static final double MAX_APPROACH_MPS = 1.2;
  public static final double MAX_TURN_RAD_S = 2.0;
  public static final double TURN_KP = 3.5; // rad/s per radian, not per degree
  public static final double STOP_TOLERANCE_M = 0.08;
  public static final double STOP_RANGE_M = 0.55; // camera-to-piece, not intake confirmation

  // The shared Limelight cannot observe AprilTags and gamepieces simultaneously.
  // Enable a separately calibrated detector to collect observations along entire autonomous paths.
  public static final boolean USE_DEDICATED_CAMERA = false;
  public static final String DEDICATED_CAMERA_NAME = "limelight-gamepiece";
  public static final int DETECTOR_PIPELINE = 1;
  public static final boolean SINGLE_CLASS_PIPELINE = true; // existing Sharks detector; verify model
  public static final int DETECTOR_CLASS_ID = 0; // verify against the deployed detector model

  /**
   * Physical geometry, measured from the robot center. Positive x forward, y left,
   * yaw counterclockwise, depression positive downward. Values below are placeholders;
   * set REAL_CALIBRATED only after measuring them and validating the ray projection.
   */
  public static final boolean REAL_CALIBRATED = false;
  public static final Camera REAL_CAMERA = new Camera(0.20, 0, 0, 0.45, Math.toRadians(20), 0.075);
  public static final Camera SIM_CAMERA = new Camera(0.20, 0, 0, 0.45, Math.toRadians(20), 0.075);

  public record Camera(double x, double y, double yaw, double height, double depression,
                       double pieceCenterHeight) {}
}
