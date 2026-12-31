package frc.robot.sharks.sgl;

import java.util.Comparator;
import java.util.List;
import frc.robot.sharks.sgl.SglGeometry.*;

/**
 * Acquisition state machine, independent of WPILib. Live detections always win. A remembered
 * point can request a bounded rotation. Only confirmed absence permits a clockwise scan.
 */
public final class GamepieceSearch {
  public enum Phase { WAIT_FRAME, ALIGN, APPROACH, TURN_TO_MEMORY, CONFIRM, NO_TARGET,
    SCAN_CLOCKWISE, SCAN_EXHAUSTED, TIMEOUT, CAMERA_LOST, ALIGNED, AT_TARGET }
  public record Output(double forward, double omega, Phase phase, boolean done, int targetId) {}

  private double start;
  private double memoryStarted;
  private double alignedAt;
  private double scanStarted;
  private double lastConfirmFrame;
  private int confirmationFrames;
  private int lock;
  private boolean useMemory;
  private boolean finishOnTarget;
  private int previousSide;

  public void begin(double now, boolean useMemory, boolean finishOnTarget) {
    start = now;
    this.useMemory = useMemory;
    this.finishOnTarget = finishOnTarget;
    lock = 0;
    clearConfirmation();
    memoryStarted = Double.NaN;
    scanStarted = Double.NaN;
    previousSide = 0;
  }

  private void clearConfirmation() {
    alignedAt = Double.NaN;
    lastConfirmFrame = Double.NEGATIVE_INFINITY;
    confirmationFrames = 0;
  }

  public Output update(double now, double capture, List<Detection> detections,
      Pose camera, GamepieceMemory memory) {
    if (!Double.isFinite(now) || now < start || !camera.finite())
      return output(0, 0, Phase.CAMERA_LOST, true);
    if (now - start >= SglConfig.SEARCH_TIMEOUT_S && finishOnTarget)
      return output(0, 0, Phase.TIMEOUT, true);

    boolean fresh = Double.isFinite(capture) && capture > start && capture <= now
        && now - capture <= SglConfig.FRAME_MAX_AGE_S;
    if (!fresh) {
      clearConfirmation();
      Phase reason = now - start < SglConfig.FRAME_MAX_AGE_S
          ? Phase.WAIT_FRAME : Phase.CAMERA_LOST;
      return output(0, 0, reason, false);
    }

    // Preserve the Sharks' original cluster preference. Area breaks ties between groups.
    List<Detection> valid = detections.stream().filter(Detection::valid).toList();
    Detection live = selectLive(valid);
    if (live != null) {
      lock = 0;
      memoryStarted = Double.NaN;
      scanStarted = Double.NaN;
      clearConfirmation();
      double angle = live.bearing();
      double omega = turn(angle);
      if (!live.hasRange()) {
        boolean aligned = Math.abs(angle) <= SglConfig.ALIGN_TOLERANCE_RAD;
        return output(0, omega, aligned ? Phase.ALIGNED : Phase.ALIGN, aligned && finishOnTarget);
      }
      boolean aligned = Math.abs(angle) <= SglConfig.ALIGN_TOLERANCE_RAD;
      if (live.range() <= SglConfig.STOP_RANGE_M + SglConfig.STOP_TOLERANCE_M && aligned)
        return output(0, 0, Phase.AT_TARGET, finishOnTarget);
      double forward = Math.abs(angle) < SglConfig.MAX_APPROACH_ANGLE_RAD
          ? Math.min(SglConfig.MAX_APPROACH_MPS,
              Math.max(0, 1.8 * (live.range() - SglConfig.STOP_RANGE_M)))
              * (1 - Math.abs(angle) / SglConfig.MAX_APPROACH_ANGLE_RAD) : 0;
      return output(forward, omega, forward > 0 ? Phase.APPROACH : Phase.ALIGN, false);
    }

    if (!useMemory) return output(0, 0, Phase.NO_TARGET, false);
    // Live detection was evaluated above. Do not select another memory or reset this timer
    // on an empty frame: the scan has a single finite budget.
    if (Double.isFinite(scanStarted)) return scanClockwise(now);
    if (lock == 0 && !Double.isFinite(memoryStarted)) {
      GamepieceMemory.Track choice = memory.best(camera, now);
      if (choice == null) return output(0, 0, Phase.NO_TARGET, false);
      lock = choice.id();
      memoryStarted = now;
    }
    GamepieceMemory.Track target = memory.get(lock);
    if (target == null || target.confidence(now) < SglConfig.MIN_MEMORY_CONFIDENCE
        || now - memoryStarted >= SglConfig.MEMORY_TURN_TIMEOUT_S) {
      lock = 0;
      return output(0, 0, Phase.NO_TARGET, finishOnTarget);
    }
    double angle = camera.bearing(target.point());
    if (Math.abs(angle) <= SglConfig.ALIGN_TOLERANCE_RAD
        && camera.point().distance(target.point()) <= SglConfig.MAX_RANGE_M) {
      if (!Double.isFinite(alignedAt)) alignedAt = now;
      // Require distinct empty captures taken AFTER alignment, not reused packets.
      if (capture > alignedAt && capture > lastConfirmFrame) {
        lastConfirmFrame = capture;
        confirmationFrames++;
      }
      if (confirmationFrames >= 2 && now - alignedAt >= SglConfig.CONFIRM_TIMEOUT_S) {
        memory.forget(lock);
        lock = 0;
        scanStarted = now;
        return scanClockwise(now);
      }
      return output(0, 0, Phase.CONFIRM, false);
    }
    clearConfirmation();
    return output(0, turn(angle), Phase.TURN_TO_MEMORY, false);
  }

  private Output scanClockwise(double now) {
    if (now - scanStarted >= SglConfig.CLOCKWISE_SCAN_TIMEOUT_S)
      return output(0, 0, Phase.SCAN_EXHAUSTED, finishOnTarget);
    // WPILib yaw is CCW-positive. Negative omega turns clockwise.
    return output(0, -Math.min(SglConfig.CLOCKWISE_SCAN_RAD_S, SglConfig.MAX_TURN_RAD_S),
        Phase.SCAN_CLOCKWISE, false);
  }

  Detection selectLive(List<Detection> valid) {
    if (valid.isEmpty()) return null;
    double boundary = previousSide * -Math.toRadians(5);
    var left = valid.stream().filter(d -> d.bearing() >= boundary).toList();
    var right = valid.stream().filter(d -> d.bearing() < boundary).toList();
    double leftArea = left.stream().mapToDouble(Detection::area).sum();
    double rightArea = right.stream().mapToDouble(Detection::area).sum();
    if (left.size() > right.size()) previousSide = 1;
    else if (right.size() > left.size()) previousSide = -1;
    else if (previousSide == 1 && rightArea <= leftArea * 1.20) previousSide = 1;
    else if (previousSide == -1 && leftArea <= rightArea * 1.20) previousSide = -1;
    else previousSide = leftArea >= rightArea ? 1 : -1;
    List<Detection> group = previousSide == 1 ? left : right;
    return group.stream().max(Comparator.comparingDouble(Detection::area)
        .thenComparingDouble(d -> -Math.abs(d.bearing()))).orElse(null);
  }

  private static double turn(double angle) {
    if (Math.abs(angle) <= SglConfig.ALIGN_TOLERANCE_RAD) return 0;
    return Math.max(-SglConfig.MAX_TURN_RAD_S,
        Math.min(SglConfig.MAX_TURN_RAD_S, SglConfig.TURN_KP * angle));
  }

  private Output output(double forward, double omega, Phase next, boolean done) {
    return new Output(forward, omega, next, done, lock);
  }
}
