package frc.robot.sharks.autonomous;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import java.util.Optional;

/**
 * Single-use handoff from the PathPlanner follower to CorrectPath. The goal is the planned
 * field pose, not the robot's measured position. A stopped or interrupted path is not sufficient
 * proof of completion; the follower must emit its normal stop-at-goal output.
 */
public final class PathCorrectionTracker {
  public record Target(String pathName, Pose2d pose) {}
  private static final double MAX_HANDOFF_AGE_S = 1.0;
  private static final double MAX_FINAL_SAMPLE_ERROR_M = 0.10;
  private static final double MAX_FINAL_SAMPLE_ERROR_RAD = Math.toRadians(5);

  private Target active;
  private Pose2d lastSample;
  private long activeRevision;
  private Target completed;
  private double completedAt;

  public void clear() {
    active = null;
    lastSample = null;
    completed = null;
    completedAt = Double.NaN;
  }

  public void begin(String name, Pose2d goal, double endVelocity, long revision) {
    clear();
    if (name == null || name.isBlank() || !finite(goal)
        || !Double.isFinite(endVelocity) || Math.abs(endVelocity) > 1e-6) return;
    active = new Target(name, goal);
    activeRevision = revision;
  }

  public void sample(Pose2d pose) {
    if (active != null) lastSample = finite(pose) ? pose : null;
  }

  /** PathPlanner 2026.1.2 clears currentPathName before its normal terminal zero output. */
  public void followerOutput(String currentPathName, ChassisSpeeds speeds, double now, long revision) {
    if (active == null || !"".equals(currentPathName) || speeds == null
        || speeds.vxMetersPerSecond != 0 || speeds.vyMetersPerSecond != 0
        || speeds.omegaRadiansPerSecond != 0 || !Double.isFinite(now)
        || activeRevision != revision || lastSample == null) return;
    Pose2d goal = active.pose();
    if (lastSample.getTranslation().getDistance(goal.getTranslation()) > MAX_FINAL_SAMPLE_ERROR_M
        || Math.abs(lastSample.getRotation().minus(goal.getRotation()).getRadians())
            > MAX_FINAL_SAMPLE_ERROR_RAD) return;
    completed = active;
    completedAt = now;
  }

  /** Empty active-path log marks the end, including cancellation. */
  public void end() {
    active = null;
    lastSample = null;
  }

  public Optional<Target> take(double now, long revision) {
    Target result = completed;
    double age = now - completedAt;
    completed = null; // Always consume, even if invalid; never return to an older waypoint.
    if (active != null || result == null || revision != activeRevision || !Double.isFinite(age)
        || age < 0 || age > MAX_HANDOFF_AGE_S) return Optional.empty();
    return Optional.of(result);
  }

  private static boolean finite(Pose2d pose) {
    return pose != null && Double.isFinite(pose.getX()) && Double.isFinite(pose.getY())
        && Double.isFinite(pose.getRotation().getRadians());
  }
}
