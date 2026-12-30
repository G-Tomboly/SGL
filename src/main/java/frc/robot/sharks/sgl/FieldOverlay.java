package frc.robot.sharks.sgl;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.List;

/** Field-relative display geometry. Never used to make drivetrain or search decisions. */
public final class FieldOverlay {
  private static final int ARC_SEGMENTS = 24;
  private static final int MAX_TRAIL_POINTS = 120;
  private static final double MIN_TRAIL_STEP = 0.05;
  private final ArrayDeque<Pose2d> trail = new ArrayDeque<>();

  public void reset() {
    trail.clear();
  }

  /** Nominal camera outline at the estimated robot pose, not measured visibility. */
  public static List<Pose2d> cameraOutline(Pose2d robot) {
    List<Pose2d> outline = new ArrayList<>();
    outline.add(robot);
    for (int i = 0; i <= ARC_SEGMENTS; i++) {
      double angle = robot.getRotation().getRadians()
          - Localizer.HALF_FOV + 2 * Localizer.HALF_FOV * i / ARC_SEGMENTS;
      outline.add(new Pose2d(
          robot.getX() + Localizer.RANGE * Math.cos(angle),
          robot.getY() + Localizer.RANGE * Math.sin(angle),
          new Rotation2d(angle)));
    }
    outline.add(robot);
    return List.copyOf(outline);
  }

  /** Bounded, sampled robot history. Reset between scenarios to avoid false connecting lines. */
  public List<Pose2d> updateTrail(Pose2d robot) {
    Pose2d previous = trail.peekLast();
    if (previous == null
        || previous.getTranslation().getDistance(robot.getTranslation()) >= MIN_TRAIL_STEP) {
      trail.addLast(robot);
      if (trail.size() > MAX_TRAIL_POINTS) trail.removeFirst();
    }
    return List.copyOf(trail);
  }

  /** A bearing guide to the locked piece, not a planned or commanded trajectory. */
  public static List<Pose2d> targetBearing(Pose2d robot, Localizer.Track target) {
    if (target == null) return List.of();
    return List.of(robot, new Pose2d(target.p().x(), target.p().y(), new Rotation2d()));
  }
}
