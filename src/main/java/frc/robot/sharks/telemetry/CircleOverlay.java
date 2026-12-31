package frc.robot.sharks.telemetry;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import java.util.List;
import java.util.Locale;
import java.util.function.BiConsumer;

/**
 * Represents separate circular objects as closed paths in AdvantageScope's 2D Field.
 * One trajectory per object is intentional: joining several objects in one array
 * would draw connecting lines through the field. This is display geometry only.
 */
public final class CircleOverlay {
  static final int SEGMENTS = 16;
  private final String prefix;
  private final double radius;
  private int slots;
  private int lastCount = -1;
  private double lastPublished = Double.NEGATIVE_INFINITY;

  public CircleOverlay(String prefix, double radius, int initialSlots) {
    if (prefix == null || prefix.isBlank() || !Double.isFinite(radius) || radius <= 0
        || initialSlots < 0) throw new IllegalArgumentException("Invalid circle overlay");
    this.prefix = prefix;
    this.radius = radius;
    slots = initialSlots;
  }

  /** A closed, world-relative polygon; center and all vertices are in meters. */
  static Pose2d[] outline(Pose2d center, double radius) {
    if (center == null || !Double.isFinite(center.getX()) || !Double.isFinite(center.getY()))
      return new Pose2d[0];
    Pose2d[] points = new Pose2d[SEGMENTS + 1];
    for (int i = 0; i < SEGMENTS; i++) {
      double angle = i * 2.0 * Math.PI / SEGMENTS;
      points[i] = new Pose2d(center.getX() + radius * Math.cos(angle),
          center.getY() + radius * Math.sin(angle), Rotation2d.kZero);
    }
    points[SEGMENTS] = points[0];
    return points;
  }

  /** Slot names are display indices, not SGL track IDs or physical piece identities. */
  static String slotName(int index) { return String.format(Locale.ROOT, "%03d", index + 1); }

  /**
   * Publish every circle individually, including EMPTY arrays for formerly occupied slots.
   * Small training scenes update each robot loop; large scenes use 10 Hz for the overlay.
   * A count change bypasses throttling so removed pieces disappear immediately.
   */
  public void publish(List<Pose2d> centers, double now, BiConsumer<String, Pose2d[]> sink) {
    int count = centers.size();
    if (slots > 24 && count == lastCount && now >= lastPublished && now - lastPublished < 0.1)
      return;
    slots = Math.max(slots, count);
    for (int i = 0; i < slots; i++) {
      sink.accept(prefix + "/" + slotName(i),
          i < count ? outline(centers.get(i), radius) : new Pose2d[0]);
    }
    lastCount = count;
    lastPublished = now;
  }
}
