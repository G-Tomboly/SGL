package frc.robot.sharks.sgl;

import static java.lang.Math.*;

import java.util.*;

/** Coordinates in meters in the blue field frame. All timestamps in monotonic seconds. */
public final class Localizer {
  public record Point(double x, double y) {
    public double distance(Point p) {
      return hypot(x - p.x, y - p.y);
    }
  }

  public record Pose(Point p, double yaw) {
    public double bearing(Point q) {
      double a = atan2(q.y - p.y, q.x - p.x) - yaw;
      return atan2(sin(a), cos(a));
    }
  }

  public record Reading(double range, double bearing) {}

  public record Track(int id, Point p, double seen, int hits) {
    public double confidence(double now) {
      return min(1, hits / 3.0) * max(0, 1 - (now - seen) / TTL);
    }
  }

  public static final double TTL = 15, RANGE = 5, HALF_FOV = toRadians(35);
  private final Map<Integer, Track> tracks = new LinkedHashMap<>();
  private int nextId = 1;
  private double lastFrame = Double.NEGATIVE_INFINITY;

  public void reset() {
    tracks.clear();
    nextId = 1;
    lastFrame = Double.NEGATIVE_INFINITY;
  }

  public Collection<Track> tracks() {
    return List.copyOf(tracks.values());
  }

  public Track get(int id) {
    return tracks.get(id);
  }

  public void forget(int id) {
    tracks.remove(id);
  }

  public void expire(double now) {
    tracks.values().removeIf(t -> now - t.seen >= TTL);
  }

  public boolean visible(Track t) {
    return t.seen == lastFrame;
  }

  /** One association per track per frame. The pose must correspond to capture time. */
  public void frame(double now, Pose pose, List<Reading> readings) {
    if (!Double.isFinite(now) || now <= lastFrame) return;
    expire(now);
    lastFrame = now;
    for (var r : readings) {
      if (!(r.range > 0 && r.range <= RANGE + .1 && abs(r.bearing) <= HALF_FOV + .03)) continue;
      double a = pose.yaw + r.bearing;
      Point q = new Point(pose.p.x + r.range * cos(a), pose.p.y + r.range * sin(a));
      if (!(q.x >= 0 && q.x <= 16.55 && q.y >= 0 && q.y <= 8.1)) continue;
      Track old =
          tracks.values().stream()
              .filter(t -> t.seen != now && t.p.distance(q) < .35)
              .min(Comparator.comparingDouble(t -> t.p.distance(q)))
              .orElse(null);
      if (old == null) {
        tracks.put(nextId, new Track(nextId++, q, now, 1));
      } else {
        Point filtered = new Point(.65 * old.p.x + .35 * q.x, .65 * old.p.y + .35 * q.y);
        tracks.put(old.id, new Track(old.id, filtered, now, old.hits + 1));
      }
    }
  }

  public Track best(Pose robot, double now, boolean memory) {
    expire(now);
    return tracks.values().stream()
        .filter(t -> t.hits >= 2 && (memory || visible(t)))
        .min(
            Comparator.comparingDouble(
                t ->
                    robot.p.distance(t.p)
                        + .35 * abs(robot.bearing(t.p))
                        + 1.5 * (1 - t.confidence(now))))
        .orElse(null);
  }
}
