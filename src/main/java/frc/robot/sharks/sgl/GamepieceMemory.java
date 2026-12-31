package frc.robot.sharks.sgl;

import java.util.Collection;
import java.util.Comparator;
import java.util.HashSet;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;
import frc.robot.sharks.sgl.SglGeometry.*;

/**
 * Tracks observations in the blue-origin field frame. Only unique capture timestamps add hits.
 * Confidence describes persistence and freshness, not the detector's statistical probability.
 * Entries are hypotheses; no entry authorizes translation without a fresh camera observation.
 */
public final class GamepieceMemory {
  public record Track(int id, Point point, double lastSeen, int hits) {
    public double confidence(double now) {
      if (!Double.isFinite(now)) return 0;
      return Math.min(1, hits / 3.0)
          * Math.max(0, 1 - Math.max(0, now - lastSeen) / SglConfig.MEMORY_TTL_S);
    }
  }

  private final Map<Integer, Track> tracks = new LinkedHashMap<>();
  private final double fieldLength;
  private final double fieldWidth;
  private int nextId = 1;
  private double lastFrame = Double.NEGATIVE_INFINITY;

  public GamepieceMemory(double fieldLength, double fieldWidth) {
    this.fieldLength = fieldLength;
    this.fieldWidth = fieldWidth;
  }

  public void clear() {
    tracks.clear();
    lastFrame = Double.NEGATIVE_INFINITY;
    // Never recycle IDs during the same process: logs can distinguish successive hypotheses.
  }

  public void expire(double now) {
    tracks.values().removeIf(t -> now - t.lastSeen() >= SglConfig.MEMORY_TTL_S);
  }

  public Collection<Track> tracks() { return List.copyOf(tracks.values()); }
  public Track get(int id) { return tracks.get(id); }
  public void forget(int id) { tracks.remove(id); }
  public boolean visible(Track track, double now) {
    return track.lastSeen() == lastFrame && now >= lastFrame
        && now - lastFrame <= SglConfig.FRAME_MAX_AGE_S;
  }

  public void observe(double capture, Pose camera, List<Detection> detections) {
    if (!Double.isFinite(capture) || capture <= lastFrame || !camera.finite()) return;
    expire(capture);
    lastFrame = capture;
    Set<Integer> matched = new HashSet<>();
    for (Detection detection : detections) {
      if (!detection.valid() || !detection.hasRange()) continue;
      Point observed = camera.project(detection.range(), detection.bearing());
      if (!observed.finite() || observed.x() < 0 || observed.x() > fieldLength
          || observed.y() < 0 || observed.y() > fieldWidth) continue;

      Track previous = tracks.values().stream()
          .filter(t -> !matched.contains(t.id())
              && t.point().distance(observed) <= SglConfig.ASSOCIATION_RADIUS_M)
          .min(Comparator.comparingDouble(t -> t.point().distance(observed))).orElse(null);
      if (previous == null) {
        // Nearly identical boxes in one image are duplicates, not additional confidence.
        if (tracks.values().stream().anyMatch(t -> matched.contains(t.id())
            && t.point().distance(observed) < 0.10)) continue;
        if (tracks.size() >= SglConfig.MAX_TRACKS) continue;
        int id = nextId++;
        tracks.put(id, new Track(id, observed, capture, 1));
        matched.add(id);
      } else {
        Point filtered = new Point(0.65 * previous.point().x() + 0.35 * observed.x(),
            0.65 * previous.point().y() + 0.35 * observed.y());
        tracks.put(previous.id(), new Track(previous.id(), filtered, capture,
            Math.min(3, previous.hits() + 1)));
        matched.add(previous.id());
      }
    }
  }

  /** A short turn to a nearby, recently observed piece is preferred to an old distant guess. */
  public Track best(Pose camera, double now) {
    expire(now);
    if (!camera.finite()) return null;
    return tracks.values().stream()
        .filter(t -> t.hits() >= SglConfig.MIN_MEMORY_HITS
            && t.confidence(now) >= SglConfig.MIN_MEMORY_CONFIDENCE
            && camera.point().distance(t.point()) <= SglConfig.MAX_RANGE_M)
        .min(Comparator.comparingDouble(t -> camera.point().distance(t.point())
            + 0.35 * Math.abs(camera.bearing(t.point())) + 1.5 * (1 - t.confidence(now))))
        .orElse(null);
  }
}
