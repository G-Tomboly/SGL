package frc.robot.sharks.sgl;

import static frc.robot.sharks.sgl.Localizer.*;
import static java.lang.Math.*;

import java.util.*;

/** Truth stays in the simulator. Only range and bearing leave the camera. */
public final class Scene {
  private final List<Point> pieces = new ArrayList<>();
  private final Random random = new Random();

  public void reset() {
    random.setSeed(9199);
    pieces.clear();
    pieces.addAll(
        List.of(
            new Point(5, 4),
            new Point(7, 6),
            new Point(4, 7.15),
            new Point(9, 2),
            new Point(12, 5),
            new Point(14, 1)));
  }

  public List<Point> truth() {
    return List.copyOf(pieces);
  }

  public void removeFirst() {
    if (!pieces.isEmpty()) pieces.remove(0);
  }

  public List<Reading> camera(Pose robot) {
    List<Reading> frame = new ArrayList<>();
    for (Point p : pieces) {
      double d = robot.p().distance(p), a = robot.bearing(p);
      if (d <= RANGE && abs(a) <= HALF_FOV && d > .1)
        frame.add(new Reading(d + .018 * random.nextGaussian(), a + .004 * random.nextGaussian()));
    }
    return frame;
  }
}
