package frc.robot.sharks.sgl;

import static frc.robot.sharks.sgl.Localizer.*;
import static java.lang.Math.*;

/** A locked target can guide rotation from memory. Translation requires a new observation. */
public final class Search {
  public record Output(double forward, double omega, String phase, boolean done) {}

  private int id;
  private double start, alignedSince;
  private boolean memory;

  public int id() {
    return id;
  }

  public void begin(double now, boolean useMemory) {
    start = now;
    memory = useMemory;
    alignedSince = Double.NaN;
    id = 0;
  }

  private Output end(String reason) {
    return new Output(0, 0, reason, true);
  }

  public Output update(Localizer map, Pose robot, double now) {
    if (now - start >= 9) return end("Tempo esgotado");
    map.expire(now);
    if (id == 0) {
      Track choice = map.best(robot, now, memory);
      if (choice == null) return new Output(0, 3, "Varredura", false);
      id = choice.id();
    }
    Track t = map.get(id);
    if (t == null) return end("Expirou");
    double angle = robot.bearing(t.p()), distance = robot.p().distance(t.p());
    double omega = max(-3, min(3, 4 * angle));
    if (!map.visible(t) || now - t.seen() > .16 || t.seen() <= start) {
      if (!memory && !map.visible(t)) {
        id = 0;
        return new Output(0, 3, "Varredura", false);
      }
      if (abs(angle) < .19 && distance <= RANGE) {
        if (Double.isNaN(alignedSince)) alignedSince = now;
        if (now - alignedSince > .65) {
          map.forget(id);
          return end("Ausente");
        }
      } else alignedSince = Double.NaN;
      return new Output(0, omega, "Reconfirmar", false);
    }
    alignedSince = Double.NaN;
    if (distance <= .55 && abs(angle) < .14) return end("Chegou");
    double v = abs(angle) < .28 ? min(1.7, max(0, 2.4 * (distance - .45))) : 0;
    return new Output(v, omega, "Aproximar", false);
  }
}
