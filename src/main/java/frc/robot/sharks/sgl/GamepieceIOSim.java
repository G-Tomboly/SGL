package frc.robot.sharks.sgl;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.Timer;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import java.util.function.Supplier;
import frc.robot.sharks.sgl.SglGeometry.*;

/**
 * Deterministic training scene. Ground truth stays in this adapter; the subsystem sees only
 * noisy range/bearing packets at 10 Hz, delivered after simulated latency.
 */
public final class GamepieceIOSim implements GamepieceIO {
  private static final double PERIOD_S = 0.10;
  private static final double LATENCY_S = 0.04;
  private final Supplier<Pose2d> truth;
  private final Random noise = new Random(9199);
  private final List<Point> pieces = new ArrayList<>();
  private double nextCapture;
  private double pendingAt = -1;
  private double[] pending = new double[0];
  private double lastNow = -1;

  public GamepieceIOSim(Supplier<Pose2d> truth) {
    this.truth = truth;
    resetScene();
  }

  public void resetScene() {
    noise.setSeed(9199);
    pieces.clear();
    pieces.addAll(List.of(new Point(5, 4), new Point(7, 6), new Point(4, 7.15),
        new Point(9, 2), new Point(12, 5), new Point(14, 1)));
    pendingAt = -1;
    pending = new double[0];
    nextCapture = 0;
  }

  public void removeFirst() {
    if (!pieces.isEmpty()) pieces.remove(0);
  }

  @Override
  public void updateInputs(GamepieceIOInputs inputs) {
    double now = Timer.getFPGATimestamp();
    if (now < lastNow) resetScene();
    lastNow = now;
    if (pendingAt >= 0 && now - pendingAt >= LATENCY_S) {
      inputs.captureTimestamp = pendingAt;
      inputs.detections = pending;
      pendingAt = -1;
    }
    if (now >= nextCapture) {
      nextCapture = now + PERIOD_S;
      Pose2d robot = truth.get();
      Pose camera = new Pose(new Point(robot.getX(), robot.getY()),
          robot.getRotation().getRadians()).camera(SglConfig.SIM_CAMERA);
      List<Double> values = new ArrayList<>();
      for (Point piece : pieces) {
        double range = camera.point().distance(piece);
        double bearing = camera.bearing(piece);
        if (range <= SglConfig.MAX_RANGE_M && range > 0.08
            && Math.abs(bearing) <= SglConfig.HALF_FOV_RAD) {
          values.add(bearing + 0.004 * noise.nextGaussian());
          values.add(range + 0.018 * noise.nextGaussian());
          values.add(Math.min(100, 3.0 / (range * range)));
        }
      }
      pendingAt = now;
      pending = values.stream().mapToDouble(Double::doubleValue).toArray();
    }
  }
}
