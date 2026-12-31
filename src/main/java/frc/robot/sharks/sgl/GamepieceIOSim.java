package frc.robot.sharks.sgl;

import edu.wpi.first.wpilibj.Timer;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import frc.robot.sharks.simulation.MapleSimulationWorld;
import frc.robot.sharks.sgl.SglGeometry.*;

/**
 * Camera model observing actual grounded Fuel bodies in MapleSim. The algorithm receives only
 * noisy range/bearing packets at 10 Hz, delivered after simulated latency, not ground truth.
 */
public final class GamepieceIOSim implements GamepieceIO {
  private static final double PERIOD_S = 0.10;
  private static final double LATENCY_S = 0.04;
  private final MapleSimulationWorld world;
  private final Random noise = new Random(9199);
  private double nextCapture;
  private double pendingAt = -1;
  private double[] pending = new double[0];
  private double lastNow = -1;

  private long resetRevision = -1;

  public GamepieceIOSim(MapleSimulationWorld world) {
    this.world = world;
  }

  private void resetCamera() {
    noise.setSeed(9199);
    pendingAt = -1;
    pending = new double[0];
    nextCapture = 0;
  }

  public void resetScene() { world.resetTrainingFuel(); resetCamera(); }
  public void resetExerciseScene() { world.resetSglExerciseFuel(); resetCamera(); }
  public void resetCompetitionScene() { world.resetCompetitionFuel(); resetCamera(); }
  public void removeFirst() { world.removeTrainingTarget(); }

  @Override
  public void updateInputs(GamepieceIOInputs inputs) {
    double now = Timer.getFPGATimestamp();
    if (now < lastNow || resetRevision != world.resetRevision()) {
      resetRevision = world.resetRevision();
      resetCamera();
      inputs.captureTimestamp = -1;
      inputs.detections = new double[0];
    }
    lastNow = now;
    if (pendingAt >= 0 && now - pendingAt >= LATENCY_S) {
      inputs.captureTimestamp = pendingAt;
      inputs.detections = pending;
      pendingAt = -1;
    }
    double frameAt = world.frameTimestamp();
    if (now >= nextCapture && frameAt > 0 && frameAt <= now) {
      nextCapture = now + PERIOD_S;
      var robot = world.pose();
      Pose camera = new Pose(new Point(robot.getX(), robot.getY()),
          robot.getRotation().getRadians()).camera(SglConfig.SIM_CAMERA);
      List<Double> values = new ArrayList<>();
      for (var fuel : world.fuelPoses()) {
        Point piece = new Point(fuel.getX(), fuel.getY());
        double range = camera.point().distance(piece);
        double bearing = camera.bearing(piece);
        if (range <= SglConfig.MAX_RANGE_M && range > 0.08
            && Math.abs(bearing) <= SglConfig.HALF_FOV_RAD) {
          values.add(bearing + 0.004 * noise.nextGaussian());
          values.add(range + 0.018 * noise.nextGaussian());
          values.add(Math.min(100, 3.0 / (range * range)));
        }
      }
      pendingAt = frameAt;
      pending = values.stream().mapToDouble(Double::doubleValue).toArray();
    }
  }
}
