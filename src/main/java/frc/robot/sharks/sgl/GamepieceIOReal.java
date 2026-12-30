package frc.robot.sharks.sgl;

import edu.wpi.first.networktables.DoubleArraySubscriber;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.sharks.subsystems.vision.VisionTimestampUtil;
import java.util.ArrayList;
import java.util.List;

/**
 * Limelight detector adapter. A fresh empty frame differs from a disconnected camera.
 * The shared camera is switched by Vision; the dedicated one stays on its detector pipeline.
 */
public final class GamepieceIOReal implements GamepieceIO {
  private final NetworkTable table;
  private final DoubleArraySubscriber target;
  private final DoubleArraySubscriber raw;
  private double pipelineEntered = Double.POSITIVE_INFINITY;
  private boolean wasDetector;

  public GamepieceIOReal(String name, boolean dedicated) {
    table = NetworkTableInstance.getDefault().getTable(name);
    target = table.getDoubleArrayTopic("t2d").subscribe(new double[0]);
    raw = table.getDoubleArrayTopic("rawdetections").subscribe(new double[0]);
    if (dedicated) table.getEntry("pipeline").setNumber(SglConfig.DETECTOR_PIPELINE);
  }

  @Override
  public void updateInputs(GamepieceIOInputs inputs) {
    double now = Timer.getFPGATimestamp();
    inputs.captureTimestamp = -1;
    inputs.detections = new double[0];
    boolean detector = table.getEntry("getpipe").getDouble(-1) == SglConfig.DETECTOR_PIPELINE;
    if (detector && !wasDetector) pipelineEntered = now;
    wasDetector = detector;
    if (!detector) return;

    var frame = target.getAtomic();
    double[] t = frame.value;
    if (t.length < 10 || !Double.isFinite(t[0]) || t[0] < 0) return;
    double capture = VisionTimestampUtil.timestampCaptura(frame.timestamp, t[2] + t[3],
        now, SglConfig.FRAME_MAX_AGE_S);
    // Reject data from before/during the pipeline transition.
    if (!(capture > pipelineEntered + 0.05) || capture > now) return;

    List<Double> values = new ArrayList<>();
    if (t[0] >= 1) {
      var detections = raw.getAtomic();
      double[] data = detections.value;
      // Both topics have separate publication times; never use a retained old raw array.
      boolean sameFrame = data.length > 0 && data.length % 12 == 0
          && Math.abs(detections.timestamp - frame.timestamp) <= 20_000
          && detections.timestamp / 1e6 > pipelineEntered;
      if (sameFrame) {
        for (int i = 0; i < data.length; i += 12) {
          if (data[i] == SglConfig.DETECTOR_CLASS_ID) {
            int before = values.size();
            append(values, data[i + 1], data[i + 2], data[i + 3]);
            if (before == values.size()) return; // malformed expected target, not proof of absence
          }
        }
      }
      // t2d[10] is the primary detector class when supported by the camera firmware.
      // Older firmware may omit it; allow that only for a verified single-class model.
      if (!sameFrame) {
        boolean hasClass = t.length > 10 && Double.isFinite(t[10]) && t[10] >= 0;
        if (hasClass ? t[10] != SglConfig.DETECTOR_CLASS_ID
            : !SglConfig.SINGLE_CLASS_PIPELINE) return;
        append(values, t[6], t[7], t[8]);
        if (values.isEmpty()) return;
      }
    }
    inputs.captureTimestamp = capture;
    inputs.detections = values.stream().mapToDouble(Double::doubleValue).toArray();
  }

  private static void append(List<Double> values, double tx, double ty, double area) {
    var d = SglGeometry.fromAngles(tx, ty, area, SglConfig.REAL_CAMERA,
        SglConfig.REAL_CALIBRATED);
    if (!d.valid()) return;
    values.add(d.bearing());
    values.add(d.range());
    values.add(d.area());
  }
}
