package frc.robot.sharks.simulation;

/**
 * Creates one timestamp batch per physics step. Every module and the gyro read the same batch.
 * The physics step is fixed; FPGA time anchors the last sample for vision latency compensation.
 */
public final class MapleOdometryClock {
  private final int substeps;
  private final double dt;
  private double lastEnd = Double.NaN;
  private double[] batch = new double[0];

  public MapleOdometryClock(int substeps, double periodSeconds) {
    if (substeps < 1 || !Double.isFinite(periodSeconds) || periodSeconds <= 0)
      throw new IllegalArgumentException("Invalid simulation timing");
    this.substeps = substeps;
    dt = periodSeconds / substeps;
  }

  public double substepSeconds() { return dt; }

  public void recordStep(double endSeconds) {
    if (!Double.isFinite(endSeconds) || endSeconds <= 0
        || (Double.isFinite(lastEnd) && endSeconds <= lastEnd)) {
      clearBatch();
      return;
    }
    // Normal case: fixed substep spacing. If the host loop was unusually short,
    // keep the batch strictly monotonic within the actual time available.
    double spacing = Double.isFinite(lastEnd)
        ? Math.min(dt, (endSeconds - lastEnd) / substeps) : dt;
    if (endSeconds - (substeps - 1) * spacing < 0) {
      clearBatch();
      return;
    }
    batch = new double[substeps];
    for (int i = 0; i < substeps; i++) batch[i] = endSeconds - (substeps - 1 - i) * spacing;
    lastEnd = endSeconds;
  }

  /** A teleport must not expose encoder or gyro samples collected before the new pose. */
  public void clearBatch() { batch = new double[0]; }
  public double[] timestamps() { return batch.clone(); }
  public double latestTimestamp() { return batch.length == 0 ? -1 : batch[batch.length - 1]; }
}
