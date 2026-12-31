package frc.robot.sharks.telemetry;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import java.util.List;
import org.littletonrobotics.junction.Logger;

/**
 * Curated, read-only telemetry for the team's dashboard. All display signals live
 * under RealOutputs/Inserir; the original subsystem logs remain available for diagnosis.
 * Nothing in this class feeds back into robot control or the localization estimator.
 */
public final class AdvantageScopeView {
  private static final String FIELD = "Inserir/2D/";
  private static final String GRAPH = "Inserir/Graficos/";
  private static final int TRAINING_SLOTS = 6;

  // The 2026 MapleSim fuel collider has a 7.5 cm radius. SGL rings are deliberately
  // larger to distinguish uncertain camera estimates from the physical piece.
  static final double FUEL_RADIUS_M = 0.075;
  static final double VISIBLE_RADIUS_M = 0.13;
  static final double MEMORY_RADIUS_M = 0.19;
  static final double TARGET_RADIUS_M = 0.25;

  private final CircleOverlay fuel = new CircleOverlay(
      FIELD + "Fuels/Circulos", FUEL_RADIUS_M, TRAINING_SLOTS);
  private final CircleOverlay visible = new CircleOverlay(
      FIELD + "SGL/Visiveis/Circulos", VISIBLE_RADIUS_M, TRAINING_SLOTS);
  private final CircleOverlay memory = new CircleOverlay(
      FIELD + "SGL/Memoria/Circulos", MEMORY_RADIUS_M, TRAINING_SLOTS);
  private final CircleOverlay target = new CircleOverlay(
      FIELD + "SGL/Alvo/Circulo", TARGET_RADIUS_M, 1);

  public void publishDrive(Pose2d estimate, ChassisSpeeds speed,
      List<Pose2d> path, List<Pose2d> pathTarget) {
    Logger.recordOutput(FIELD + "Robo/Odometria", estimate);
    Logger.recordOutput(FIELD + "Autonomo/Trajetoria", path.toArray(Pose2d[]::new));
    Logger.recordOutput(FIELD + "Autonomo/PoseAlvo", pathTarget.toArray(Pose2d[]::new));
    Logger.recordOutput(GRAPH + "Drive/Velocidade_mps",
        Math.hypot(speed.vxMetersPerSecond, speed.vyMetersPerSecond));
    Logger.recordOutput(GRAPH + "Drive/VelocidadeAngular_rad_s", speed.omegaRadiansPerSecond);
  }

  public void publishPhysics(Pose2d truth, Pose2d estimate, List<Pose2d> centers,
      String scene, double now) {
    Logger.recordOutput(FIELD + "Robo/Fisico", truth);
    Logger.recordOutput(FIELD + "Fuels/Centros", centers.toArray(Pose2d[]::new));
    Logger.recordOutput(GRAPH + "Simulacao/QuantidadeFuels", centers.size());
    Logger.recordOutput(GRAPH + "Simulacao/ErroPose_m",
        estimate.getTranslation().getDistance(truth.getTranslation()));
    Logger.recordOutput(GRAPH + "Simulacao/Cena", scene);
    fuel.publish(centers, now, Logger::recordOutput);
  }

  public void publishSgl(List<Pose2d> seen, List<Pose2d> remembered, List<Pose2d> fov,
      List<Pose2d> trail, double now, int detectionCount, boolean cameraFresh) {
    Logger.recordOutput(FIELD + "SGL/CameraFOV", fov.toArray(Pose2d[]::new));
    Logger.recordOutput(FIELD + "SGL/Rastro", trail.toArray(Pose2d[]::new));
    Logger.recordOutput(FIELD + "SGL/Visiveis/Centros", seen.toArray(Pose2d[]::new));
    Logger.recordOutput(FIELD + "SGL/Memoria/Centros", remembered.toArray(Pose2d[]::new));
    Logger.recordOutput(GRAPH + "SGL/Visiveis", seen.size());
    Logger.recordOutput(GRAPH + "SGL/Deteccoes", detectionCount);
    Logger.recordOutput(GRAPH + "SGL/Memoria", remembered.size());
    Logger.recordOutput(GRAPH + "SGL/CameraFresh", cameraFresh);
    visible.publish(seen, now, Logger::recordOutput);
    memory.publish(remembered, now, Logger::recordOutput);
  }

  /** A target circle exists only while a field-positioned memory target exists. */
  public void publishSearch(List<Pose2d> targetPoses, List<Pose2d> bearing, String phase,
      int targetId, double elapsed, double confidence, double now) {
    Logger.recordOutput(FIELD + "SGL/Alvo/Centro", targetPoses.toArray(Pose2d[]::new));
    Logger.recordOutput(FIELD + "SGL/Alvo/Direcao", bearing.toArray(Pose2d[]::new));
    target.publish(targetPoses, now, Logger::recordOutput);
    Logger.recordOutput(GRAPH + "SGL/Estado", phase);
    Logger.recordOutput(GRAPH + "SGL/AlvoID", targetId);
    Logger.recordOutput(GRAPH + "SGL/TempoBusca_s", elapsed);
    Logger.recordOutput(GRAPH + "SGL/ConfiancaAlvo", confidence);
  }
}
