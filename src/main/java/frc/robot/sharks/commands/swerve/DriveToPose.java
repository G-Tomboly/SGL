package frc.robot.sharks.commands.swerve;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.sharks.Constants.Autonomo;
import frc.robot.sharks.subsystems.swerve.Drive;
import frc.robot.sharks.subsystems.swerve.control.AutoTuning;
import frc.robot.sharks.subsystems.swerve.control.PoseCorrectionController;
import org.littletonrobotics.junction.Logger;

/** Corrige a pose final de um path com velocidade final zero, sem resetar a odometria. */
public final class DriveToPose extends Command {
  private final Drive drive;
  private String pathName = "";
  private long poseRevision;
  private final Timer timer = new Timer();
  private Pose2d target;
  private int stableCycles;
  private double timeoutSeconds = Autonomo.CORRECAO_TIMEOUT_S;

  public DriveToPose(Drive drive) {
    this.drive = drive;
    addRequirements(drive);
    setName("CorrectPath");
  }

  @Override
  public void initialize() {
    target = null;
    stableCycles = 0;
    timeoutSeconds = AutoTuning.lerDoDashboard().correcaoTimeoutS();
    timer.restart();
    drive.stopImmediately();
    pathName = "";
    poseRevision = drive.getPoseRevision();
    var completed = drive.takeCorrectionTarget();
    if (completed.isEmpty() || drive.isSafetyBlocked() || poseRevision != drive.getPoseRevision() || !DriverStation.isAutonomousEnabled()) {
      publishStatus("Sem path concluido elegivel");
      return;
    }
    pathName = completed.get().pathName();
    target = completed.get().pose();
    drive.publicarAlvoCorrecao(target);
    publishStatus("Corrigindo");
  }

  @Override
  public void execute() {
    if (target == null || drive.isSafetyBlocked() || poseRevision != drive.getPoseRevision() || !DriverStation.isAutonomousEnabled()) {
      drive.stopImmediately();
      return;
    }
    Pose2d current = drive.getPose();
    ChassisSpeeds measured = drive.getChassisSpeeds();
    var settings = AutoTuning.lerDoDashboard();
    timeoutSeconds = settings.correcaoTimeoutS();
    var result = PoseCorrectionController.calculate(
        current, target, measured, settings.toCorrecaoConfig());
    stableCycles = result.settled() ? stableCycles + 1 : 0;
    drive.runVelocity(result.speeds());
    Logger.recordOutput("Autonomo/Correcao/ErroPosicaoM", result.positionErrorM());
    Logger.recordOutput("Autonomo/Correcao/ErroHeadingDeg", Math.toDegrees(result.headingErrorRad()));
    SmartDashboard.putNumber("Autonomo/Correcao/ErroPosicaoM", result.positionErrorM());
    SmartDashboard.putNumber("Autonomo/Correcao/ErroHeadingDeg", Math.toDegrees(result.headingErrorRad()));
  }

  @Override
  public boolean isFinished() {
    return target == null || drive.isSafetyBlocked() || poseRevision != drive.getPoseRevision() || !DriverStation.isAutonomousEnabled()
        || stableCycles >= Autonomo.CORRECAO_CICLOS_ESTAVEIS
        || timer.hasElapsed(timeoutSeconds);
  }

  @Override
  public void end(boolean interrupted) {
    drive.stopImmediately();
    timer.stop();
    if (interrupted || drive.isSafetyBlocked() || poseRevision != drive.getPoseRevision() || !DriverStation.isAutonomousEnabled()) {
      publishStatus("Interrompido");
    } else if (target == null) {
      publishStatus("Sem path concluido elegivel");
    } else if (stableCycles >= Autonomo.CORRECAO_CICLOS_ESTAVEIS) {
      publishStatus("Pose atingida");
    } else {
      publishStatus("Timeout");
      DriverStation.reportWarning("Correcao final excedeu o tempo em " + pathName, false);
    }
  }

  private void publishStatus(String status) {
    SmartDashboard.putString("Autonomo/Correcao/Path", pathName);
    SmartDashboard.putString("Autonomo/Correcao/Status", status);
    Logger.recordOutput("Autonomo/Correcao/Path", pathName);
    Logger.recordOutput("Autonomo/Correcao/Status", status);
    if (!pathName.isBlank()) Logger.recordOutput("Autonomo/Correcao/" + pathName + "/Status", status);
  }
}
