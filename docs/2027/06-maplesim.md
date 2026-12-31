# 06 — MapleSim: simulação física da Sharks

## Objetivo

A simulação deve executar os mesmos comandos da programação real, sem trocar o controle PS5
nem substituir o autônomo por uma animação. No modo SIM, o MapleSim 0.4.0-beta calcula as forças
dos módulos, a aderência, o movimento do chassi, a carga na bateria e as colisões no campo 2026.
A odometria continua trabalhando com leituras simuladas de encoders e do Pigeon, como no robô real.

O mundo físico não é a estimativa do robô. O SGL e a visão observam a pose física
por suas câmeras simuladas e enviam apenas medições ao algoritmo.

## Estrutura

| Arquivo | Responsabilidade |
|---|---|
| `MapleSimulationWorld` | Cria uma única arena e drivetrain, registra os módulos, avança a física, gerencia os Fuel. |
| `MapleOdometryClock` | Produz um lote de timestamps compartilhado pelos quatro módulos e gyro. |
| `ModuleIOSim` | Controladores de velocidade e ângulo executados a cada subpasso de física; lê encoder, tensão e corrente físicos. |
| `GyroIOSim` | Pigeon 2 simulado, com os mesmos timestamps dos módulos. |
| `Drive` | Cinemática, estimador, PathPlanner e limites compartilhados entre REAL e SIM. |
| `VisionIOSim` | AprilTags com ruído/latência, com base na pose física. |
| `GamepieceIOSim` | Converte Fuel presentes na arena em range, bearing e área simulados. |

O loop do robô é 20 ms. O método `overrideSimulationTimings(Seconds.of(0.020), 40)`
recebe o período TOTAL do robô e divide internamente por 40: 0,5 ms por subpasso de física. A relação elevada e a baixa
inércia da direção exigem esse intervalo menor para estabilidade do integrador. Os sensores
publicam quatro amostras sincronizadas por ciclo, a cada 5 ms (200 Hz), selecionadas
dos mesmos subpassos físicos para os quatro módulos e o gyro.
É configurado uma vez antes dos objetos MapleSim. `Robot.simulationPeriodic` avança a arena
uma vez; não há chamadas de física em `ModuleIOSim.updateInputs` nem em REPLAY.

## Parâmetros físicos iniciais

- Massa com bateria e bumpers: 20,4 kg.
- Centros dos módulos: 0,5334 m entre rodas; mesma ordem FL, FR, BL, BR da cinemática.
- Redução: 6,75:1 de tração; 150/7:1 de direção. Raio de roda: 0,0482 m.
- Motores: Kraken X60 FOC para os dois eixos (mesmo modelo usado anteriormente em SIM).
- Atrito roda/tapete: 1,1; tensão de atrito dos módulos lida da configuração Phoenix.
- Limites de corrente de estator: 60 A de tração e 40 A de direção. A biblioteca aproxima
  os limites; não reproduz todos os modos de proteção Phoenix nem os limites de supply.
- Envelope quadrado de bumper estimado de massa e momento de inércia: aproximadamente 0,856 m.
  Medir comprimento e largura reais em 2027. O MapleSim não aceita inércia de steer
  menor que 0,005 kg·m² no modelo; usamos esse mínimo somente em SIM.
- Ganhos de simulação independentes dos reais. kV automático do motor/redução; kS de
  0,25 V para compensar o atrito inicial. O tuning continua disponível em `Sim/Drive`
  e `Sim/Steer`.

Os offsets e inversões do hardware não são aplicados novamente aos encoders ideais de mecanismo.
O chassi não recebe velocidades diretamente: motores solicitam tensão, MapleSim calcula a força.
O método de reset deliberado zera velocidade do corpo; não teletransportamos por fusão de visão.

## Executando no Linux

```bash
git switch season-2027
git pull
bash scripts/test-sgl.sh
bash scripts/test-maple-timing.sh
./gradlew clean test
./gradlew simulateJava
```

No Windows use `gradlew.bat`. Na janela simgui, arraste o DualSense para o joystick 0.
Habilite Teleop: eixos 0/1 para translação e 3 para giro; Cruz alterna velocidade.
R1 mantém tracking enquanto os sticks estiverem neutros. Soltar R1 ou mover os sticks cancela.
Não é necessário conectar o roboRIO.

## Cenas

A cena inicial de treino é esparsa, com seis Fuel físicos em posições de treino e
uma peça na direção do path GoForward. Circle remove a peça principal da cena; Touchpad
recarrega a cena e limpa a memória. Em Elastic/SmartDashboard (SIM apenas):

- `Simulation/Training Field`: recarrega seis Fuel de treino.
- `Simulation/REBUILT Field`: distribuição oficial do MapleSim 2026 em modo eficiente.
- `Simulation/Scene`, `Simulation/FuelCount`, `Simulation/SubstepMs`: diagnóstico.

No seletor de autos: `AutoSquare` testa a trajetória e CorrectPath; `TrackingFuel` testa o
seguimento de peça; `SGL | Memory`, `SGL | Camera only` e `SGL | Piece removed` preparam
duas peças em uma cena separada, viram o robô para fora da visão inicial e comparam a busca.
Quando uma peça é removida, desaparece o corpo físico; o mapa do SGL conserva a hipótese até
o algoritmo invalidá-la. Uma peça empurrada também muda de posição na câmera.

## AdvantageScope 2D

Conecte a localhost/NetworkTables. Use campo 2026 REBUILT, origem da aliança azul.
O [painel 2D e a pasta Inserir](07-advantagescope.md) organizam os sinais abaixo
e publicam também contornos circulares individuais para as Fuel:

- `Odometry/Robot` (pose estimada) e `Simulation/GroundTruthPose` (pose física).
- `Simulation/Fuel` (Pose2d[] das peças físicas no chão).
- `SGL/2D/Visiveis`, `SGL/2D/Memoria`, `SGL/2D/Alvo`, `SGL/2D/CameraFOV`.
- `Simulation/PoseErrorM`, `Simulation/ActualChassisSpeeds`, `Odometry/SampleCount`,
  `Odometry/RejectedSamples`, `Odometry/GyroSamplesAvailable`.
- `BatterySim/BatteryVoltage (Volts)`, `BatterySim/TotalCurrent (Amps)` e sinais dos módulos.

A pose e as peças físicas são somente referências de análise. Elas nunca alimentam diretamente
a estimativa do robô nem o mapa SGL; entram apenas nos modelos das câmeras.

## Testes e limites

O script de timing verifica o intervalo, monotonicidade, proteção de lotes e reset sem HAL.
O teste Gradle `MapleSimulationSmokeTest` utiliza HAL e MapleSim sem GUI e tenta translação,
giro, reset do estimador, odometria e remoção de Fuel. Os outros testes verificam o núcleo SGL
e as estratégias de busca; eles não comprovam desempenho de trajetória no campo. Execute
os autos pela GUI e use os logs para ajustar ganhos, tolerâncias e restrições.

A arena e a configuração de Fuel são de 2026, não antecipam o jogo 2027. Colisores de rampas
são aproximações planas. O detector e o modelo de AprilTags não simulam uma imagem de câmera,
oclusão por estruturas ou outro robô. O intake real não foi projetado; não há captura física
automática. O modelo representa colisão no plano e não simula tombamento ou pitch/roll.
Nenhum teste em SIM substitui calibração e ensaios de bancada.
