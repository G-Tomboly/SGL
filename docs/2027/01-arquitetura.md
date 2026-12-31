# 01 — Arquitetura

## Regra de responsabilidade

O comando decide **o que** executar. O subsistema controla **como**. O IO é a fronteira entre
software e dispositivo. Nenhum comando chama diretamente um TalonFX ou uma entrada de câmera.
Essa separação facilita depurar o robô sem mexer no hardware e evita espalhar a lógica de controle.

```mermaid
flowchart TD
    DS[Driver Station / PS5] --> Bind[RobotContainer + DriverControls]
    Auto[PathPlanner / Choreo] --> Manager[AutonomousManager]
    Bind --> C[Commands]
    Manager --> C
    C --> Drive[Drive]
    Drive --> K[Kinematics / limits / safety]
    K --> M[Module]
    M --> IO[ModuleIO REAL / SIM / REPLAY]
    G[GyroIO + module encoders] --> O[Odometry / pose estimator]
    O --> Drive
    V[VisionIO] --> A[AprilTag validation and fusion]
    A --> O
    GP[GamepieceIO] --> SGL[GamepieceLocalization]
    O --> SGL
    SGL --> Memory[GamepieceMemory]
    SGL --> Search[GamepieceSearch]
    Memory --> Search
    Search --> C
    IO --> Log[AdvantageKit / NT4]
    O --> Log
    SGL --> Log
```

### Ciclo de 20 ms

1. O scheduler atualiza os subsistemas registrados.
2. Drive lê os IOs sob lock, fecha o lock e processa amostras válidas de odometria.
3. Vision valida frames, IDs, timestamp, distância e ambiguidade. A fusão pode corrigir o
   estimador; o driver mantém a referência de controle independente.
4. GamepieceLocalization lê frames do detector, usa a pose interpolada de captura e atualiza o mapa.
5. O comando agendado calcula os setpoints. Drive limita velocidades, acelerações, derating e estado
   de segurança antes de converter para quatro módulos.
6. Logs registram entradas, resultados, diagnósticos e status, inclusive situações sem alvo.

O scheduler garante exclusividade de subsistema. O TrackGamepiece deve possuir Drive, Vision e
GamepieceLocalization. Não agende tracking e path simultaneamente. A coleta de observações SGL,
por outro lado, roda sem possuir o drivetrain.

### Referenciais

- Robô: +X frente (lado definido como frente na calibração), +Y esquerda, +Z para cima.
- Campo: origem azul; +X e +Y fixos, independentemente da aliança.
- Rotação: anti-horária positiva. Internamente, radianos. Graus apenas na câmera e interfaces.
- Piloto: orientação field-relative com ajuste de frente e inversão da aliança, não uma mudança
  da origem oficial do campo.
- Limelight: tx positivo à direita; SGL inverte a direção e projeta a direção óptica.
- Cada módulo conserva sua ordem FL, FR, BL, BR e o próprio offset.

### Modos de execução

| Modo | Swerve | AprilTags | Gamepiece |
| --- | --- | --- | --- |
| REAL | Phoenix, Pigeon, CANcoder | Limelight / NT | Limelight compartilhada ou dedicada |
| SIM | Módulos, Pigeon e chassis físicos MapleSim | VisionIOSim e pose física independente | Fuel físico, detector 2D com ruído e atraso |
| REPLAY | Inputs gravados, IO sem atuadores | Inputs gravados | Inputs gravados; verificar os relógios do log |

A cena SIM usa a arena REBUILT 2026, com colisões planas, aderência, massa, bateria e
Fuel físico. Há cena de treino esparsa e opção de iniciar a distribuição de jogo original.
Ainda não existe mecanismo físico de intake, nem modelo de inclinação ou oclusão de câmera.
O SGL nunca recebe a lista de posições verdadeiras: somente a IO da câmera possui acesso.
`Drive.relocalizeFromVision` corrige apenas a estimativa; `Drive.setPose` é o reset explícito
do corpo físico (por exemplo, começo do autônomo).

A revisão de pose é incrementada em reset, recuperação de odometria e saltos de fusão relevantes.
O mapa é limpo ao mudar de referencial, em vez de usar coordenadas que já não representam o campo.

## Arquivos centrais

| Arquivo | Responsabilidade |
| --- | --- |
| Robot | modo, lifecycle, scheduler, log e cancelamento do auto |
| RobotContainer | criação de dependências, configuração de botões, diagnóstico |
| DriverControls | eixos, disponibilidade, neutralidade e override |
| AutonomousManager | seleção e catálogo de comandos; ensaios SIM separados |
| Drive | kinematics, estimator, segurança, limites, PathPlanner, publicação |
| Module / ModuleIO | conversão roda/motor, feedback, otimização, real e sim |
| SwerveOdometry | aquisição sincronizada de amostras Phoenix |
| Vision | escolha MT1/MT2, consenso de relocalização e fusão |
| GamepieceLocalization | coordena câmera, memória e overlays |
| GamepieceMemory | associação e duração da hipótese |
| GamepieceSearch | estado de aquisição independente de WPILib |
| TrackGamepiece | traduz saída da busca em setpoint e para no encerramento |

## Segurança e ownership

O comando padrão para fora do teleop, na falta de controle, falha ou entrada não finita.
O watchdog, latch de falhas, proteção de bateria e limites centrais continuam em Drive.
A assistência respeita o override do piloto. O giro SGL limpa a rampa de translação, de maneira
que o comando de memória não herde velocidade desejada do tracking ou do path anterior.
A inércia física ainda existe; por isso isso não substitui teste de parada no tapete.
