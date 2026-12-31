# Sharks 9199 — Base de programação 2027

Framework Java da equipe para o Swerve MK4i. A ideia desta base é simples: escrever um subsistema
uma vez, trocar a implementação de IO conforme o modo de execução e reaproveitar os mesmos
comandos em simulação e no robô.

Partimos do Swerve da equipe e da bancada independente [Sharks Gamepiece Localization](https://github.com/G-Tomboly/SGL).
O SGL complementa o tracking existente: mantém uma hipótese sobre onde vimos uma peça,
mas a câmera continua sendo a fonte de verdade para aproximar o robô.

> **Pré-temporada:** este projeto ainda usa WPILib, Phoenix 6, PathPlanner e o campo de 2026.
> A branch é uma candidata a base para 2027, não um firmware homologado. Não faça deploy
> no robô novo antes de completar o procedimento de bancada.

## Começando

1. Instale WPILib 2026 (Java 17) e abra esta pasta com o VS Code do WPILib.
2. Conecte o DualSense à Driver Station ou ao simulador. Porta **0**, eixos **0, 1, 3**.
3. Linux/macOS: `./gradlew test build`; Windows: `gradlew.bat test build`.
4. Para simular: `./gradlew simulateJava`. Arraste o controle para o slot 0 da GUI.
5. Escolha um autônomo no dashboard ou use Teleop com o joystick.
6. Para testar o algoritmo de memória sem dependências da FRC: `bash scripts/test-sgl.sh`.

| Controle | Ação |
| --- | --- |
| Stick esquerdo | Translação field-relative |
| Stick direito X | Rotação manual |
| Cruz | Alternar modo lento/rápido |
| Options, sticks neutros | Redefinir a frente do piloto (não reseta pose) |
| R3 | Ativar/desativar heading hold |
| R1, sticks soltos | TrackGamepiece + fallback SGL; soltar ou mover stick cancela |
| Triângulo, sticks neutros | X-lock |
| L3, sticks neutros | Alinhar com AprilTag (até 3 s) |
| L1 | Solicitar relocalização (REAL, dentro da janela permitida) |
| Create, sticks neutros | Rearmar segurança após recuperar as condições |
| Círculo / Touchpad | Remover uma peça / resetar a cena SGL (SIM) |
| D-pad, L2/R2, Quadrado/PS | Presets e comandos de visualização de mecanismos (SIM) |

## Organização

```text
frc.robot/
  Main.java                 Entry point do WPILib
  Robot.java                Lifecycle e AdvantageKit
  TunablePID*.java          Ganhos e leitura da rede
  generated/                Adaptadores Phoenix existentes
  sharks/
    Constants.java          Parâmetros do chassis, visão e segurança
    OffsetsConstants.java   Offsets físicos medidos
    RobotContainer.java     Composição e bindings
    controls/               Contrato de entrada PS5
    autonomous/             Catálogo de comandos e seleção de autos
    commands/swerve/        Movimento manual, correção de pose e tracking
    sgl/                    Geometria, memória, busca, IO e telemetria 2D
    subsystems/
      swerve/               Drive, odometria, controle, módulos e gyro
      vision/               AprilTag, MegaTag e política de fusão
      intake/               Espaço reservado (não implementado)
    simulation/             Mundo MapleSim, relógio de odometria e visualização de mecanismos
    util/                   Utilitários de hardware
```

## Documentação

- [Arquitetura e fluxo de execução](docs/2027/01-arquitetura.md)
- [SGL: algoritmo, câmera e autônomo](docs/2027/02-sgl.md)
- [Revisão crítica de constantes e decisões](docs/2027/03-auditoria.md)
- [Bancada, testes e critérios de aceitação](docs/2027/04-validacao.md)
- [Convenções de desenvolvimento e extensão](docs/2027/05-desenvolvimento.md)
- [MapleSim: física, controles, cenas e testes](docs/2027/06-maplesim.md)
- [AdvantageScope: painel 2D, círculos das Fuel e pasta Inserir](docs/2027/07-advantagescope.md)

Documentos anteriores, calibrações, arquivos de PathPlanner, pipelines e modelos de visualização
continuam disponíveis. Não confunda simulação de movimento com validação física do robô.

## Status desta revisão

- Núcleo SGL: geometria, associação, confiança, expiração e aquisição testáveis sem HAL.
- SIM: chassis e Fuel físicos no MapleSim, odometria sincronizada, câmeras 2D com latência. Consulte os testes e limitações no guia de simulação.
- Build do robô: depende de GradleRIO e das bibliotecas oficiais. Verifique o CI.
- REAL: configuração de câmera e caracterização do chassis precisam de validação em bancada.
- 2027: trocar campo, peças, geometria, vendordeps e estratégias quando os requisitos forem liberados.
