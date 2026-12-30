# SGL · Sharks Gamepiece Localization

Laboratório de simulação da Sharks 9199. O Swerve MK4i procura peças já vistas mesmo quando estão fora da câmera. A memória orienta o giro. Uma nova detecção libera a aproximação. Não há coleta física, intake ou elevador.

Base: [sharks9199/Swerve-MK4i, revisão c1da5c4](https://github.com/sharks9199/Swerve-MK4i/tree/c1da5c401e84b5696d14db17f907ef9e798d6e6e). Mantidos os módulos DCMotorSim, odometria, ganhos, PathPlanner e AdvantageKit da equipe. O ponto de entrada recusa execução no roboRIO.

## Rodar no computador

1. Abra a raiz do projeto no VS Code da WPILib 2026 com Java 17. Conecte o DualSense por USB. A primeira execução precisa baixar dependências.
2. Execute **WPILib: Simulate Robot Code** com **Sim GUI** ou use `bash gradlew simulateJava` no Linux e `.\gradlew.bat simulateJava` no Windows.
3. Em **System Joysticks**, arraste o controle para **Robot Joysticks 0**. Verifique os eixos antes de habilitar. No simulador use aliança azul e DS Attached. Se usar a Driver Station externa, configure a porta nela.
4. Abra o painel NetworkTables em localhost no Elastic ou Glass. Em SmartDashboard, use **SGL/Campo** como Field2d e **SGL/Autonomo** como SendableChooser. O campo **Arena** da Sharks mostra o trajeto do PathPlanner. Em AdvantageScope conecte a localhost ou abra o arquivo .wpilog de logs.
5. Em **Teleoperated**, use o analógico esquerdo para translação relativa ao campo e o direito para girar. Para reproduzir testes sem controle físico, selecione a rotina enquanto desabilitado e mude para **Autonomous**. Desabilite antes de trocar de rotina.

| Ação | DualSense nativo | Mapeamento Xbox |
|---|---|---|
| Translação e giro | eixos 0, 1 e 2 | eixos 0, 1 e 4 |
| Segurar R1 para SGL | 6 | 6 |
| Segurar L1 para varredura | 5 | 5 |
| Triângulo reinicia cenário | 4 | 4 |
| Círculo retira a primeira peça | 3 | 2 |
| Cruz alterna velocidade | 2 | 1 |

Ative **SGL/MapeamentoXbox** se o controle estiver normalizado como Xbox. Os índices podem mudar de acordo com o driver. Ao soltar R1 ou L1 o comando é cancelado e o piloto retoma o controle. Para testar a ausência, retire a peça antes de segurar R1.

## Demonstração de 1 minuto

Comece em (2,4) olhando para a peça (5,4). Mostre a peça em Visiveis. Gire cerca de 120° para a esquerda e observe a mudança para Memoria. Segure R1. Mostre Estado, AlvoID e TempoBusca_s. O robô gira, volta a ver a peça e aproxima-se. Repita retirando a peça enquanto estiver fora da visão. Mostre que o robô não avança para uma posição antiga.

Os três ensaios SGL automatizam a observação inicial, o giro e a busca. **TrackingFuel** executa GoForward e chama o SGL. **AutoSquare** percorre os quatro lados com correção final. Para um novo auto, use o comando nomeado **SGL** após um trajeto no PathPlanner. As peças são fixas no campo azul. TrackingFuel também aceita o nome legado TrackGamepiece.

## Evidência de simulação

Execute `bash gradlew test --tests frc.robot.SglSimulationTest --rerun-tasks` para repetir o ensaio ou `bash gradlew test` para a suíte. No Windows substitua bash gradlew por .\gradlew.bat. [Registro de uma execução](docs/ensaio.csv) com HAL, passo de 20 ms e módulos simulados. O teste chama o scheduler diretamente e usa o relógio FPGA simulado. O tempo começa após o giro inicial e termina ao atender o critério de aproximação ou rejeição.

| Ensaio | Tempo de busca | Resultado |
|---|---:|---|
| Memória | 3,04 s | Aproximou |
| Só câmera | 3,70 s | Aproximou |
| Peça retirada | 1,62 s | Rejeitou sem avançar |

Neste arranjo foram 0,66 s a menos (17,8%). As duas buscas têm teto de 3 rad/s. A referência só escolhe alvos visíveis e varre em sentido anti-horário. O giro inicial favorece o retorno pelo sentido oposto. Uma varredura no outro sentido pode ganhar. É um caso determinístico com ruído de semente fixa, sem validação de vantagem média em campo. Antes de propor uso no robô, varie ângulos, posição das peças, iluminação, perdas de quadro e erro de pose. Compare tempo, distância física final e falhas em tentativas pareadas. Chegar significa estar a até 55 cm estimados do centro da peça e alinhado em até 0,14 rad. O teste confere também a pose final com tolerância de 65 cm.

## Implementação

- [Scene](src/main/java/frc/robot/sharks/sgl/Scene.java) produz distância e ângulo relativos com ruído a aproximadamente 10 Hz, abertura de 70° e alcance de 5 m. A pose de referência integra velocidades dos módulos. Não há obstáculos, oclusão, colisão, atraso de imagem ou modelo completo de derrapagem.
- [Localizer](src/main/java/frc/robot/sharks/sgl/Localizer.java) projeta cada leitura pela odometria, associa por vizinho mais próximo até 35 cm, suaviza a posição e exige dois quadros. A confiança é uma heurística que cresce até três observações e decai linearmente. Expira aos 15 s. Peças muito próximas podem trocar de ID.
- [Search](src/main/java/frc/robot/sharks/sgl/Search.java) fixa um ID por distância, giro e confiança. Só translada com quadro posterior ao acionamento e idade de até 160 ms. Se alinhado e sem confirmação por mais de 650 ms dentro do alcance, descarta a pista. Limite total de 9 s. Fora do alcance, o piloto precisa se aproximar manualmente.
- [RobotContainer](src/main/java/frc/robot/sharks/RobotContainer.java) conecta o controle, autônomos e telemetria. SGL/Mapa agrupa ID, x, y, confiança, idade em segundos e visibilidade 0/1. SGL/MostrarGabarito oculta ou mostra as posições verdadeiras apenas no painel. Desative para destacar a memória.
