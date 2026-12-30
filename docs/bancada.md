# Ficha da bancada

A base que usei foi a [mainCodeWithSimulation da Sharks](https://github.com/sharks9199/Swerve-MK4i/tree/c1da5c401e84b5696d14db17f907ef9e798d6e6e). Mantive os quatro módulos com DCMotorSim, a odometria, o controle de velocidade, o PathPlanner e o AdvantageKit. O ponto de entrada bloqueia execução no roboRIO.

## Configuração da simulação

| Item | Configuração |
|---|---|
| Ambiente | WPILib 2026, GradleRIO 2026.2.1, Java 17 |
| Simulação gráfica | WPILib: Simulate Robot Code, com Sim GUI |
| Linux | `bash gradlew simulateJava` |
| Windows | `.\gradlew.bat simulateJava` |
| Controle | DualSense por USB, System Joysticks → Robot Joysticks 0 |
| Driver Station | DS Attached, aliança azul, Teleoperated pra pilotar |
| Autônomo | Seleção em SGL/Autonomo com o robô desabilitado, seguida de Autonomous |
| Painel | Elastic ou Glass em localhost, SmartDashboard/SGL/Campo como Field2d |
| Trajetória | SmartDashboard/Arena |
| Logs | AdvantageScope, NT4 em localhost ou arquivos .wpilog em logs |

A aliança azul é a referência porque as peças do cenário têm coordenadas fixas. O campo SGL/GiroInicialGraus começa em +115. Aceita os dois sentidos, de 45° a 150° em módulo. O valor é lido quando o cenário reinicia.

## Controle

| Ação | DualSense nativo | Mapeamento Xbox |
|---|---|---|
| Analógico esquerdo e giro no direito | eixos 0, 1 e 2 | eixos 0, 1 e 4 |
| R1 segurado busca com memória | 6 | 6 |
| L1 segurado busca só com câmera | 5 | 5 |
| Triângulo reinicia o cenário | 4 | 4 |
| Círculo retira a primeira bola | 3 | 2 |
| Cruz alterna velocidade | 2 | 1 |

Deixei SGL/MapeamentoXbox pra quando o driver apresentar o controle como Xbox. A translação é relativa ao campo. Soltar o botão de busca devolve o controle ao piloto. A validação automática usou eixos virtuais. Os números dos botões ainda precisam ser conferidos no DualSense físico.

## O que aparece no painel

- **SGL/Campo** mostra Visiveis, Memoria, Alvo e Gabarito. SGL/MostrarGabarito controla só a visualização das posições verdadeiras.
- **SGL/Mapa** repete seis valores por peça, na ordem ID, x, y, confiança, idade em segundos e visibilidade em 0 ou 1.
- **SGL/Estado**, **SGL/AlvoID** e **SGL/TempoBusca_s** acompanham a busca. O tempo exclui preparação e caminhos anteriores.
- **SGL** é o comando nomeado no PathPlanner. TrackGamepiece continua registrado por compatibilidade com o TrackingFuel.

## Como registrei os resultados

O [teste de integração](../src/test/java/frc/robot/SglSimulationTest.java) usa a HAL, os módulos simulados e o scheduler. A cada ciclo, o relógio da simulação avança 20 ms. Cada rotina tem uma janela de 15 s. O critério de chegada é distância estimada de até 55 cm e erro angular menor que 0,14 rad. O teste também verifica a pose final perto da peça, com tolerância de 65 cm. A simulação não modela colisões, obstáculos, coleta, atraso de imagem nem derrapagem completa.

A suíte completa corresponde a `bash gradlew test`. A exportação dos 19 ensaios e do replay usa Python 3 na raiz do projeto. Este é o comando equivalente em Linux com Gradle.

```bash
SGL_REPLAY=1 bash gradlew test --tests frc.robot.SglSimulationTest --rerun-tasks --console=plain > ensaio.log && python3 docs/exportar.py < ensaio.log
```

O [replay](SGL.html) é um HTML independente que funciona localmente no navegador depois do download. O GitHub exibe o código na página do arquivo. As cinco gravações vêm do ensaio de +115°, com uma amostra a cada 100 ms e coordenadas arredondadas. A gravação termina no primeiro estado final ou ao atingir 15 s. O gabarito usa a disposição fixa definida em [Scene.java](../src/main/java/frc/robot/sharks/sgl/Scene.java).

O modo Pilotar livremente é uma demonstração cinemática simplificada com WASD, Q/E e espaço ou analógicos e R1. Ele usa posição ideal, IDs fixos e seleção por proximidade. Os números da pesquisa vêm exclusivamente dos testes Java.
