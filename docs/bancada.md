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

Troquei o Joystick genérico pelo `CommandPS5Controller`. Já tava ficando chato ter que lembrar qual número era o R1 kkk. Agora dá pra ler `pad.R1()` e saber qual botão inicia a busca. A porta continua sendo a 0.

| Ação | DualSense | Modo Xbox |
|---|---|---|
| Translação relativa ao campo | Analógico esquerdo | Analógico esquerdo |
| Giro | Analógico direito | Analógico direito |
| Busca com memória | Segurar R1 | Segurar RB |
| Busca só com câmera | Segurar L1 | Segurar LB |
| Reiniciar cenário | Triângulo | Y |
| Retirar a primeira bola | Círculo | B |
| Alternar velocidade | Cruz | A |

Deixei `SGL/MapeamentoXbox` desligado por padrão. Se o driver apresentar o controle como Xbox, essa opção ativa o `CommandXboxController`. Quando os dois botões de busca estão pressionados, a memória tem prioridade. Soltar os dois devolve o controle ao piloto.

No teste com `PS5ControllerSim`, conferi avanço, giro, reinício do cenário, troca de velocidade e retirada da bola. Também testei soltar R1 no meio da busca e desconectar durante a varredura com L1. Nos dois casos o estado passou pra Cancelado. Ainda falta conferir o mapeamento com o DualSense físico.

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

Voltei no [commit do PS5](https://github.com/sharks9199/Swerve-MK4i/commit/53f387e617d00db1a697a0a50ca46478c0c5d50f) pra conferir os analógicos. A ordem já era a mesma. O que tinha ficado de fora no SGL era a curva cúbica da translação, o giro quadrático e a referência do piloto por aliança. Mantive o SnapController e os limites atuais da base.

Na porta 0, com o perfil nativo, frente usa −Axis[1], esquerda −Axis[0] e giro anti-horário −Axis[2]. Se o analógico direito mexer no Axis[4] com Map gamepad ativo, o perfil correspondente é SGL/MapeamentoXbox ligado. A numeração depende do driver.
