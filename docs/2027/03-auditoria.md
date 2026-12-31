# 03 — Auditoria técnica da base

## Código auditado em 30/12/2026

- Swerve-MK4i, branch mainCodeWithSimulation, commit `c1da5c401e84b5696d14db17f907ef9e798d6e6e`.
- SGL, branch main: arquitetura de bancada Localizer/Search/Scene/FieldOverlay e seus testes.
  O projeto experimental continua independente e serve como referência de comparação.

## Decisões e defeitos encontrados

| Prioridade | Antes | Agora |
| --- | --- | --- |
| Alta | TrackGamepiece deslocava pelo -Y, embora a nova frente seja a da câmera. | Velocidade projetada de acordo com o yaw do detector; +X no cenário frontal. |
| Alta | VisionIOSim não fornecia nenhuma peça; R1 desabilitado no SIM. | Detector SIM independente com ruído, atraso, cena e R1 comum a REAL/SIM. |
| Alta | SGL de bancada girava às cegas quando não havia memória. | Sem câmera fresca, saída zero; busca por memória e varredura horária limitada somente após ausência confirmada. |
| Alta | Memória armazenava posição sem mecanismo explícito de revisão da origem. | Revisão de pose limpa mapa; amostra pose no instante da captura. |
| Alta | Configuração do Pigeon aplicava yaw por hardware e também por software. | Software desativado por padrão, sem dupla correção. Offsets individuais preservados. |
| Alta | Feedforward extra vinha de constante apesar de tuning indicar outro valor. | Snapshot de tuning aplicado ao cálculo; default desativado até caracterização. |
| Alta | Ganhos/tuning podiam mudar pela rede em competição. | Tuning ativo no SIM, bloqueado no REAL até autorização explícita no código. |
| Média | PID de tracking usava graus com KP 1, KD 0,45 e saturava cedo. | Controle angular simples em radianos, KP 3,5, limitado a 2 rad/s. |
| Média | Correção final exigia 1 mm, 0,01 m/s e 25 ciclos consecutivos. | 25 mm, 0,05 m/s e 10 ciclos (200 ms); validar precisão com coleta/shooter. |
| Alta | Arena avançava sem chassis vinculado; o período era passado como 5 ms e dividido novamente pelo MapleSim. | Um chassis físico, 40 subpassos físicos de 0,5 ms e quatro amostras de odometria de 5 ms por loop de 20 ms, gyro sincronizado e Fuel da própria arena. |
| Média | RESET por visão deslocava a verdade SIM junto da estimativa. | Reset do estimador separado do reset explícito de cenário/path. |
| Média | Raw detections antigas podiam permanecer válidas. | Idade e sincronismo de publicação limitados; validação independente para SGL. |
| Média | RobotContainer acumulava bindings, escolha de auto e lógica de câmera. | DriverControls, AutonomousManager, TrackGamepiece e GamepieceLocalization separados. |

## Valores preservados e recomendações de bancada

Não mudamos números de PID de drive/steer, IDs CAN, offsets de CANcoder ou ganhos de heading
por tentativa e erro. Sem logs e robot físico, não temos evidência para afirmar um ganho ótimo.

| Parâmetro | Valor candidato | Avaliação |
| --- | ---: | --- |
| Massa | 20,4 kg | medida anterior com bateria e bumpers; pesar robô 2027 completo |
| Distância entre rodas | 0,5334 m | 21 polegadas; conferir centros e simetria dos módulos |
| Raio roda | 0,0482 m | medida carregada informada anteriormente; anterior 0,0508 (nominal). Atualizado no Java e PathPlanner; validar com percurso medido |
| Redução drive | 6,75:1 | MK4i L2; conferir engrenagens instaladas |
| Redução steer | 150/7:1 | manter até conferir módulo e encoder reais |
| Momento de inércia | 2,491 kg·m² | plausível para massa distribuída em retângulo externo ~0,86 m; não é valor caracterizado |
| v rápida/lenta | 4,20 / 2,10 m/s | preservar perfil conhecido do piloto; 4,20 é limite estimado, não medido |
| a rápida/lenta | 5,30 / 2,65 m/s² | valores de projeto abaixo de mu*g (~10,8 m/s²), mas bateria, torque, atrito e centro de massa limitam |
| omega rápida/lenta | 600 / 240°/s | para módulo a ~0,377 m do centro, 600°/s exige ~3,95 m/s por roda sem translação; desaturação essencial |
| alpha teleop/auto | 360°/s² | manter; conferir overshoot, corrente e resposta |
| Auto v/a | 3,0 m/s / 4,0 m/s² | mais conservador que teleop rápido; validar paths com constraints locais |
| Drive PID + FF | kP=.20 kD=.08 kS=.24 kV=.81 | unidades Phoenix de roda/s; a 4,2 m/s, kS+kV*v_roda ≈11,5 V; headroom pequeno |
| Steer PID + FF | kP=25 kD=2,5 kV=.12 | verificar overshoot e temperatura; não misturar rad/s de SIM com rot/s de Phoenix |
| Heading | kP=30 kD=10 | agressivo em radianos; validar com step response, saturação e ruído; preservar até medir |
| Stator drive/steer | 60 / 40 A | limites de corrente do motor, distintos da entrada |
| Supply drive/steer | 35 / 20 A | validar queda de tensão em aceleração e giro |
| Atrito roda | 1,1 | hipótese, não medição; testar aceleração e slip |
| Drive FF extra | desligado por padrão | kA=.001 era praticamente nulo. Caracterizar antes de ativar; kS/kV internos permanecem |
| Coupling | habilitado como antes | checar sinal/magnitude com roda suspensa; não trocar sem evidência |
| Brownout / derating / stop | 6,3 / 10 / 7 V | preservar proteção, checar capacidade de fonte e logs |
| Proteção inclinação | desabilitada | avaliar somente após conhecer centro de massa, mecanismos e dinâmica 2027 |

O raio de roda afeta odometria, velocidade estimada, feedforward de força e trajetória. Usar
0,0508 quando o raio carregado é 0,0482 cria aproximadamente 5,4% de erro na distância estimada.
Por isso preferimos a medição anterior, mas a equipe precisa confirmar novamente.

O offset Limelight em OffsetsConstants (posição x=0,66 m, altura=0,15 m, pitch=30°)
não coincide com os arquivos de pipeline legados (altura ~0,537 m). A câmera nova também pode
ter sido reposicionada. Não alteramos o estimador de AprilTags por suposição. Medir fisicamente
e copiar a mesma transformação para configuração da câmera e sim. A geometria REAL do SGL fica
bloqueada até esse procedimento.

## Limitações que permanecem

- O arquivo de campo e a versão das dependências são de 2026, incluindo o navgrid e autos de treino.
- Intake e demais mecanismos reais não existem: são pontos de extensão, sem IO de motor implementado.
- MapleSim simula contato 2D, atrito, impacto e carga; o modelo não inclui inclinação, coleta por intake ou oclusão de câmera. Os bumpers e a inércia de direção de SIM são estimativas.
- A associação por distância pode confundir peças em aglomerações; não é rastreamento multi-objeto
  com covariância/identidade observada. Ocultação e confiança do detector exigem dados da temporada.
- O replay SGL está estruturado por inputs logados, mas precisa de ensaio com arquivo real.
- Revisão completa de CAN, calibração AprilTag e presets de mecanismos depende da montagem.
