# 02 — Sharks Gamepiece Localization

A função que queremos no auto é recuperar uma oportunidade de coleta quando a câmera deixou de
enxergar a peça. Guardar a posição não torna a peça estática. O mapa é um backup, e não uma rota
de navegação correta por definição.

## Medição

Cada frame recebe um timestamp de captura em segundos de FPGA. Em REAL usamos a publicação
atômica `t2d` e subtraímos as latências da câmera. A lista de detecções é usada apenas quando
seu timestamp é próximo do frame primário. O formato de entrada do IO é:

```text
captureTimestamp = 5.120
detections = [bearing_rad, range_m, area_percent, ...]
```

Um pacote fresco sem detecções (câmera funcionando) é diferente de uma câmera desconectada.
Um pacote repetido não conta como nova confirmação. `range=NaN` significa que existe direção
útil para alinhamento, mas nenhuma distância confiável.

### Projeção por raio

Da direção angular da câmera calculamos um raio no referencial óptico. Giramos esse raio pela
inclinação medida e intersectamos o plano horizontal que passa pelo centro da gamepiece.
Com componente vertical `z < 0`, a escala é `(alturaCamera - alturaCentroPeca) / (-z)`.
Em seguida usamos a posição e yaw do suporte para transportar a leitura ao campo no instante
da captura, não no instante em que o loop recebeu o pacote.

Se a câmera não tiver calibração, o raio estiver acima do horizonte, a interseção for não finita,
o alcance superar 5 m ou o ponto estiver fora do campo, não criamos uma hipótese.

### Associação

A cada frame, buscamos a hipótese mais próxima dentro de 0,35 m, evitando mais de uma atualização
por hipótese no mesmo frame. Assim, a mesma peça observada várias vezes conserva seu ID.
Atualizamos a coordenada com a média móvel:

`p_filtrada = 0,65 * p_anterior + 0,35 * p_nova`

O raio de associação deve ser medido com peças reais (duas peças muito próximas podem se misturar).
A memória é limitada a 64 hipóteses, e cada uma expira após 15 s sem observação.

### Confiança

`C = min(1, hits / 3) * max(0, 1 - idade / 15)`

Exemplo para uma hipótese vista em 3 frames diferentes:

| Idade | Confiança |
| --- | --- |
| 0 s | 1,00 |
| 3 s | 0,80 |
| 7,5 s | 0,50 |
| 15 s | 0,00 (removida) |

Uma única observação vale no máximo 0,33; são necessários dois frames e confiança >= 0,35 para
usar memória. Esse índice não é uma probabilidade calibrada da peça estar lá. É uma heurística
para ordenar hipóteses e reduzir o risco de gastar tempo com observações antigas.

A escolha minimiza `distância + 0,35 * abs(ângulo) + 1,5 * (1 - C)`.
A distância está em metros; os pesos convertem os demais termos em custos comparáveis.
Aumentar o peso angular favorece peças mais fáceis de girar; aumentar o peso de confiança favorece
hipóteses recentes. As constantes são configuráveis em SglConfig.

## Máquina de estados

```mermaid
flowchart TD
    Start[TrackGamepiece] --> Fresh{Frame novo e recente?}
    Fresh -- Não --> Stop[WAIT_FRAME / CAMERA_LOST: zero]
    Fresh -- Sim --> Live{Existe alvo visível?}
    Live -- Sim --> Align[ALIGN ou APPROACH]
    Align --> Done{Alinhado e distância suficiente?}
    Done -- Sim --> End[AT_TARGET]
    Done -- Não --> Fresh
    Live -- Não --> Memory{Memória habilitada e hipótese confiável?}
    Memory -- Não --> No[NO_TARGET: zero]
    Memory -- Sim --> Turn[TURN_TO_MEMORY: giro, vx=vy=0]
    Turn --> Fresh
    Turn --> Confirm[CONFIRM: esperar frames pós-alinhamento]
    Confirm -->|Alvo visível| Align
    Confirm -->|Ausência confirmada| Scan[SCAN_CLOCKWISE: descartar ID, girar no sentido horário]
    Scan -->|Alvo visível| Align
    Scan -->|Tempo esgotado| Exhausted[SCAN_EXHAUSTED: zero]
```

- Visão válida tem prioridade, mesmo quando o alvo observado não é o inicialmente memorizado.
- A política de agrupamento original é mantida: maior quantidade em um lado, maior área nesse
  grupo, histerese de 5 graus e desempate de área de 20%. Não é um algoritmo de trajetória.
- Sem alcance métrico, apenas alinhamos. Com alcance, limitamos a aproximação a 1,2 m/s e
  reduzimos em função da distância e do erro angular. Paramos aproximadamente a 0,55 m
  do centro da câmera, com margem de 0,08 m. Isso não significa que o intake coletou a peça.
- Sem visão, uma hipótese pode orientar um giro de até 1,4 s a no máximo 2 rad/s.
- Exigimos frames vazios diferentes, posteriores ao alinhamento, antes de invalidar o alvo.
  Uma câmera travada nunca confirma que a peça foi removida.
- Após confirmar a ausência, apagamos a hipótese e iniciamos uma varredura horária no lugar
  (omega negativo, até 2 rad/s, por no máximo 2 s). Uma detecção recente interrompe o giro
  imediatamente e retoma o tracking; sem câmera recente, a velocidade volta a zero. A varredura
  não começa se nenhuma hipótese foi escolhida, nem se o robô apenas não conseguiu alinhar.
  Não reiniciamos o temporizador da varredura em cada frame vazio.
- O comando autônomo total tem orçamento de 3 s. O teleop segue somente enquanto o R1 estiver
  pressionado e sticks neutros. Após esgotar a varredura, não insistimos até nova observação ou novo acionamento.
  Se o piloto movimentar o stick, a assistência é cancelada; ao voltar ao neutro com R1 ainda
  pressionado, o trigger pode iniciar nova tentativa.
- A posição real pode mudar, um obstáculo pode impedir a coleta e a origem pode sofrer correção.
  Nesses casos abandonamos a hipótese ou paramos. Não transladamos sem visão; a única busca sem alvo visível é o giro local limitado após ausência confirmada.

## Uma câmera ou duas?

O robô atual usa uma Limelight para AprilTags (pipeline 0) e gamepieces (pipeline 1).
Com essa configuração compartilhada, o SGL só recebe peças enquanto a pipeline de detector
está ativa. O AprilTag é restabelecido no encerramento do tracking.

**Para memorizar peças durante toda a execução de um path**, precisamos de um detector dedicado
(`limelight-gamepiece` por padrão) ou outra fonte simultânea implementando GamepieceIO.
Só depois da calibração, defina `USE_DEDICATED_CAMERA=true` e `REAL_CALIBRATED=true`.
A segunda câmera fica no detector e a primeira continua com AprilTags. Não existe uma segunda
câmera fictícia em REAL. Em SIM, as duas fontes são independentes, mas observam a mesma arena MapleSim.

O suporte do detector, posição e altura são diferentes do suporte de AprilTag: os valores em
`SglConfig.REAL_CAMERA` são candidatos, não medições da equipe. Não habilite translação REAL
até medir X, Y, yaw, altura, inclinação e centro da peça. Enquanto isso, o detector alinha por tx.

## PathPlanner e Choreo

Registre os comandos antes do chooser. Já ficam registrados `TrackGamepiece`, `SGL`,
`TrackGamepieceCameraOnly` e um único corretor `CorrectPath`. Use, por exemplo:

```text
Path A (coleta passiva, velocidade final zero)
→ CorrectPath (opcional, imediatamente após Path A)
→ TrackGamepiece (sequencial, possui Drive; máximo 3 s)
→ Path B (recomeça da posição atual conforme estratégia)
```

O `CorrectPath` consome a meta planejada do último path concluído normalmente, com
velocidade final zero. A referência vem do path efetivamente carregado e da transformação da
aliança. A confirmação de término usa a saída zero normal de FollowPathCommand 2026.1.2 e
uma última amostra próxima da meta. O corretor deve ser o próximo bloco sequencial (janela de
1 s); sem meta válida, com path cancelado, pose redefinida ou meta já consumida, não move.
Choreo importado pelo PathPlanner usa o mesmo contrato, ainda sujeito a ensaio de integração.
Não coloque como evento paralelo ao seguidor de path. Para Choreo, use as trajetórias exportadas
compatíveis com a versão de PathPlanner/WPILib e a mesma estratégia sequencial. Não há biblioteca
Choreo nativa nem trajetórias 2027 neste projeto.

## Simulação MapleSim

O detector lê as posições dos Fuel físicos no chão da arena, não pontos fixos duplicados.
Ele gera somente observações angulares, alcance e área, com ruído e latência. A câmera de
AprilTags usa a mesma pose física, sem consultar a estimativa. Após remover o Fuel real da
arena, a hipótese permanece no SGL até expirar ou até o algoritmo confirmar ausência.
O cenário A/B prepara duas peças: uma à frente e outra fora do campo de visão inicial,
para testar a varredura horária. O intake ainda não possui simulação de coleta.

## Observabilidade

No AdvantageScope 2D, selecione `SGL/2D/Robot`, `Visiveis` (verde), `Memoria` (laranja),
`MemoryHigh`, `MemoryLow`, `CameraFOV`, `RobotTrail`, `Alvo` (vermelho) e `TargetBearing`.
Os marcadores não representam uma rota. No SmartDashboard/Elastic:
`SGL/Campo`, `SGL/Visiveis`, `SGL/Memoria`, `SGL/TempoBusca_s`, `SGL/AlvoID`,
`SGL/Estado`, `SGL/CameraFresh`, `SGL/Calibrated` e `SGL/Mapa`.
A tabela do mapa contém blocos de seis números: ID, X, Y, confiança, idade e visibilidade.
