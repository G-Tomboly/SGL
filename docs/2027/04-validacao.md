# 04 — Testes e plano de liberação

## Resultados locais da revisão MapleSim (31/12/2026)

| Evidência | Status |
| --- | --- |
| Compilação do núcleo SGL em Java, sem bibliotecas externas | passou (JDK 21, source/target 17) |
| `bash scripts/test-sgl.sh` | 60 verificações de regressão passaram |
| `bash scripts/test-maple-timing.sh` | 13 verificações do relógio SIM passaram |
| Análise sintática Java (JavacTask.parse, sem resolver dependências) | 77 arquivos passaram |
| `git diff --check` | passou |
| `./gradlew test` no snapshot de entrada | bloqueado: distribuição Gradle 8.11 não disponível, rede externa inacessível |
| Build do robô, JUnit dos demais subsistemas e simulação com GUI | dependem do CI/ambiente WPILib; não validados localmente |
| Deploy / testes em robô real | não executados; aguardam revisão e bancada |

O script de núcleo cobre frames repetidos/fora de ordem, vínculo por distância, alcance e limites
do campo, expiração, perda de câmera, prioridade da visão, giro de memória sem translação, invalidação
com frames distintos, fallback desligado, geometria e timeout; contém ainda uma trajetória
matemática simplificada. Não é ensaio em MapleSim nem medição de tempo real.

## Rodar na máquina da equipe

```bash
git switch season-2027
bash scripts/test-sgl.sh
bash scripts/test-maple-timing.sh
./gradlew clean test build
./gradlew simulateJava
```

No Windows, use `gradlew.bat`. O resultado JUnit fica em `build/reports/tests/test/index.html`.
O CI executa o script puro e o build Gradle em jobs independentes para expor falhas de dependências
sem esconder falhas no algoritmo.

## Ensaios SIM de aceitação

| Ensaio | Procedimento | Deve acontecer |
| --- | --- | --- |
| Manual | habilitar teleop com PS5; conferir eixos 0/1/3 | movimento correto, retorno seguro ao neutro, stop ao desconectar |
| Lento | Cruz, movimento em diagonal e giro | teto linear e angular em vigor |
| Heading | R3, transladar e comandar giro | preserva heading enquanto permitido; piloto tem prioridade |
| SGL direto | peça dentro do FOV, R1 | ALIGN/APPROACH, sem salto de lado ou movimento lateral indevido |
| SGL memória | peça observada, girar fora do FOV, R1 | só giro enquanto não há nova detecção; câmera volta a comandar |
| SGL peça removida | após alinhar com a memória, confirmar frames vazios | ID apagado, giro horário máximo 2 s, zero translação; detecção interrompe giro |
| CorrectPath | AutoSquare, quatro segmentos com mesmo Named Command | cada término usa a pose própria; não repete meta antiga; espelha corretamente na aliança vermelha |
| CorrectPath sem meta | chamar antes de qualquer path ou após interrupção/espera > 1 s | não solicita movimento |
| Câmera apenas | chooser SGL Camera only | não gira por memória |
| Peça retirada | chooser SGL Piece removed | Fuel físico removido; invalida memória, gira no sentido horário até nova detecção ou timeout |
| Reset | reposicionar no começo de auto | mapa antigo é limpo |
| Interrupção | desabilitar, soltar R1 ou mover stick | comando termina, setpoint zerado imediatamente |
| AutoSquare | executar auto de treino | revisar erro final, heading, tempo dos corretores, logs de limitação |

A cena de treino tem seis Fuel físicos; o exercício SGL usa apenas duas peças. Contato pode
deslocar as peças, mas encostar não significa coletar. O teste headless
`MapleSimulationSmokeTest` exercita translação, giro, odometria, reset e detecção de Fuel.
Verifique sua execução no CI antes de declarar a física validada. Os cenários do chooser
também devem ser testados na GUI com logs reais de simulação. Arquive logs para comparar tempo, distância,
taxa de reconfirmação, tentativas que terminam por timeout e falsos alvos; repita com peça movida.

## Sequência de bancada REAL

- [ ] WPILib/VendorDeps compatíveis e CI verde.
- [ ] Verificar CAN IDs, firmware, bus, invert, offsets, raio carregado e posição dos módulos.
- [ ] Rodas suspensas, área isolada, botão disable acessível ao operador. Comando lento primeiro.
- [ ] Conferir que cada módulo gira na direção esperada, yaw CCW positivo e eixos PS5 corretos.
- [ ] Testar desconexão do controle, gyro e módulo; confirmar latch, stop e rearme por Create.
- [ ] Testar brownout/derating sob carga com logs e limites de corrente.
- [ ] Medir distância com trena e erro de pose, repetir após giro de 360°.
- [ ] Validar AprilTag a distâncias conhecidas; testar relocalização com robô parado.
- [ ] Medir transformação da câmera de gamepiece, verificar pipeline/classe e faixa angular.
- [ ] Registrar erro de distância para 0,6, 1, 2, 3 e 5 m, dos dois lados do FOV.
- [ ] Só então habilitar REAL_CALIBRATED; aproximar em baixa velocidade, verificar parada.
- [ ] Se houver detector dedicado, verificar coleta passiva de frames durante path.
- [ ] Caracterizar ganhos com SysId e logs; manter FF extra desativado até obter evidência.
- [ ] Rodar paths sem obstáculos, depois estratégia com coleta e fallback.
- [ ] Bloquear tuning e SysId no firmware de competição.
- [ ] Homologar com técnico e revisar mudanças de 2027 antes de publicar a base em main.

## Critérios iniciais, revisar após dados

- 0 comandos de translação baseados exclusivamente em memória.
- 0 comandos de aquisição com frame mais antigo que 0,20 s.
- Nenhum ID confirmado por repetição do mesmo timestamp.
- Encerramento de aquisição autônoma em até 3 s, salvo atraso do próprio scheduler.
- Pose final e velocidade de parada dentro das tolerâncias definidas no controlador,
  com distância real verificada separadamente.
- Relatar mediana, pior caso, número de tentativas e condições; não declarar 100% de
  sucesso com apenas um teste.
