# 05 — Padrão de desenvolvimento

## Antes de criar um subsistema

Defina a tarefa mecânica, os sensores necessários, comportamento seguro, limites e unidades.
Não use motor no RobotContainer e não escreva o controle da máquina inteira dentro de um
comando. O subsistema conhece o mecanismo; o comando conhece a operação.

Exemplo de estrutura para intake (ainda não implementado):

```text
subsystems/intake/
  Intake.java              estados, setpoints, interlocks, periodic
  IntakeIO.java            contrato e inputs AutoLog
  IntakeIOReal.java        TalonFX ou hardware selecionado
  IntakeIOSim.java         modelo e sensor simulado
commands/intake/
  CollectGamepiece.java    operação com requirements
```

O construtor recebe IO. Real, SIM e replay são escolhidos no RobotContainer. Declare uma única
instância por mecanismo. Os comandos devem parar a saída em end(), mesmo quando interrompidos.
Um sensor inválido deve impedir a operação que depende dele. Não invente nomes de motores ou
limites sem o projeto eletrônico/mecânico aprovado.

## Código

- Métodos pequenos, nomeados pelo resultado. Um comando decide; helpers fazem cálculo.
- Unidades nos nomes de limites e formas de dados, como `maxTurnRadPerSec` e `captureTimestamp`.
- JavaDoc em contratos públicos, IO, algoritmos e decisões com consequência. Evite comentar
  cada atribuição: prefira explicar por que existe um teste, uma proteção ou uma transformação.
- Preserve nomes históricos de entradas NT quando dashboards usam esses nomes. Para nomes novos,
  use namespaces estáveis: Drive, Vision, SGL, Autonomo.
- Prefira records imutáveis e snapshots para matemática e dados. IO atualiza a estrutura AutoLog.
- Não misture entrada do piloto, campo, pose de verdade SIM e pose estimada. Não aplique offsets duas vezes.
- Não adicione dependência para resolver uma equação que cabe em um helper testável.
- Não mude ganho de PID, corrente, offset ou inversão em um PR de refatoração sem explicar a medição.
- Após revisar, cheque que cada comando tem os requirements corretos e para ao ser interrompido.

## Git

Trabalhe em branch de tarefa; um PR descreve a intenção, decisões, arquivos alterados,
testes executados e limitações. O roverio não deve receber automaticamente toda branch experimental.
Para aceitar base 2027: CI verde, revisão do programador responsável e validação em bancada.
Mantenha logs de testes e número de tentativas no relatório da temporada.

## Atualização de temporada

1. Instalar WPILib 2027 e versões compatíveis de vendordeps.
2. Abrir o projeto com o template adequado e fazer migração GradleRIO (não apenas trocar o ano).
3. Atualizar os arquivos de campo, navgrid, paths e configurações de robot.
4. Revisar enum de campo AprilTag, tamanho/altura/classe da gamepiece, alcance e dinâmica do intake.
5. Substituir valores de massa, inércia, raio, corrente e redução pelas medições do robô novo.
6. Regerar testes de referência e executar a matriz SIM/REAL.
7. Integrar mecanismos pela interface IO, comandos, interlocks e telemetria.
