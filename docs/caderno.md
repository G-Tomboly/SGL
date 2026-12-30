# Caderno de testes | 30/12/2026

## O que vale a pena guardar?

Se eu guardar que uma bola apareceu 15° pra direita e virar o robô, esses 15° já não servem pra muita coisa. Preferi guardar as coordenadas na arena. Por exemplo, no começo do teste o robô está em (2, 4), apontado pro eixo X positivo. A câmera vê a bola 3 m à frente. A conta coloca a bola em (5, 4). Se eu só girar o robô, a posição da bola continua a mesma.

A câmera simulada mede distância e ângulo com um pouco de ruído. Usei a pose estimada pelo Swerve pra transformar essa leitura em coordenadas do campo. O simulador sabe onde todas as bolas estão. O [Localizer](../src/main/java/frc/robot/sharks/sgl/Localizer.java) recebe só as leituras da câmera. Se ele pudesse consultar a lista inteira, o teste perderia o sentido.

## Uma bola, vários frames

Com uns dez quadros por segundo, em dois segundos eu poderia cadastrar a mesma bola vinte vezes. Pra evitar isso, procuro o ID mais próximo dentro de 35 cm. Quando encontro, mantenho 65% da posição anterior e uso 35% da nova. A mesma pista só pode receber uma leitura por quadro.

Deixei dois quadros como mínimo pra escolher um alvo. Com três, a confiança chega ao máximo e começa a cair conforme o tempo sem ver a peça. Depois de 15 s ela sai do mapa. Essa confiança é uma pontuação que eu defini. Um valor de 80% no painel não significa que eu acertei oito de cada dez vezes.

Ainda quero colocar duas bolas quase encostadas e fazer o robô passar rápido por elas. É uma situação em que esse critério pode trocar os IDs.

## Ensaio 01 · Por que descartei os 5,32 s

O procedimento foi sempre o mesmo. O robô observa o campo por 0,6 s, gira até cruzar o ângulo configurado, freia e espera 0,35 s. Só então começa o cronômetro. O ângulo da tabela é o limiar que dispara a frenagem. A inércia faz o robô passar um pouco dele.

Na primeira versão, a varredura estava a 1,25 rad/s. Com o limite igualado a 3 rad/s, ela passou de 5,32 s pra 3,70 s. Mantive o primeiro número aqui pra lembrar por que mudei o teste. Ele ficou fora da média e do gráfico. A versão registrada no GitHub já usa o limite corrigido.

## Ensaio 02 · Oito giros, duas estratégias

| Giro | SGL | Só câmera | Câmera menos SGL |
|---:|---:|---:|---:|
| −150° | 3,20 s | 3,58 s | +0,38 s |
| −115° | 2,98 s | 3,00 s | +0,02 s |
| −90° | 2,84 s | 2,86 s | +0,02 s |
| −60° | 2,66 s | 3,24 s | +0,58 s |
| +60° | 2,70 s | 2,52 s | −0,18 s |
| +90° | 2,88 s | 3,86 s | +0,98 s |
| +115° | 3,04 s | 3,70 s | +0,66 s |
| +150° | 3,26 s | 3,90 s | +0,64 s |

A média sem arredondar deu 2,945 s e 3,3325 s. Dá 11,6% a menos nesse conjunto, contando como sucesso chegar perto de qualquer bola. Em +60° as estratégias chegaram a bolas diferentes. Os dados de posição estão no [CSV](angulos.csv).

Rodei a suíte de novo e os tempos se repetiram. Com a mesma semente de ruído e o relógio simulado, isso ajuda a conferir se uma mudança no código alterou o comportamento. Repetir exatamente a mesma entrada não aumenta a variedade da amostra.

## Ensaio 03 · Quando a memória fica errada

Tirei a primeira bola depois do giro de +115°. A busca terminou em Ausente. O robô girou até aproximadamente −1° e ficou no mesmo ponto. A regra de descarte começa a contar quando o erro de direção fica abaixo de 0,19 rad e o alvo estimado está ao alcance da câmera. Se a bola estiver além de 5 m, esse critério não vale e a busca pode acabar pelo limite de 9 s.

## Ensaio 04 · O que aconteceu com os autos antigos

No TrackingFuel, o PathPlanner fez o GoForward e passou o controle pro SGL. A busca levou 1,60 s depois do caminho e da espera. O robô terminou em (3,450 m, 7,149 m).

No AutoSquare, depois de 15 s, a pose ficou em (1,257 m, 7,379 m). A referência inicial era (1,257 m, 7,380 m). O valor de busca aparece zerado no CSV porque esse auto não chama o SGL. A diferença de 1 mm é interna ao modelo. No piso do SENAI eu ainda teria que medir a posição com uma referência externa.

## Próxima ida ao SENAI

Quero marcar a posição inicial no chão, alternar a ordem dos testes com e sem memória e filmar de cima. O que eu quero comparar é o tempo desde o comando até sair com a peça e alcançar o próximo ponto do autônomo. Também quero anotar quando o piloto precisou intervir e quando a câmera não confirmou uma bola que continuava no lugar.

Por enquanto essa parte está em aberto. Ainda não tem medição de quadra nem avaliação dos técnicos.
