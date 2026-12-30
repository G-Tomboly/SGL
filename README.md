# SGL · Sharks Gamepiece Localization
**Sharks 9199 · Swerve MK4i · 30 de dezembro de 2026**

Bom, a ideia toda começou com uma coisa que me incomodava no jeito de buscar uma peça. Imagina que eu tô pilotando, passo por uma bola e viro o robô pra fazer outra coisa. Dois segundos depois quero pegar aquela mesma bola. Eu lembro onde ela tava. Por que o robô precisa procurar tudo de novo? kkk

O Swerve já tem uma estimativa de onde ele está na arena. Se eu sei a posição do robô e consigo estimar a distância e o ângulo da bola quando a câmera vê ela, dá pra guardar a posição da bola também. A parte que eu queria testar era se isso ia economizar tempo depois que ela saísse da imagem.

Como tô longe do SENAI e do notebook que uso lá, separei o [código da Sharks](https://github.com/sharks9199/Swerve-MK4i/tree/c1da5c401e84b5696d14db17f907ef9e798d6e6e) e deixei só o que precisava pra movimentar o Swerve e testar os autônomos. A câmera e as peças dessa versão são simuladas.

## O primeiro resultado ficou bom demais

No primeiro teste, o robô olhou pra bola, girou uns 115° pra esquerda e recebeu o comando de busca. Com a memória, levou **3,04 s**. Só procurando com a câmera, **5,32 s**.

Ia ser um número bem bonito pra levar pros técnicos e pra equipe. Só que tinha um detalhe bem conveniente pro SGL kkk. A busca pela câmera estava limitada a 1,25 rad/s e o SGL podia girar a 3 rad/s. Quanto daquele tempo era só o robô girando mais devagar?

Igualei o limite em 3 rad/s e rodei de novo. A câmera caiu pra **3,70 s**. O SGL continuou em **3,04 s**. Dos 2,28 s de diferença que apareceram inicialmente, sobraram 0,66 s. É esse segundo teste que eu considero pra comparação.

## E se eu virar pro outro lado?

A varredura da câmera sempre começa no sentido anti-horário. Então, dependendo do lado pra onde eu virar o robô antes da busca, ela pode dar quase uma volta inteira ou encontrar a bola logo de cara. Resolvi testar os dois sentidos.

![Tempo de busca por ângulo inicial em oito pares de simulações](docs/tempos.svg)

Em +90°, a diferença foi de 0,98 s. Em −90°, **0,02 s**. Isso dá um ciclo do código. Eu trataria esse segundo caso como empate.

O teste que mais me chamou a atenção foi o de **+60°**. A câmera ganhou. Fui conferir a posição final e o robô tinha parado perto de (3,68 m, 6,69 m). A bola que ele tinha visto no começo estava em (5 m, 4 m). Ele tinha ido em outra.

Aí muda o que eu quero medir. Se tiver várias bolas iguais e eu puder pegar qualquer uma, faz sentido ir na que apareceu primeiro. Se o autônomo foi pensado pra pegar uma específica e já sair alinhado pro próximo caminho, chegar mais rápido na outra pode acabar custando tempo depois. Ainda falta medir o ciclo completo pra saber.

## O teste que eu mais gostei (um dos primeiros)

O robô vê a bola. Vira de costas. A bola some porque alguém pegou antes. E aí?

Foi por isso que decidi usar a memória pra orientar o giro e exigir uma imagem nova antes de mandar o Swerve avançar. Nesse ensaio ele voltou a olhar pro lugar, esperou a confirmação e descartou a posição. A busca terminou em **1,62 s**. Ele começou em (2, 4) e terminou em (2, 4), com as coordenadas arredondadas a milímetros.

É a parte que eu mais quero repetir na quadra. Na simulação a bola simplesmente desaparece. No robô real a câmera pode perder uma bola que ainda tá ali, e os 650 ms que deixei pra confirmar isso são uma hipótese.

## Onde o projeto está

Até aqui, a média dos oito cenários foi de **2,95 s com SGL e 3,33 s só com câmera** pra chegar perto de alguma peça. São oito posições de giro no mesmo campo simulado, com a mesma distribuição de bolas. Ainda não medi coleta, tempo de ciclo em partida ou desempenho com um piloto de verdade. O teste do controle usou entradas virtuais. O DualSense físico ficou pra próxima etapa.

Deixei o [caderno dos ensaios](docs/caderno.md) com as decisões e os números, o [replay da simulação](docs/SGL.html) com os cinco autônomos e a [ficha técnica](docs/bancada.md) com os controles e a configuração que usei. Os [dados brutos dos ensaios](docs/angulos.csv) ficam junto do código pra dar pra conferir de onde saiu cada resultado.
