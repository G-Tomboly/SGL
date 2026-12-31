# 07 — AdvantageScope: painel 2D da Sharks

## Abrindo o painel

1. Atualize a branch `season-2027` e inicie `bash gradlew simulateJava`.
2. Se já houver um layout pessoal no AdvantageScope, exporte‑o em **File → Export Layout...**
   para não perder a configuração.
3. Importe `dashboards/advantagescope/Sharks-2027-2D.json` em **File → Import Layout...**.
   O preset foi escrito para o formato do AdvantageScope 26.0.1; outras versões podem mostrar
   um aviso de compatibilidade. O importador substitui o layout atual e pode fechar a conexão.
4. Conecte novamente ao simulador com Ctrl+Shift+K. Na aba **Sharks | Campo 2D**, selecione **2026 Field**.
   O campo é escolhido no aplicativo porque o ID do asset depende de sua instalação.
5. Na simulação da WPILib, habilite Teleoperated e teste o PS5.

O preset tem duas abas: **Sharks | Campo 2D** (seis Fuel de treino e seis slots para
cada camada SGL) e **Sharks | SGL** (somente Discrete Fields). As cores foram definidas
no layout, não no protocolo de telemetria. O arquivo pode ser regenerado com
`python3 scripts/generate-advantagescope-layout.py`.

## Inserir manualmente

Todos os sinais mais úteis são publicados em tópicos NT4 tipados na raiz
`/Inserir`. O AdvantageScope deve mostrá-la como uma seção própria da barra lateral,
sem precisar expandir AdvantageKit. Também espelhamos os mesmos dados em
`AdvantageKit/RealOutputs/Inserir` para análise de logs e compatibilidade com layouts antigos.
Se a seção não estiver visível, procure `Inserir/Status/Publicacao` ou confira a conexão
ao simulador. `Fuels` é específica do modo SIM.

```text
Inserir
├── 2D
│   ├── Robo
│   │   ├── Fisico                 Robot — posição verdadeira (somente SIM)
│   │   └── Odometria              Ghost, ciano
│   ├── Fuels
│   │   ├── Circulos
│   │   │   ├── 001                Trajectory amarela, espessura Normal
│   │   │   ├── 002
│   │   │   └── ...                uma trajetória por Fuel
│   │   └── Centros                Pose2d[] para diagnóstico/3D, não arrastar como Ghost no 2D
│   ├── SGL
│   │   ├── CameraFOV              Trajectory ciano
│   │   ├── Rastro                 Trajectory ciano (opcional)
│   │   ├── Visiveis/Circulos      Trajectory verde
│   │   ├── Memoria/Circulos       Trajectory laranja
│   │   └── Alvo/Circulo/001       Trajectory vermelha
│   └── Autonomo
│       ├── Trajetoria             Trajectory magenta
│       └── PoseAlvo               Ghost magenta (opcional)
└── Graficos
    ├── SGL                        Visiveis, Deteccoes, Memoria, Estado,
    │                              AlvoID, TempoBusca_s, ConfiancaAlvo, CameraFresh
    ├── Drive                      velocidades linear e angular
    └── Simulacao                  QuantidadeFuels, ErroPose_m, Cena
```

No campo 2D, **não** use Ghost em `Centros`: essa opção desenha um robô para cada pose.
Use uma entrada de `Circulos` por peça, configurada como **Trajectory**, na cor indicada.
O AdvantageScope não suporta um objeto Fuel nativo na aba 2D; a representação é um
contorno fechado de 16 segmentos com raio de 7,5 cm, igual ao colisor da Fuel do MapleSim.
O traço de tela é responsabilidade do AdvantageScope e pode ser mais grosso que o tamanho físico.
Os anéis verdes e laranjas têm raios de 13 e 19 cm, respectivamente, para distinguir a
hipótese do SGL da posição verdadeira. O anel vermelho (25 cm) indica uma memória selecionada.
Os raios dos anéis SGL são puramente visuais; não representam a incerteza estatística.

### Cenários com mais de seis peças

A cena de treino tem seis Fuel. O exercício de memória usa duas; ao remover uma peça,
os slots vagos publicam arrays vazios e desaparecem sem reiniciar o AdvantageScope.
Os índices são posições em uma lista, não IDs permanentes da peça ou da memória.

Se ativar **Simulation/REBUILT Field**, os círculos adicionais são publicados automaticamente.
O preset tem apenas os seis primeiros slots de cada grupo para evitar centenas de itens
no painel por padrão. Adicione outros slots manualmente se necessário. A lista `Centros`
contém todas as peças, independentemente dos slots escolhidos para visualizar.
Camadas maiores que 24 elementos atualizam o contorno a 10 Hz; as posições originais,
a física, a memória e a odometria mantêm seus ritmos normais.

As Fuel ilustradas na imagem de fundo do campo são decoração estática do asset do
AdvantageScope. Somente os círculos e os centros publicados pelo MapleSim representam
objetos físicos ativos.

## Testes

`CircleOverlayTest` valida o raio, o fechamento independente de cada círculo,
o preenchimento inicial dos seis slots, a retirada de peças, a expansão de uma cena
com 120 elementos e a limpeza de slots mesmo no intervalo de limitação de taxa.
O teste `AdvantageScopeNetworkTest` assina os tópicos NT4 reais, confere o tipo estruturado, os seis slots e a limpeza após remoção. O teste físico também confere os tópicos gerados pelo Drive. O preset JSON é gerado a partir dos mesmos nomes e tipos publicados. Faça a conferência
visual na GUI da versão instalada, especialmente após atualização do AdvantageScope.
