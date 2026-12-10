# mapScan · Mapear e explorar o ambiente no navegador

No PC conectado ao rover, mantenha o MID360 parado durante a inicialização e execute:

```bash
cd ~/ardupilot/Rover
./mid360/mapa_web/iniciar.sh
```

O script usa SSH para iniciar o driver e o FAST-LIO na Raspberry e traz as varreduras já alinhadas ao PC. Usa a configuração física existente do MID360 e o domínio ROS 23 local para a ponte. Acesso SSH por chave e instalação do projeto na Pi são pré-requisitos. Para outra Raspberry, ajuste a variável ROVER_REMOTE. Encerre uma ponte de visualização FAST-LIO anterior antes de abrir outra no mesmo domínio.

1. Abra http://127.0.0.1:8765 neste computador. Aguarde aparecer **Ao vivo** e a contagem de pontos crescer.
2. Desloque o rover manualmente pelo ambiente. Em cada varredura, o mapa descarta primeiro os retornos a **menos de 40 cm em X,Y do centro do MID360**, em qualquer altura. A borda de 40 cm é aceita. O círculo acompanha a posição do sensor no instante da leitura. Um ponto observado de fora do círculo continua no mapa quando o rover passa perto dele. O mapa também descarta retornos mais de 20 cm abaixo do centro do MID360, medidos na vertical pela pose sincronizada do sensor. Cada célula de 10 cm precisa receber retornos por **mais de 10 s**. Um intervalo maior que 2 s entre observações reinicia a contagem daquela célula. Depois de confirmada, ela permanece no mapa ao sair do campo de visão. Um objeto parado por mais de 10 s também pode fazer parte do mapa. O corte também vale para o PLY salvo e para o mapa acumulado no RViz (`/lio_pi/map_pc`). Confira se paredes permanecem alinhadas ao voltar a um local conhecido. Cada inicialização do estimador define uma origem própria. Quando a pose expira ou o filtro de movimento pausa, **Ao vivo** mantém os pontos acumulados daquela coleta e indica a pausa. O marcador do rover reaparece quando chega uma pose recente.
3. Arraste para girar, use Shift + arrastar para deslocar e a roda para zoom. **Vista superior** mostra a planta. **Enquadrar** ajusta a escala depois que o mapa cresce. A cor representa altura.
4. Em **Escolher destino**, marque na vista superior onde o centro do MID360 deve parar para recarregar. Também pode usar o destino desenhado por **Calibrar parede do dock** com o mesmo ID do AprilTag. Uma marcação manual tem prioridade. Clique em **Salvar mapa por ID** e informe o número da estação. Ao salvar novamente com o mesmo número, a Raspberry substitui o mapa daquele ID em modo de navegação. No PC, escolha a revisão pelo ID e pela data em **Visualizar**, ou clique em **Carregar mapa salvo** a partir de **Ao vivo** para abrir a mais recente. As cópias ficam em `~/MapasRover`. Selecione **Ao vivo** para voltar à coleta. A cópia guarda até um milhão de células, e a interface avisa quando esse limite é atingido. A prévia desenha até 45 mil pontos.
5. Para começar outra coleta, selecione **Ao vivo**, clique em **Novo mapa** e confirme. O botão testa o SSH da Raspberry. Se a ponte estiver recebendo nuvem e odometria recentes, ela continua em uso. Se tiver parado, o PC abre uma nova conexão de dados e inicia a coleta quando chegar a primeira varredura sincronizada. Se o SSH falhar, a coleta anterior continua disponível. Restabeleça a rede e clique novamente. O FAST-LIO continua rodando na Raspberry. Para conservar a coleta atual, clique antes em **Salvar mapa por ID**. Os mapas já salvos continuam no seletor. Se houver um destino ativo, clique primeiro em **Cancelar navegação**.
6. Ctrl+C no terminal encerra a coleta no PC. Fechar somente a aba deixa o processo ativo. Para também encerrar o teste FAST-LIO e o driver físico na Raspberry, execute no PC, se esses serviços puderem ser parados:

```bash
cd ~/ardupilot/Rover
ROVER_REMOTE=rover@192.168.0.155 ./mid360/fast_lio_raspberry/parar.sh
```

### Comparar o mapa original e o mapa com filtro de movimento

1. Em **Visualizar → Ao vivo**, marque **Usar filtro de movimento no mapa**. A coleta experimental começa vazia na primeira ativação. Mantenha uma parede no campo do MID360 por mais de 10 s para aparecerem os primeiros pontos estáveis. A coleta original continua recebendo as mesmas varreduras.
2. Acompanhe a fonte indicada ao lado da caixa. Em GUIDED, o PC combina a pose FAST-LIO com os comandos de avanço e giro publicados pela Raspberry. Em MANUAL ou AUTO, usa as velocidades longitudinal e angular medidas pela Cube como entrada do modelo. Em HOLD ou com a Cube desarmada, usa a indicação de repouso. A aquisição usa o relógio da Raspberry para associar a telemetria à varredura. Na ausência de uma entrada recente, ou se modelo e LiDAR divergirem além do limite, a tela informa o motivo da pausa.
3. A correção desloca e gira cada varredura em torno do centro do MID360 antes de acumular os pontos. Corrige também o percurso e mantém as alturas medidas. A menos de 3 m do destino conhecido, o peso nominal do modelo é 85%. Em coleta livre sem destino conhecido, ou a partir de 3 m, é 20%. Esses pesos são para intervalos de 0,20 s.
4. Desmarque a caixa para voltar à coleta original. Ao marcar novamente na mesma sessão, as células estáveis do ensaio voltam à tela e o filtro retoma com dados recentes. A seleção vale para as abas abertas do mapScan. **Novo mapa** inicia outra coleta na camada selecionada. **Zerar FAST-LIO** troca a origem das duas.
5. **Salvar mapa por ID** salva a camada exibida. Use um ID diferente do da estação para comparar os resultados sem substituir o mapa de docking cadastrado. O JSON da nova revisão identifica a aquisição filtrada com `"motion_filter": true`. O teste é processado no PC e pode ser feito com o rádio em MANUAL.

### Localizar o rover no mapa salvo e limpar o percurso

Selecione a revisão em **Visualizar**. Essa passa a ser a referência corrente do mapScan, inclusive nas outras abas abertas. O PC compara a varredura atual com o PLY escolhido. Após duas varreduras compatíveis, a tela indica **Rover no mapa salvo**, as coordenadas e o resíduo do registro. Se houver comunicação e a posição ainda não for reconhecida, a tela avisa e mostra o rover e a coleta **ao vivo**, no referencial dessa coleta. O mapScan continua procurando e volta ao mapa escolhido quando confirmar a localização. Sem dados recentes, ou em modo offline, o mapa salvo permanece visível e o marcador do rover desaparece.

Com um ID de estação e uma parede calibrada, a seleção também substitui a referência de docking desse ID na Raspberry. A indicação **mapa ID … confirmado** verifica a revisão recebida. Se a rede cair ou houver uma manobra em andamento, o envio fica pendente enquanto aquela revisão estiver selecionada. Selecionar **Ao vivo** encerra a espera e volta à coleta. Uma seleção já confirmada permanece cadastrada na Raspberry. Arquivos sem cadastro compatível continuam disponíveis para visualização local. A troca de mapa por si só não inicia o docking.

Para continuar o levantamento sobre a revisão escolhida, aguarde **Rover localizado** e clique em **Usar como mapa ao vivo**. O seletor passa para **Ao vivo** e o nome da revisão aparece no cabeçalho. O mapScan alinha a nuvem salva e a geometria da estação às coordenadas da sessão atual do FAST-LIO. O rover, o percurso atual e os novos retornos aparecem nesse mesmo referencial. Para marcar um ponto, use **Escolher destino**. O envio é uma ação separada e segue as condições de cada modo de navegação.

Você pode incorporar outra revisão pelo mesmo botão. A nova referência substitui a anterior e os pontos medidos nesta coleta continuam disponíveis. **Novo mapa** limpa a referência e inicia outra coleta.

**Apagar percurso** remove a linha da coleta em andamento e começa um novo traçado a partir da próxima odometria. Funciona tanto em **Ao vivo** quanto sobre o mapa salvo com o rover conectado. A nuvem, a localização, o destino e os arquivos de mapas anteriores são preservados. A caixa **Percurso** apenas controla a visibilidade da linha.

### Coordenadas da recarga

Ao salvar, o aplicativo grava o ponto em metros no referencial da coleta e sua latitude e longitude WGS84 em graus decimais. Com **--navegar**, o PC usa a posição global e o rumo da Cube, junto com a pose FAST-LIO no instante da medição GPS. A precisão geográfica depende do fix, do rumo e da montagem dos sensores. Quando o GPS, o rumo ou a sincronização estão indisponíveis, **Salvar mapa por ID** grava o X,Y normalmente e mostra **Sem posição GPS no salvamento**. No arquivo, latitude e longitude ficam nulas e `gps.source` recebe `unavailable`, com o motivo em `gps.reason`. O docking usa o X,Y do mapa, a odometria e as varreduras do FAST-LIO. O GPS é opcional no cadastro. **Ir via AUTO** continua exigindo uma posição global válida para criar um waypoint geográfico.

Em **Visualizar → Mapa ID …**, confira a marca e as coordenadas ao lado da posição salva. No PC, o campo `docking.charging_point` do JSON que acompanha o PLY contém `xy`, `gps.latitude`, `gps.longitude` e a origem de cada dado. No modo de navegação, a mesma estrutura fica no cabeçalho da referência `mapas/<ID>.xy` da Raspberry como `charging_point`. Mapas antigos podem ser abertos normalmente. Para cadastrar as coordenadas de uma estação antiga, marque a recarga na coleta ao vivo e salve novamente com seu ID.

Para consultar a coleção posteriormente, inclusive com o rover desligado:

```bash
cd ~/ardupilot/Rover
./mid360/mapa_web/iniciar.sh --offline
```

Escolha o arquivo no seletor. O servidor escuta apenas em localhost. Use --pasta para indicar outro diretório e --porta para mudar a porta.

## Capturar a estrutura do rover

No mapa **Ao vivo**, cancele o destino ativo e pare o rover em piso plano. **Garanta que não há pessoas, ferramentas ou obstáculos próximos ao rover**, especialmente dentro do círculo verde em torno do MID360. Um objeto nessa região pode aumentar indevidamente a zona de exclusão.

Clique em **Capturar estrutura do rover**, leia o aviso e confirme. Mantenha o rover parado durante as dez varreduras. O aplicativo procura retornos acima do piso, dentro do raio de captura (40 cm por padrão). A maior distância horizontal medida a partir do MID360 define o círculo laranja. A tela informa o raio em centímetros. Se houver movimento, perda de sinal ou falta de retornos válidos, a captura falha e conserva o ajuste anterior.

O filtro acompanha o sensor e vale para o mapa web e a nuvem acumulada que ele publica. Um objeto real visto apenas dentro desse círculo também pode ficar oculto. Retornos já observados de fora da zona continuam no mapa. O círculo verde indica o limite da busca durante a captura.

Use **Remover exclusão** para limpar a máscara capturada. O corte mínimo de 40 cm continua ativo. A captura da estrutura e o ajuste da parede usam as varreduras completas para as suas medições. O ajuste vale durante a execução do aplicativo, inclusive após **Novo mapa** ou **Zerar FAST-LIO**. Ao reiniciar o servidor web, faça uma nova captura. **Salvar mapa por ID** grava a nuvem visível e o raio aplicado.

## Zerar a posição do FAST-LIO

Na tela **Ao vivo**, pare o rover e cancele qualquer navegação ativa. Para guardar a coleta, clique em **Salvar mapa por ID**. Clique em **Zerar FAST-LIO** e confirme. Mantenha o rover parado até aparecer **FAST-LIO zerado. Nova pose e nuvem recebidas.**

O aplicativo reinicia o contêiner `rover-mid360-fastlio` na Raspberry e reconecta a ponte do PC. A nova posição e o novo percurso usam a origem definida nessa inicialização. O comando **Novo mapa** serve para limpar apenas os pontos e o percurso do aplicativo, mantendo a origem atual do estimador.

## Ver a mesma coleta no RViz

Com o mapa web ao vivo, abra outro terminal no PC:

```bash
cd ~/ardupilot/Rover
./mid360/fast_lio_raspberry/visualizar.sh --somente-rviz
```

O RViz compartilha a ponte do mapa no domínio ROS 23. Em `camera_init`, o display **FAST-LIO - nuvem registrada** mostra as varreduras recentes. **Mapa acumulado no PC** mostra a prévia da coleta web em `/lio_pi/map_pc`, atualizada aproximadamente uma vez por segundo quando há assinantes. O botão **Novo mapa** também inicia outra nuvem acumulada nessa visualização.

## Exportar para navegação 2D

Em piso plano, a utilidade abaixo converte o PLY salvo em mapa.pgm + mapa.yaml no formato de mapa estático ROS. Substitua o arquivo e os dois valores em metros pelas medidas da sua montagem. Piso-z é a coordenada vertical do piso no próprio mapa, e altura é o limite superior do volume ocupado pelo rover acima do piso.

```bash
cd ~/ardupilot/Rover
/usr/bin/python3 mid360/mapa_web/exportar_grade.py ~/MapasRover/ARQUIVO.ply \
    --piso-z VALOR_MEDIDO --altura ALTURA_DO_ROVER
```

Onde o corte de 20 cm removeu o piso, a grade pode apresentar área desconhecida. Branco representa retornos próximos ao piso (±5 cm), preto representa obstáculos na faixa de altura e cinza representa área desconhecida. Um obstáculo prevalece sobre o piso na mesma célula. Essa projeção é destinada a piso nivelado. Confira a grade contra as medidas do ambiente, obstáculos e folgas. Navegação física sobre um mapa salvo exige relocalização do rover nesse mapa e um planejador configurado. Ao visualizar um arquivo salvo, a interface permite explorar e exportar o mapa.

## Posição, percurso e destino

Na tela ao vivo, o ponto branco acompanha o MID360 e o traço indica a direção. O indicador usa o centro do MID360 e o eixo X para a frente. O círculo verde mostra o raio horizontal de captura (0,40 m por padrão). O ponto fica cinza quando a odometria deixa de chegar. Marque **Percurso** para mostrar a linha amarela. Ao salvar, mantenha juntos o PLY e o JSON de mesmo nome. Mapas anteriores continuam abrindo e não têm histórico de percurso.

Para marcar um ponto, clique em **Escolher destino** e depois no piso na vista superior. **Ir ao ponto** usa o referencial da sessão ao vivo. Os arquivos de outras sessões têm origem própria. Para habilitar o movimento, encerre o servidor anterior depois de salvar a coleta. No PC, execute

```bash
cd ~/ardupilot/Rover
./mid360/mapa_web/iniciar.sh --navegar
```

### Docking no X,Y pela Raspberry

1. No PC, abra [o mapa ao vivo](http://127.0.0.1:8765). Em **Escolher destino**, marque onde o **centro do MID360** deve parar. O destino está em metros no mapa da sessão e pode ficar a até 30 m. Escolha um trajeto direto livre de obstáculos.
2. Com o rover armado em **GUIDED**, clique em **Docking no X,Y (Raspberry)**. Informe o ID e aguarde **Mapa e destino recebidos pela Raspberry**. O PC salva a nuvem completa da coleta em `~/MapasRover` e o destino no campo `docking.goal` do JSON de mesmo nome. Em seguida transmite os pontos, a montagem do LiDAR, a pose de partida e o destino. A Raspberry confere o SHA-256 e grava a ordem em `~/rover_apriltag/docking-xy/<id>.xy` antes de executá-la.
3. Após a confirmação, pode fechar o navegador ou desligar o PC. O contêiner `rover-docking-xy` recebe a nuvem e a odometria sincronizadas do FAST-LIO no próprio rover, registra as varreduras no mapa enviado e usa essa pose corrigida para comandar velocidade e giro pelo MAVROS. A velocidade de avanço vai até 0,12 m/s. O alvo é somente X,Y, sem aproximação visual por AprilTag e sem desvio automático.
4. Acompanhe a parada no mapScan. **Erro XY** é a distância horizontal do centro do MID360 ao destino. **Erro de rumo** é o ângulo assinado entre a frente do rover e o sentido de entrada P2 → P1 → parede. A Raspberry reduz o avanço conforme a velocidade medida pelo FAST-LIO. Ao parar dentro da tolerância, pode corrigir o rumo no lugar. O cruzamento do plano do destino também corta o avanço. Em GUIDED a Cube aplica uma rampa ao PWM dos motores a cada 20 ms nominais. O comando de parada leva as saídas ao neutro.
5. Para a **entrada no dock**, a chegada exige erro X,Y de até **5 cm** e erro de rumo de até **3°** simultaneamente por **1 s**, com deslocamento de até 6 mm em relação à primeira amostra dessa janela. A Raspberry pede **HOLD** e confirma novamente posição e rumo por 1 s. O mapScan mostra a distância do MID360 ao segmento, o erro de rumo e **J = (erro XY em cm)² + 2 × (erro de rumo em graus)²** para diagnóstico. Para aferir a precisão no piso, compare a posição do MID360 com uma marca medida independentemente.
6. No **QGroundControl**, abra as mensagens do veículo. A Raspberry envia um `STATUSTEXT` de nível `INFO` com XY, rumo e J ao obter uma pose confirmada, a cada 5 s enquanto há medições e no encerramento. `Dock fim` indica chegada confirmada também em HOLD. `Dock interr` acompanha a interrupção com a última medição disponível.
7. Para interromper pela interface, clique em **Cancelar navegação** com a rede disponível. Se o PC perder a rede, use o rádio para sair de GUIDED. Perda de armamento ou de modo encerra a ordem. Quando o registro no mapa ou o sinal local do LiDAR se perdem, o executor zera a velocidade e encerra a ordem se a localização não voltar em 3 s. Um reinício do executor interrompe a ordem anterior. Para nova tentativa, selecione o ponto na coleta ao vivo e confirme o envio.

Se a confirmação de entrega se perder, reconecte e confira o estado da ordem antes de repetir. Na Raspberry, o comando abaixo mostra o identificador, estado e, durante a navegação, o último erro estimado em metros.

```bash
cat ~/rover_apriltag/docking-xy/status.json
```

O registro usa a origem atual do FAST-LIO como estimativa inicial e requer sobreposição com o mapa enviado. O botão atua sobre a coleta ao vivo. O envio não carrega um mapa antigo dentro do estimador. A visualização de mapas arquivados continua disponível no seletor **Visualizar**.

### Ir até o AprilTag

1. No PC, abra **Ao vivo** em `http://127.0.0.1:8765`. Pare o rover de frente para o dock. Enquadre o AprilTag do fundo na câmera e deixe o MID360 observar a parede e as duas laterais. A montagem pressupõe que o marcador físico esteja no centro da parede do fundo.
2. Clique em **Calibrar parede do dock**. Esse botão só mede e desenha, inclusive com a Cube em GUIDED. O PC confirma o mesmo ID em duas imagens e procura na nuvem um plano de fundo que encontre duas laterais voltadas para a abertura. Usa os retornos completos do MID360, inclusive os que ficam abaixo do corte do mapa web, para estimar as bordas inferior e superior em várias faixas da parede. Se houver mais de um fundo possível ou cobertura insuficiente, a tela informa a falha. Melhore o enquadramento e repita.
3. Confira o contorno **verde** da parede. O quadrado **vermelho** tem o tamanho cadastrado do AprilTag, com centro na metade da largura e da altura observadas. Girar a vista permite verificar se os quatro cantos estão no plano da parede. Os pontos vermelhos são retornos reais do LiDAR na área do marcador. A mira **rosa** fica no eixo horizontal da estação, **30 cm à frente do centro da parede**, na direção da abertura. Essa distância é medida em X,Y desde o centro do MID360. A folga da frente do chassi depende da montagem do sensor.
4. Clique em **Salvar mapa por ID** e digite o número impresso na tag (por exemplo, `0`). Aguarde **parede cadastrada**. O PLY e o JSON ficam em `~/MapasRover` no PC. A referência persistente fica em `~/rover_apriltag/docking-xy/mapas/0.xy` na Raspberry. Para sobrescrever, use **Salvar mapa por ID** e informe o mesmo número. Se a nova coleta estiver sem parede calibrada, a Raspberry arquiva a referência calibrada anterior em `~/rover_apriltag/docking-xy/mapas/anteriores/` e grava o novo mapa. Para voltar a usar o docking por tag, calibre a parede na nova coleta e salve novamente com o mesmo ID.
5. Com a Cube armada em **GUIDED**, o rover parado e a aproximação livre, clique em **Ir até o AprilTag**. O PC identifica a tag e mede o fundo e as laterais. A Raspberry abre a referência daquele ID, confere a geometria e alinha o mapa salvo à sessão atual do FAST-LIO. Quando uma lateral está encoberta, a posição lateral pode vir do registro de três varreduras no mapa já cadastrado. A direção da tag e os retornos na parede do fundo precisam confirmar a mesma estação. O executor exige três registros consecutivos da nuvem antes de comandar o avanço. O destino é o ponto de recarga X,Y salvo no cadastro, convertido para o referencial atual junto com a nuvem. Para mapas antigos que contêm apenas a parede, a aplicação projeta o ponto a 30 cm do centro observado. Após a entrega, o controle e a parada em HOLD rodam na Raspberry.

### Missão de docking com o PC desligado

1. Cadastre uma vez a parede e o mapa usando o ID do AprilTag. No QGroundControl, com a Cube selecionada, abra **Plan** e coloque um waypoint de aproximação em frente ao dock, de onde a câmera veja a tag e o MID360 veja a parede.
2. Adicione **mais um item depois** do waypoint de aproximação. No painel da missão, clique no nome **Waypoint** desse novo item e selecione **All commands → Guided enable**. A tradução portuguesa pode aparecer como **Modo guiado habilitado**. Selecione **Enable = On** (valor 1). Esse é o comando MAVLink 92. Deixe-o como **último item** e desmarque o retorno automático ao final da missão, se estiver marcado. [Planejador do QGroundControl](https://docs.qgroundcontrol.com/Stable_V5.1/en/qgc-user-guide/plan_view/plan_view.html)
3. Clique em **Upload** e inicie a missão em **AUTO**, com o rover armado. A Cube navega até o waypoint. Quando o item **Guided enable** fica ativo, o serviço `rover-missao-dock` reconhece a transferência de controle. Com o rover parado, uma leitura do AprilTag identifica a estação. A Raspberry abre o mapa desse ID e verifica pela odometria que o rover permaneceu parado entre a imagem e o cálculo do destino. O registro da nuvem no mapa permite usar o centro cadastrado da parede mesmo com diferença de altura na projeção óptica. Se a origem do FAST-LIO mudou, a Raspberry também testa a transformação do último docking daquela estação, desde que a revisão do mapa seja a mesma. Três varreduras atuais devem coincidir com o mapa, e a direção da tag e os retornos da parede devem confirmar o fundo. Se essa referência falhar, a imagem congelada orienta uma busca pelo fundo e pelas duas laterais. Enquanto aguarda uma única estação identificável, o modo exibido ainda pode ser **AUTO**.
4. A Raspberry fixa uma única vez o destino X,Y do mapa na sessão FAST-LIO atual. A câmera pode sair de vista a partir daí. Após confirmar a localização, a Raspberry solicita **GUIDED** e conduz o centro do MID360 pelo eixo de entrada, passando a 3 m e a 1 m do destino antes da parada final. Ao parar, solicita **HOLD** e aguarda a confirmação da Cube antes de registrar a chegada. O modo pode ser acompanhado na tela **Fly**. A missão funciona com o PC desligado após o envio. O telefone, o LiDAR e a Cube precisam continuar acessíveis à Raspberry.

### Repetir entrada, espera e saída pelo QGroundControl

Abra [new_docker_10.plan](../../Missions/new_docker_10.plan) em **Plan → Open** e confira a lista de itens. Se o arquivo contiver apenas **Guided enable**, ele solicita uma única entrada. Para programar o ciclo, acrescente os itens 2 a 4 da tabela. O exemplo usa **120 segundos dentro da estação e 15 saltos**, ou seja, **16 entradas e 16 saídas** contando a primeira passagem. Para testar dois ciclos, coloque **1** em *Repeat*.

| Item no QGC | Comando | Configuração e função |
|---|---|---|
| 1 | Guided enable (92) | Enable = On. Entrega da entrada à Raspberry quando o rover está parado, em AUTO e vendo a estação. |
| 2 | Delay (NAV_DELAY, 93) | Edite o primeiro parâmetro para a duração **N** em segundos. A Raspberry conta a partir da chegada confirmada e mantém HOLD durante a espera. |
| 3 | Jump To (177) | Destino = item 1. *Repeat* é o número de retornos adicionais. Na parada 1 m além de P2, a Raspberry pede à Cube que processe esse item uma única vez por saída. |
| 4 | Delay (NAV_DELAY, 93) | Último item, com 1 segundo. A seleção deste item sinaliza à Raspberry que os saltos acabaram. O rover permanece em HOLD 1 m além de P2. |

1. Comece **fora da estação**, parado em posição de onde a câmera veja a tag e o LiDAR reconheça a parede. Confira no QGroundControl que `MIS_RESTART=0`, para a Cube conservar o contador ao retomar AUTO.
2. Ajuste os segundos do item 2 e as repetições do item 3, envie o plano com **Upload** e confira os quatro itens na Cube. Arme o rover e inicie a missão em AUTO no item 1.
3. A Raspberry conduz a entrada em GUIDED. Após a chegada, aparece HOLD durante a espera. A Raspberry reconfirma a mesma estação, solicita GUIDED e sai de ré por P1 e P2 e percorre mais 1 m no prolongamento do eixo P1 → P2. Nesse ponto confirma HOLD. Se a Cube resolver o salto para o item 1, o gerenciador retoma AUTO e começa a próxima entrada. No último ciclo fica em HOLD.
4. Para interromper a série, selecione **MANUAL** ou desarme. Durante a espera a Cube já está em HOLD. Uma entrada ou saída interrompida encerra o ciclo automático. Para uma nova série completa, reinicie a missão desde o início com o contador de saltos zerado.

Para acompanhar pelo terminal do PC:

```bash
ssh rover@Rover-1.local 'docker logs --tail 30 -f rover-missao-dock'
```

### Sair do dock em marcha à ré pelo QGroundControl

1. Deixe o rover parado no ponto de recarga, com a frente voltada para a parede do fundo e o percurso livre até 1 m além de P2. A Raspberry precisa estar com MAVROS, FAST-LIO, `rover-missao-dock` e `rover-docking-xy` ativos. A saída usa o mapa calibrado e dispensa a câmera e o GPS.
2. No QGroundControl ou no rádio, com o rover armado, mude de **HOLD** para **AUTO**. O gerenciador reconhece a estação por três registros recentes da nuvem. O centro do MID360 deve estar a até **20 cm** do X,Y de recarga e o rumo a até **20°** do eixo voltado para o fundo. O mesmo acionamento funciona a partir de MANUAL. Se o gerenciador iniciar com a Cube já em AUTO, selecione HOLD e depois AUTO para gerar uma nova transição.
3. Acompanhe a mudança para **GUIDED**. A Raspberry comanda **ré até P1 (1 m)** e **ré até P2 (3 m)**, medidos a partir do destino de recarga. Depois segue **mais 1 m em ré**, na mesma reta e no sentido de P1 para P2. A parada da saída fica a 4 m do destino de recarga. No ponto final, o executor zera velocidade e giro, verifica a parada e aguarda a confirmação de **HOLD** pela Cube. A missão só volta a AUTO por nova seleção do operador.
4. Para interromper a manobra, selecione HOLD ou MANUAL. Para conferir o reconhecimento da estação e acompanhar a etapa no PC, use os comandos abaixo, um por terminal.

```bash
ssh rover@Rover-1.local 'docker logs --tail 20 -f rover-missao-dock'
```

```bash
ssh rover@Rover-1.local 'watch -n 0.5 cat ~/rover_apriltag/docking-xy/status.json'
```

O log do gerenciador indica quando o FAST-LIO confirma o ponto de recarga. Durante a execução, o campo `stage` indica `ré até P1`, `ré até P2` ou `ré até 1 m além de P2`. O estado final é `saída concluída`. Se o rover estiver fora da estação, selecionar AUTO continua acionando a navegação normal da Cube. Se o FAST-LIO perdeu a referência após uma reinicialização, confirme o reconhecimento no log antes de selecionar AUTO.

### Medir a zona morta do giro em P2

Com o rover parado no piso a caracterizar, confira a área de giro e mantenha o rádio à mão. Interrompa a missão e selecione GUIDED com o rover armado. Execute no terminal do PC enquanto acompanha o veículo.

```bash
ssh rover@Rover-1.local 'docker exec rover-docking-xy /opt/rover/Rover/companion/entrypoint.sh python -u /opt/mapa/medir_giro_p2.py --executar'
```

O teste pede avanço zero e aplica pulsos de giro a partir do repouso em cada sentido. Cada tentativa dura até 2,5 s. Para contar como partida, o FAST-LIO precisa medir ao menos 0,8° de giro e a IMU da Cube precisa confirmar pelo menos 0,65° integrados e um pico de 1°/s no sentido pedido. O ensaio repete o primeiro comando que atende aos critérios e testa uma margem de 15% duas vezes, respeitando o teto de 0,225 rad/s (12,89°/s). A Cube retorna a HOLD ao concluir. Para refinar um sentido com pulsos de até 4 s, acrescente `--refinar esquerda` ou `--refinar direita`.

O perfil do rover fica em `/data/giro_p2.json` no container `rover-docking-xy`. O executor lê o perfil ao iniciar cada entrada. Na Raspberry do rover, o comando de partida em P2 é de **20°/s para a esquerda e para a direita**, com avanço zero e pulso de até **2,5 s**. Esse valor foi escolhido pelo operador. O ensaio físico anterior alcançou 12,89°/s. Quando o mínimo configurado supera o limite do controle proporcional (12,89°/s), o alinhamento em P2 usa pulsos em toda a faixa de erro de rumo, partindo com o rover praticamente parado. O controlador interrompe o pulso ao prever a chegada ao eixo, medir 1,4° de correção, atingir 4°/s ou esgotar a duração calibrada. Durante a pausa de 1,3 s, o FAST-LIO mede o giro pela odometria. Se o pulso e a pausa produzirem menos de 0,4° e ainda faltar correção no mesmo sentido, a próxima tentativa sobe de 20 para 22 e depois para 24°/s. O rumo absoluto para a passagem continua sendo o registrado no mapa. O início do seguimento do eixo em P2 aceita erro de rumo de até 10° durante pelo menos 0,5 s. A geometria do piso e a carga do veículo podem alterar a resposta.

### Segundo filtro de pose nas manobras da Raspberry

Durante as ordens X,Y, a entrada e a saída do dock pelo executor `rover-docking-xy`, a posição usada para dirigir vem de um filtro complementar planar. O FAST-LIO continua publicando sua odometria original. A medição usada na fusão é a pose do centro do MID360 após o registro da varredura no mapa da ordem. A odometria original e esse registro vêm da mesma nuvem e entram como uma única evidência de posição.

A previsão usa os setpoints de avanço e giro enviados pelo executor ao MAVROS em GUIDED, com o instante de publicação. Um modelo de primeira ordem estima a resposta de velocidade longitudinal e angular. A cinemática planar integra essas velocidades em X, Y e rumo, inclusive na ré. Os valores iniciais das constantes de tempo são **0,45 s** para o avanço e **0,35 s** para o giro. São aproximações da resposta do conjunto Cube, motores e piso. A identificação física desses parâmetros requer comparar comandos e deslocamento medido em um ambiente com localização estável.

| Distância horizontal prevista ao destino final da ordem | Previsão pelo modelo | Medição LiDAR no mapa |
|---|---:|---:|
| Menos de 3 m | 85% | 15% |
| 3 m ou mais | 20% | 80% |

Os percentuais correspondem a um intervalo de 0,20 s. O ganho é ajustado ao tempo real entre medições. Cada correção exige uma varredura recente e aceita no mapa. Divergências superiores a 12 cm ou 10° entre previsão e medição suspendem o comando, assim como um deslocamento superior a 8 cm ou 6° em relação à referência de repouso após o modelo estabilizar com comando zero. A confirmação de chegada também exige uma janela estável da posição medida pelo LiDAR e uma nova verificação após HOLD. O modelo não fornece uma referência absoluta para recuperar um FAST-LIO que perdeu o mapa.

No arquivo `~/rover_apriltag/docking-xy/status.json`, `fast_lio_pose` é a leitura original convertida para os eixos do mapScan, `registered_pose` é a medição registrada no mapa e `pose` é a estimativa usada pelo executor. `model_weight` indica o peso efetivo da previsão e `model_innovation_m` registra a diferença horizontal antes da fusão. Durante a verificação em HOLD pelo executor o peso é zero. A caixa de teste no mapScan controla a aquisição do mapa no PC.

### Eixo de entrada e distância ao Home

Ao abrir o mapa da tag, a Raspberry transforma a parede e o destino para a sessão FAST-LIO atual. O eixo horizontal é perpendicular à parede e passa pelo centro dela. P2 fica a **3 m do destino** e P1 marca **1 m** na mesma reta. O botão **Ir até o AprilTag** e a missão pelo QGroundControl usam a mesma geometria.

1. **Chegada a P2.** O rover mira o eixo já na aproximação. Dentro de 18 cm de P2, zera o avanço e confere o rumo. Libera o segmento quando o erro fica em **±10° por pelo menos 0,5 s** e o giro medido é de até 2°/s. Se a ordem começar já adiante de P2 e fora desse raio, o rover entra diretamente no seguimento do segmento.
2. **Segmento até a recarga.** A cada pose, a Raspberry projeta o MID360 no segmento e mira um ponto adiante nessa reta, limitado pelo destino. A distância de antecipação varia de 72 a 32 cm. O controle corrige o desvio lateral de forma contínua. P1 é uma marca de distância no mapa e sua passagem dispensa confirmação, inclusive quando há desvio lateral.
3. **Parada.** O destino por AprilTag fica a 30 cm do plano da parede, medidos do centro do MID360 no eixo. A menos de 2 m do destino, o avanço tem limite de 6 cm/s. Após P1 a redução é progressiva e, a 60 cm do destino, o limite chega a 3,5 cm/s. O mínimo nominal de tração é 3 cm/s quando há alinhamento e espaço para frear. Antes de parar, o rover converge para o rumo do eixo. Dentro da tolerância de 5 cm, um erro de rumo acima de 3° aciona o ajuste no lugar. Com o perfil calibrado, os pulsos finais duram até 0,6 s e são seguidos de uma pausa para medir o giro. A chegada exige os dois limites, antes e depois de HOLD.

Ao salvar por ID, o JSON que acompanha o PLY no PC e o arquivo .xy na Raspberry guardam a sequência em `approach_points` (3 m, 1 m, recarga) e o destino em `goal`, em coordenadas X,Y do mapa. Sem parede calibrada, ambos guardam apenas a recarga. Mapas anteriores com parede continuam calculando a aproximação ao serem abertos.

Depois de assumir GUIDED e confirmar a localização, a Raspberry envia o destino final como **Home da Cube**. Ela usa as coordenadas WGS84 cadastradas ou, se faltarem, projeta o destino com posição global, rumo da Cube e pose FAST-LIO contemporâneos. A altitude usada é a altitude atual da Cube sobre o nível médio do mar. O aplicativo exibe a confirmação recebida em `HOME_POSITION`. **RTL passa a usar esse novo Home.** No QGroundControl, acompanhe a distância ao Home na tela Fly. Essa distância depende da estimativa geográfica da Cube. O campo **erro X,Y** do aplicativo mede a distância horizontal ao destino final pelo FAST-LIO, inclusive durante o trecho até o ponto de 3 m. Sem referência geográfica utilizável, o docking prossegue em X,Y e a Cube conserva o Home anterior.

No MAVROS da Raspberry, `/mavros/global_position/raw/receiver` identifica o receptor selecionado (1 ou 2). A seleção compara amostras recentes por tipo de fix, precisão horizontal informada, HDOP e satélites visíveis. `/mavros/global_position/raw/satellites` acompanha essa seleção. A posição global vem do estimador da Cube. O QGroundControl recebe também as mensagens MAVLink originais dos dois receptores, com a identificação física de cada GPS.

Para interromper a aproximação, mude para MANUAL pelo rádio ou pelo QGroundControl. Para repetir uma missão interrompida com apenas **HOME + Guided enable**, posicione o rover **fora da estação**, parado e vendo a tag. Com o gerenciador ligado e o MAVROS conectado, selecione **HOLD**, aguarde a confirmação desse modo pela Cube e então selecione **AUTO** com o rover armado. A Raspberry repete a identificação da estação e a localização antes de entregar uma nova ordem. **Dentro da estação**, se o FAST-LIO confirmar o ponto de recarga, a mesma transição solicita a **saída em ré**. Em missões com waypoint de aproximação também é possível recomeçar por esse waypoint.

Depois que o item foi atendido, manter AUTO, reiniciar o gerenciador ou recuperar a conexão já em AUTO conserva o bloqueio contra repetição. O log informa quando o item já foi atendido. Missões já gravadas com `NAV_SCRIPT_TIME` (42702), subcomando 42 e ID explícito em `arg1` também acionam o docking.

Na Raspberry, com o rover parado e a estação visível, confira a identificação e o registro no mapa local antes de executar a missão. O resultado informa a pose do MID360, o destino, a distância restante e o resíduo do registro em metros. A Cube pode ficar em MANUAL durante o diagnóstico.

```bash
docker exec rover-missao-dock /opt/rover/Rover/companion/entrypoint.sh python /opt/mapa/missao_tag.py --verificar 0
docker logs --tail 20 rover-missao-dock
cat ~/rover_apriltag/docking-xy/status.json
```

A exatidão do centro vertical depende da cobertura da altura real da parede. Compare o contorno verde com o dock antes de usar o ponto. Calibrar a parede registra a estação no mapa atual e mantém os valores de calibração óptica do Samsung.

O perfil no PC é `Rover/companion/config/docking_apriltag.yaml`. Use a resolução e os intrínsecos `K/D` calibrados, a orientação óptica medida em `T_base_camera` e o limite medido de atraso da imagem. O perfil registra `camera.position_from_lidar_m: [0.0, 0.0, 0.175]` em metros nos eixos frente, esquerda e cima. A câmera e o MID360 têm o mesmo X,Y. A altura de 17,5 cm é a estimativa central da faixa informada de 15 a 20 cm. Ao medir a montagem, atualize esse valor. Perfis anteriores que informam as posições dos dois sensores na base usam a diferença entre elas. O campo `validated: true` registra que essas medidas já foram verificadas. Com o perfil de exemplo, a câmera orienta a busca da parede. A referência física utilizada pelo executor vem das paredes medidas pelo LiDAR no cadastro e na detecção atual. Para usar um perfil medido em outro arquivo, inicie o servidor com `--config-apriltag /caminho/perfil.yaml`.

Ao medir a parede ou identificar a tag, o PC liga a transmissão do Samsung e libera a câmera ao terminar. O mapa e a navegação pelo FAST-LIO funcionam com a câmera ociosa após a identificação. O lançador lê o endereço MJPEG do perfil de rede. Quando o celular retorna HTTP 503 por excesso de clientes, o PC tenta o relay do Samsung em `rtsp://127.0.0.1:9001/samsung`. Para esse caso, informe em `camera.rtsp_latency_bound_s` o limite de atraso medido **incluindo o conversor de vídeo do PC**. O MJPEG direto usa `camera.latency_bound_s`. O relay deve preservar o enquadramento da resolução calibrada. Os endereços podem ser sobrescritos com `ROVER_CAMERA_URL` e `ROVER_CAMERA_RTSP`.

### Preparar o último waypoint com Ir via AUTO

1. No PC, abra o mapa ao vivo com `./mid360/mapa_web/iniciar.sh --navegar` a partir de `~/ardupilot/Rover`. Se ele já estiver aberto, atualize a aba em `http://127.0.0.1:8765`.
2. Mantenha o rover fora de AUTO. Clique em **Escolher destino**, marque o ponto X,Y a até 30 m e clique em **Ir via AUTO**. A tela indica se falta fix GPS, rumo da Cube ou pose contemporânea do FAST-LIO. O preparo também funciona com o rover desarmado.
3. Confirme a substituição dos itens seguintes. A aplicação converte o deslocamento do mapa em latitude e longitude usando a posição global e o rumo da Cube. A altura clicada é ignorada. Enquanto a gravação estiver em andamento, mantenha o modo e aguarde para editar a missão em outro aplicativo.
4. Aguarde **WP … confirmado como próximo e último**. Por exemplo, com WP 2 selecionado na Cube e itens até WP 6, o aplicativo conserva HOME, WP 1 e WP 2. O item 3 passa a definir a velocidade de solo de **0,5 m/s** e o item 4 passa a ser o destino final. A Cube executa esses dois itens ao entrar em AUTO. Em missão vazia, eles ocupam os índices 1 e 2. Para retomar depois de itens anteriores, use `MIS_RESTART=0`.
5. Se quiser conferir a lista no QGroundControl, baixe a missão do veículo. Quando estiver pronto para executar, arme o rover e selecione **AUTO** no rádio ou no QGroundControl. A Cube faz a navegação com os parâmetros de missão. Para interromper a execução em AUTO, selecione **HOLD** ou assuma pelo rádio.

A cópia da missão anterior, incluindo o índice selecionado, fica no PC em `~/MapasRover/missoes/antes-auto-*.waypoints` (ou em `missoes/` na pasta indicada por `--pasta`). Se a transferência for interrompida, leia a missão da Cube e confira o último waypoint e o índice atual antes de entrar em AUTO. A precisão da chegada depende da posição global, do rumo e do raio de aceitação configurado no ArduRover.

Durante esse trecho em AUTO, o serviço `rover-mapa-auto` na Raspberry reduz à metade o limite de giro `ATC_STR_RAT_MAX` lido da Cube. Por exemplo, 10 °/s passam a 5 °/s. Ao confirmar a chegada, sair de AUTO ou desarmar, o serviço restaura o limite anterior. Se o link com a Cube cair enquanto o limite está aplicado, a restauração exige que a comunicação volte. A velocidade indicada é a referência de cruzeiro, e a velocidade medida pode variar durante aceleração, curva e frenagem.

## Fotos de evidência do docking

Ao terminar cada **entrada** pelo mapa X,Y, pelo AprilTag ou pela missão do QGroundControl, a Raspberry pede um quadro à câmera fixa da estação e guarda o JPEG em `~/rover_apriltag/docking-xy/evidencias_docking/`. Cada entrada tem um ID próprio. O arquivo `<id>.jpg` registra chegada confirmada e `<id>-interrompida.jpg` registra uma tentativa interrompida. A saída em ré é uma manobra separada.

No PC, o mapa web em modo de navegação (`--navegar`) também pode capturar a câmera ao observar o término. Ele copia automaticamente as fotos que faltam da Raspberry, inclusive depois de queda do SSH ou de um período com o PC desligado. Para abrir a pasta no PC:

```bash
xdg-open ~/MapasRover/evidencias_docking
```

Com `--pasta`, procure a subpasta `evidencias_docking` no diretório escolhido. A URL padrão é `http://192.168.1.5/docker`. Para usar outra câmera, defina `ROVER_DOCK_CAMERA_URL` no ambiente do aplicativo e do serviço Compose `docking-xy`. Cada leitor tenta até três vezes nos primeiros 20 segundos. Se a câmera estiver indisponível durante essa janela, consulte o log do executor com `docker logs rover-docking-xy` na Raspberry. Imagens históricas dependem de um quadro capturado no momento da manobra.
