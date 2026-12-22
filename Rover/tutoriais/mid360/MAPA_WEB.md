# mapScan · Mapear e explorar o ambiente no navegador

## Localização ao ligar a Raspberry

Mantenha o rover parado até o mapScan indicar **Rover localizado** no mapa selecionado. O serviço `rover-fast-lio` espera cinco varreduras recentes do MID360 com dados da IMU antes de iniciar o estimador. A verificação de partida exige pelo menos dez pares recentes de nuvem e odometria com o mesmo horário. O ajuste da posição no mapa salvo é uma etapa separada. A contagem de pontos estáveis do mapa ao vivo pode ficar zerada nos primeiros 10 s mesmo com a posição já disponível.

Se a Cube corrigir o relógio da Raspberry em mais de um segundo, o Docker reinicia o driver Livox e o FAST-LIO. Aguarde a reconexão automática do mapScan. A origem local é renovada e o mapa salvo permanece disponível. A correção do relógio pela Cube exige que o rover esteja desarmado.

Para conferir a partida, execute na Raspberry com o usuário `rover`. O último comando testa a localização na estação 0 sem dar partida na missão.

```bash
journalctl --user -b -u rover-fast-lio --no-pager -n 55
docker exec rover-mid360-fastlio /opt/rover/Rover/companion/entrypoint.sh python3 /test/verificar.py --docking --seconds 9
docker exec rover-missao-dock /opt/rover/Rover/companion/entrypoint.sh python -u /opt/mapa/missao_tag.py --verificar 0
```

Procure `passed` igual a `true` no teste do fluxo. No teste da estação, `map_pose` indica a posição no mapa e `residual_m` mede o ajuste da nuvem às superfícies observadas. Esse valor por si só não determina a precisão absoluta do rover.

## Abrir no PC

No PC conectado ao rover, mantenha o MID360 parado durante a inicialização e execute:

```bash
cd ~/ardupilot/Rover
./mid360/mapa_web/iniciar.sh
```

O script usa SSH para iniciar o driver e o FAST-LIO na Raspberry e traz as varreduras já alinhadas ao PC. Usa a configuração física existente do MID360 e o domínio ROS 23 local para a ponte. Acesso SSH por chave e instalação do projeto na Pi são pré-requisitos. Para outra Raspberry, ajuste a variável ROVER_REMOTE. Encerre uma ponte de visualização FAST-LIO anterior antes de abrir outra no mesmo domínio.

1. Abra http://127.0.0.1:8765 neste computador. Aguarde aparecer **Ao vivo** e a contagem de pontos crescer.
2. Desloque o rover manualmente pelo ambiente. Em cada varredura, o mapa descarta primeiro os retornos a **menos de 40 cm em X,Y do centro do MID360**, em qualquer altura. A borda de 40 cm é aceita. O círculo acompanha a posição do sensor no instante da leitura. Um ponto observado de fora do círculo continua no mapa quando o rover passa perto dele. O mapa também descarta retornos mais de 20 cm abaixo do centro do MID360, medidos na vertical pela pose sincronizada do sensor. Cada célula de 10 cm precisa receber retornos por **mais de 10 s**. Um intervalo maior que 2 s entre observações reinicia a contagem daquela célula. Um objeto parado por mais de 10 s também pode entrar no mapa. Para remover um retorno antigo, o mapScan exige **cinco varreduras distintas com evidência de espaço livre nos últimos 30 s**. Em cada uma, um feixe deve atravessar a célula a até 4 cm da posição antiga e encontrar uma superfície mais de 20 cm além dela. Uma varredura que cobre outra direção preserva as confirmações recentes. Um retorno que encobre a região ou a reaparição do ponto zera a contagem. Uma perda de sincronismo ou um intervalo maior que 2 s entre varreduras também descarta as confirmações. Regiões sem um retorno mais distante permanecem no mapa. Por exemplo, a parede continua no mapa enquanto uma pessoa bloqueia o LiDAR. Quando a pessoa sai e os feixes voltam a atingir a parede, os pontos deixados por ela podem ser removidos. A limpeza atua na coleta ao vivo, inclusive sobre a cópia de uma referência incorporada. Para atualizar o mapa arquivado e enviá-lo à Raspberry, use **Salvar mapa por ID**. O corte também vale para o PLY salvo e para o mapa acumulado no RViz (`/lio_pi/map_pc`). Confira se paredes permanecem alinhadas ao voltar a um local conhecido. Cada inicialização do estimador define uma origem própria. Quando a pose expira ou o filtro de movimento pausa, **Ao vivo** mantém os pontos acumulados daquela coleta e indica a pausa. O marcador do rover reaparece quando chega uma pose recente.
3. Arraste para girar, use Shift + arrastar para deslocar e a roda para zoom. **Vista superior** mostra a planta. **Enquadrar** ajusta a escala depois que o mapa cresce. A cor representa altura.
4. Em **Escolher destino**, marque na vista superior onde o centro do MID360 deve parar para recarregar. Também pode usar o destino desenhado por **Calibrar parede do dock** com o mesmo ID do AprilTag. Uma marcação manual tem prioridade. Clique em **Salvar mapa por ID** e informe o ID do mapa e depois o ID da tag da estação. Ao salvar novamente com o mesmo número, a Raspberry substitui o mapa daquele ID em modo de navegação. No PC, escolha a revisão pelo ID e pela data em **Visualizar**, ou clique em **Carregar mapa salvo** a partir de **Ao vivo** para abrir a mais recente. As cópias ficam em `~/MapasRover`. Selecione **Ao vivo** para voltar à coleta. A cópia guarda até um milhão de células, e a interface avisa quando esse limite é atingido. A prévia desenha até 45 mil pontos.
5. Para começar outra coleta, selecione **Ao vivo**, clique em **Novo mapa** e confirme. O botão testa o SSH da Raspberry. Se a ponte estiver recebendo nuvem e odometria recentes, ela continua em uso. Se tiver parado, o PC abre uma nova conexão de dados e inicia a coleta quando chegar a primeira varredura sincronizada. Se o SSH falhar, a coleta anterior continua disponível. Restabeleça a rede e clique novamente. O FAST-LIO continua rodando na Raspberry. Para conservar a coleta atual, clique antes em **Salvar mapa por ID**. Os mapas já salvos continuam no seletor. Se houver um destino ativo, clique primeiro em **Cancelar navegação**.
6. Ctrl+C no terminal encerra a coleta no PC. Fechar somente a aba deixa o processo ativo. Para também encerrar o teste FAST-LIO e o driver físico na Raspberry, execute no PC, se esses serviços puderem ser parados:

```bash
cd ~/ardupilot/Rover
ROVER_REMOTE=rover@192.168.0.155 ./mid360/fast_lio_raspberry/parar.sh
```

### Comparar o mapa original e o mapa com filtro de movimento

1. O mapScan inicia com o filtro desmarcado. Para experimentar, antes de iniciar a manobra, abra **Visualizar → Ao vivo** e marque **Usar filtro de movimento no mapa e na navegação**. A coleta experimental começa vazia na primeira ativação. Mantenha uma parede no campo do MID360 por mais de 10 s para aparecerem os primeiros pontos estáveis. A coleta original continua recebendo as mesmas varreduras.
2. Acompanhe a fonte indicada ao lado da caixa. Em GUIDED, o PC combina a pose FAST-LIO com os comandos de avanço e giro publicados pela Raspberry. Em MANUAL ou AUTO, usa as velocidades longitudinal e angular medidas pela Cube como entrada do modelo. Em HOLD ou com a Cube desarmada, usa a indicação de repouso. A aquisição usa o relógio da Raspberry para associar a telemetria à varredura. Na ausência de uma entrada recente, ou se modelo e LiDAR divergirem além do limite, a tela informa o motivo da pausa.
3. A correção desloca e gira cada varredura em torno do centro do MID360 antes de acumular os pontos. Corrige também o percurso e mantém as alturas medidas. A menos de 3 m do destino conhecido, o peso nominal do modelo é 85%. Em coleta livre sem destino conhecido, ou a partir de 3 m, é 20%. Esses pesos são para intervalos de 0,20 s.
4. Desmarque a caixa para voltar à coleta original. Ao marcar novamente na mesma sessão, as células estáveis do ensaio voltam à tela e o filtro retoma com dados recentes. A seleção vale para as abas abertas do mapScan. **Novo mapa** inicia outra coleta na camada selecionada. **Zerar FAST-LIO** troca a origem das duas.
5. **Salvar mapa por ID** salva a camada exibida. Use um ID diferente do da estação para comparar os resultados sem substituir o mapa de docking cadastrado. O JSON da nova revisão identifica a aquisição filtrada com `"motion_filter": true`. Esse campo registra como os pontos foram coletados. Carregar essa revisão mantém a seleção atual da caixa. A coleta experimental roda no PC e pode ser feita com o rádio em MANUAL.

### Localizar o rover no mapa salvo e limpar o percurso

Selecione a revisão em **Visualizar**. Essa passa a ser a referência corrente do mapScan, inclusive nas outras abas abertas. O PC compara a varredura atual com o PLY escolhido. Após duas varreduras compatíveis, a tela indica **Rover no mapa salvo**, as coordenadas e o resíduo do registro. Se houver comunicação e a posição ainda não for reconhecida, o mapa escolhido permanece na área principal. Uma prévia **Ao vivo · posição local** mostra o rover e a coleta em seu próprio referencial. Quando a localização é confirmada, o marcador do rover aparece no mapa salvo. Sem dados recentes, ou em modo offline, o mapa salvo permanece visível e o marcador do rover desaparece.

Quando o FAST-LIO não reconhece a revisão selecionada, o PC consulta o stream do Samsung. Para disponibilizar vídeo, acione **Start Video Capture** no MAVLink. O mapScan precisa reconhecer em duas imagens recentes uma tag com ID, posição na parede e tamanho conhecidos nesse mapa. O marcador passa a indicar a posição estimada do MID360. A tela mostra o ID, o erro de reprojeção em pixels e a situação da calibração. Essa estimativa usa a montagem fixa da câmera e o modelo de rover sobre piso plano. Se o rover estiver parado, a pose visual também fornece uma posição inicial para o FAST-LIO tentar alinhar a nuvem. Com a tag como referência inicial, o mapScan pode registrar uma varredura que cobre apenas parte do mapa. A mensagem **Fix no mapa · AprilTag + FAST-LIO** aparece após três varreduras distintas e consistentes, com pelo menos 100 pares de pontos recíprocos distribuídos no plano e superfícies que restrinjam X e Y. O resíduo mostrado é a distância mediana entre pontos correspondentes. Nesse estado, **Usar como mapa ao vivo** permite continuar a coleta sobre o mapa escolhido. A tag 2 de medição só serve como referência de mapa se sua posição estiver cadastrada.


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
4. Acompanhe a parada no mapScan. **Erro XY** é a distância horizontal do centro do MID360 ao destino. **Erro de rumo** é o ângulo assinado entre a frente do rover e o sentido de entrada P2 → P1 → parede. A Raspberry reduz o avanço conforme a velocidade medida pelo FAST-LIO. Na entrada da estação, a Raspberry corrige o rumo enquanto segue o eixo e corta avanço e giro juntos na frenagem final. Em GUIDED a Cube aplica uma rampa ao PWM dos motores a cada 20 ms nominais. O comando de parada leva as saídas ao neutro.
5. Na **entrada no dock**, a Raspberry freia usando a distância que falta ao longo do eixo. Para confirmar a chegada, a Cube precisa confirmar **HOLD** e o FAST-LIO precisa medir o rover em repouso a **no máximo 5 cm em X,Y** do destino. No mapScan, **Limite de entrada ativo** mostra o valor carregado pelo executor da Raspberry. Se a última manobra usou outro limite, ele aparece como **limite desta tentativa** junto ao erro X,Y registrado. Alterar a tolerância preserva o resultado das tentativas anteriores. A mensagem de docking no QGroundControl também informa o erro de posição e o erro de rumo no eixo.
6. No **QGroundControl**, abra as mensagens do veículo. A Raspberry envia um `STATUSTEXT` de nível `INFO` com XY, rumo e J ao obter uma pose confirmada, a cada 5 s enquanto há medições e no encerramento. `Dock fim` indica chegada confirmada também em HOLD. `Dock interr` acompanha a interrupção com a última medição disponível.
7. Para interromper pela interface, clique em **Cancelar navegação** com a rede disponível. Se o PC perder a rede, use o rádio para sair de GUIDED. Perda de armamento ou de modo encerra a ordem. Quando o registro no mapa ou o sinal local do LiDAR se perdem, o executor zera a velocidade. Na entrada da estação, solicita HOLD e tenta recuperar a localização. Nas ordens X,Y avulsas, encerra a ordem se a localização não voltar em 3 s. Um reinício do executor interrompe a ordem anterior. Para nova tentativa, selecione o ponto na coleta ao vivo e confirme o envio.

Se a confirmação de entrega se perder, reconecte e confira o estado da ordem antes de repetir. Na Raspberry, o comando abaixo mostra o identificador, estado e, durante a navegação, o último erro estimado em metros.

```bash
cat ~/rover_apriltag/docking-xy/status.json
```

O registro usa a origem atual do FAST-LIO como estimativa inicial e requer sobreposição com o mapa enviado. O botão atua sobre a coleta ao vivo. O envio não carrega um mapa antigo dentro do estimador. A visualização de mapas arquivados continua disponível no seletor **Visualizar**.

### Ajuste do ponto de recarga

O cadastro da parede pode incluir `dock_standoff_m`, distância perpendicular do MID360 à parede, e `dock_right_m`, deslocamento para a direita de quem entra na estação. Ambos são em metros. Sem esses campos, a referência do AprilTag fica a 0,40 m da parede e no eixo central. O ajuste desloca P2, P1 e o destino em conjunto, mantendo os três pontos alinhados. A posição medida da parede, a tag e a nuvem permanecem no mesmo lugar.

Em 21/12/2026, o destino da estação 0 foi ajustado em 3 cm à direita e 3 cm à frente no rumo do rover estacionado. Isso corresponde a aproximadamente 37 cm da parede. O arquivo do mapa armazena o resultado no referencial da estação. Carregar o mapa novamente não soma o deslocamento outra vez.

### Cadastrar várias estações e acionar o docking mais próximo

1. Em **Ao vivo**, use **Escolher destino** para marcar o X,Y da recarga. Para cadastrar também o eixo de entrada, pode usar **Calibrar parede do dock** com a câmera no PC e a parede visível ao MID360. Por padrão, a calibração projeta o destino a 40 cm da parede.
2. Clique em **Salvar mapa por ID**. Informe primeiro o **ID do mapa** e depois o **ID do AprilTag da estação**. Por exemplo, salve as estações 7 e 12 em duas operações com o mesmo mapa 40. Repetir um ID de estação atualiza seu destino. Para acrescentar outra estação a um mapa de uma coleta anterior, carregue a revisão mais recente, aguarde a localização, use **Usar como ao vivo** e salve a nova estação.
3. Os destinos ficam no JSON da revisão local em `docking.stations` e no arquivo do mesmo mapa na Raspberry (`~/rover_apriltag/docking-xy/mapas/40.xy` no exemplo). O cadastro antigo de uma única estação continua disponível com seu ID original.
4. No mapScan, com a Cube armada em **GUIDED**, clique em **Docking mais próximo**. A Raspberry registra varreduras recentes do FAST-LIO no mapa ativo e compara as distâncias em X,Y aos pontos de recarga. Em empate exato escolhe o menor ID. Com parede cadastrada, a manobra usa o eixo, P2 e P1. Um destino marcado somente em X,Y permite aproximação direta e parada em HOLD. Para a saída automática alinhada em ré, cadastre a parede da estação.
5. Pelo QGroundControl, coloque **Guided enable** (`MAV_CMD_NAV_GUIDED_ENABLE`, 92, parâmetro 1 igual a 1) como item de entrega da missão. O rover precisa estar armado em **AUTO**. A Raspberry confirma a localização antes de pedir GUIDED e confirma a parada em HOLD no destino. O ID da tag serve como identificação no cadastro. O acionamento funciona com o PC desligado e o vídeo do Samsung parado. A câmera fixa de evidências continua independente.
6. **Start video capture** e **Stop video capture** são opcionais. Um STOP depois do item de docking é aceito pelo observador, mas sua execução pela Cube depende de a missão prosseguir em AUTO após a manobra.

Durante a entrega ao docking, o Lua da Cube bloqueia a troca automática para **STEERING**. A Cube permanece em **AUTO** enquanto a Raspberry confirma a localização e solicita **GUIDED**. Iniciar a missão em HOME ou retomar AUTO em outro índice também exige observar um novo trecho antes de permitir o alinhamento de rumo de um waypoint comum.

### Recuperação automática do item DOCK em AUTO

A Raspberry supervisiona a entrada mesmo com o PC desligado. Se o FAST-LIO não localizar o rover em 20 s, o gerenciador pede a frenagem interna da estação (`ST_STOP`). A Cube permanece em AUTO e confirma o bloqueio com `ST_HELD`. A cada 20 s sem localização, o gerenciador descarta as hipóteses antigas e repete a busca no mesmo mapa. Uma troca de mapa durante a busca invalida a ordem.

Se a Cube perder a confirmação da ExternalNav, o executor zera o comando e pede a frenagem interna após 7 s sem confirmação. Para retomar o trecho, exige novas varreduras estáveis no mapa por pelo menos 1 s e a confirmação `LIO_DOCK=1` da Cube. Se a ponte também perdeu a referência, o [monitor](../../mid360/mapa_web/monitor_docking.py) só permite refazer o alinhamento armado na mesma sessão AUTO de entrada, com freio confirmado, perfil independente da ExternalNav (`LIO_SET=1`), posição local recente e pelo menos 2 s de repouso medido. A retomada preserva a etapa de aproximação e a passagem por P1.

**O rover pode voltar a andar sozinho enquanto permanecer em AUTO.** Para interromper, selecione HOLD ou MANUAL pelo rádio. Desarmar também encerra a sessão. A Cube limita a manobra a 10 minutos contados desde o início do item e interrompe a sessão se perder a comunicação com o executor. Depois de uma interrupção, confira o corredor e a localização antes de iniciar outra missão.

Para acompanhar sem enviar comandos, abra um terminal no PC.

```bash
ssh rover@Rover-1.local 'cd ~/rover_apriltag/telemetria && docker compose logs -f --tail=30 missao-dock docking-xy externalnav'
```

### Recuperação da entrada em HOLD pelo fluxo GUIDED

Ao usar **Docking mais próximo** ou o item **Guided enable** da missão, a própria Raspberry supervisiona a entrada. Se a pose deixar de ser confiável, o executor zera avanço e giro. Após 3 segundos sem uma posição válida durante a aproximação, solicita HOLD e mantém a mesma ordem aberta. No mapScan, acompanhe a etapa **recuperando localização em HOLD**. A mensagem mostra o que o monitor aguarda.

Com o rover parado, o monitor registra as varreduras do FAST-LIO no mapa da ordem. A retomada exige ao menos quatro posições novas e estáveis durante um segundo. Se ainda há trecho para percorrer, o executor volta a GUIDED e aguarda a confirmação da fonte de docking pela Cube. Quando uma varredura válida situa o rover na zona de frenagem final ou além do plano do destino, a ordem termina em HOLD. Novas medições servem para registrar o erro residual. O mapa e o perímetro da estação fornecem a referência também quando a câmera está desligada.

Um HOLD escolhido pelo operador durante o avanço cancela a entrada. Durante o HOLD solicitado pelo executor, use **Cancelar navegação**, selecione **MANUAL** ou desarme para impedir a retomada. Ordens anteriormente encerradas exigem um novo acionamento. A navegação direta para um X,Y avulso e a saída em ré têm seus próprios critérios de interrupção.

### Ler a proteção de entrada no QGroundControl

Na versão Olhe5G do QGroundControl, os dois campos da última linha do painel mostram a configuração de **entrada** na estação. Na grade 4 × 3 do Rover, a atualização substitui os dois Alt (Rel) inferiores, preservando os demais campos. Em uma grade personalizada, selecione os valores `Vehicle → DockAvoidance` e `Vehicle → DockLimit`.

| Campo | Como interpretar |
|---|---|
| Desvio | **Sim** indica planejamento de contorno. **Não** indica entrada direta. A parada frontal por proximidade ainda pode atuar na entrada direta. |
| Limite | Mostra o raio configurado em centímetros, medido no LiDAR. Durante a entrada usa o raio efetivo do executor, que pode aumentar em função da exclusão cadastrada. |
| Limite com **(OFF)** | O executor confirmou P1 e suspendeu a parada por proximidade na aproximação final. Se o rover voltar para antes de P1, a proteção volta a valer. |
| **—** | Sem amostra válida da Raspberry nos últimos três segundos. Não interprete como desvio desligado. |

Fora da entrada, os campos mostram a configuração para a próxima entrada. Eles não descrevem a proteção na saída de ré, o estado de carga ou o parâmetro de desvio da Cube. Para diagnóstico, procure `NAMED_VALUE_INT` com nome `DK_GUARD` no componente MAVLink 195. A Raspberry envia duas amostras por segundo. Os bits 0 a 15 representam o raio em cm, o bit 16 indica contorno e o bit 17 indica suspensão da parada frontal após P1.

### Repetir entrada, espera e saída pelo QGroundControl

Abra [new_docker_10.plan](../../Missions/new_docker_10.plan) em **Plan → Open** e confira a lista de itens. Se o arquivo contiver apenas **Guided enable**, ele solicita uma única entrada. Para programar o ciclo, acrescente os itens 2 a 4 da tabela. O exemplo usa **120 segundos dentro da estação e 15 saltos**, ou seja, **16 entradas e 16 saídas** contando a primeira passagem. Para testar dois ciclos, coloque **1** em *Repeat*.

| Item no QGC | Comando | Configuração e função |
|---|---|---|
| 1 | Guided enable (92) | Enable = On. Entrega da entrada à Raspberry quando o rover está parado, em AUTO e vendo a estação. |
| 2 | Delay (NAV_DELAY, 93) | Edite o primeiro parâmetro para a duração **N** em segundos. A Raspberry conta a partir da chegada confirmada e mantém HOLD durante a espera. |
| 3 | Jump To (177) | Destino = item 1. *Repeat* é o número de retornos adicionais. Na parada 1 m além de P2, a Raspberry pede à Cube que processe esse item uma única vez por saída. |
| 4 | Delay (NAV_DELAY, 93) | Último item, com 1 segundo. A seleção deste item sinaliza à Raspberry que os saltos acabaram. O rover permanece em HOLD 1 m além de P2. |

1. Comece **fora da estação**, parado em uma região que o MID360 consiga localizar no mapa ativo. Confira no QGroundControl que `MIS_RESTART=0`, para a Cube conservar o contador ao retomar AUTO.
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
3. Acompanhe a mudança para **GUIDED**. A Raspberry comanda **ré até P1 (1 m)** e **ré até P2 (3 m)**, medidos a partir do destino de recarga. Depois segue **mais 1 m em ré**, na mesma reta e no sentido de P1 para P2. A parada da saída fica a 4 m do destino de recarga. Na última perna, o executor usa a velocidade de ré medida pelo FAST-LIO e a distância restante para antecipar a frenagem. Envia o comando de parada, solicita **HOLD** e verifica a posição estabilizada antes de confirmar a saída. A saída usa **50 cm de erro X,Y** e **2° de erro de rumo** como referências para um aviso. Mesmo fora dessas referências, a saída termina com sucesso se o rover completou o trajeto até a etapa final, a Cube confirmou a parada e o FAST-LIO confirmou repouso. Em uma missão com o item **UNDOCK**, a Raspberry recebe `ST_HELD` e responde `ST_DONE`. A Cube segue para o próximo item, se houver. Uma saída avulsa termina em HOLD. Intervenção pelo rádio, perda de localização e parada sem confirmação continuam impedindo o avanço. A entrada exige erro X,Y de no máximo **5 cm**.
4. Para interromper a manobra, selecione HOLD ou MANUAL. Para conferir o reconhecimento da estação e acompanhar a etapa no PC, use os comandos abaixo, um por terminal.

```bash
ssh rover@Rover-1.local 'docker logs --tail 20 -f rover-missao-dock'
```

```bash
ssh rover@Rover-1.local 'watch -n 0.5 cat ~/rover_apriltag/docking-xy/status.json'
```

O log do gerenciador indica quando o FAST-LIO confirma o ponto de recarga. Durante a execução, o campo `stage` indica `ré até P1`, `ré até P2` ou `ré até 1 m além de P2`. O estado final é `saída concluída`. Se o rover estiver fora da estação, selecionar AUTO continua acionando a navegação normal da Cube. Se o FAST-LIO perdeu a referência após uma reinicialização, confirme o reconhecimento no log antes de selecionar AUTO.

### Conferir o acesso a P2 sem movimentar o rover

**Prévia no mapScan durante os testes.** No PC, abra [o mapScan em modo de teste](http://127.0.0.1:8765/?teste=p2). A prévia acompanha a opção `DOCK_AVOIDANCE` nos serviços `missao-dock` e `docking-xy` da Raspberry.

**Entrada direta** (`DOCK_AVOIDANCE=0`). O rover segue para P2, passa por P1 e para no destino. Se já estiver no corredor entre P2 e P1, segue para P1. A Raspberry usa o mapa para localização e cobertura do piso. Não cria contornos nem bloqueia a rota por pontos antigos da nuvem. Recusa cruzar a estação para alcançar P2. Até o FAST-LIO confirmar a passagem por P1, o MID360 pode interromper o avanço por proximidade. O teste usa um raio mínimo de **5 cm** e projeta o deslocamento até **7,5 cm** à frente. No eixo, com o raio mínimo, a faixa vai de 5 a 12,5 cm do centro do sensor. A distância é medida a partir do LiDAR e pode ser menor que a distância até a frente do chassi. O piso mapeado precisa cobrir um raio de pelo menos **20 cm**. Essa verificação de proximidade não garante espaço para frear. Confira todo o corredor antes de iniciar e supervisione pelo rádio.

**Último metro da entrada direta.** Na versão com a mudança após P1, o executor informa `proximity_stop_enabled=false` quando duas poses do FAST-LIO confirmam a passagem por P1 a até 5 cm do eixo. A partir desse momento, um retorno próximo do MID360 não freia o rover até o destino. Mantenha o corredor livre e o rádio à mão durante todo o trecho. Continuam valendo a localização, a verificação do piso, a interrupção pelo operador e a frenagem no destino. Se a posição medida voltar para antes de P1, a proteção volta a valer. Cada nova ordem exige sua própria confirmação de passagem. O trecho de saída permanece inalterado.

Para reativar o planejamento, com o rover desarmado em HOLD, ajuste `DOCK_AVOIDANCE=1` no arquivo `~/rover_apriltag/telemetria/.env` da Raspberry. Nesse diretório, execute `docker compose up -d --no-deps --force-recreate docking-xy missao-dock`. Atualize a página e recalcule a prévia. O valor padrão em instalações sem essa opção é 1. A opção só afeta a entrada no dock.

**Com desvio** (`DOCK_AVOIDANCE=1`). Após localizar o rover, a prévia usa Dijkstra na grade do mapa ativo na Raspberry. Considera apenas piso medido, obstáculos salvos e a largura de proteção. Os pontos laranja mostram o acesso a P2 ou à retomada do eixo. O trecho azul tracejado até a recarga aparece quando todo o segmento final tem cobertura e folga. Se a passagem terminar antes, a tela marca o limite e informa a distância restante e o motivo. Se a partida estiver isolada, a prévia mostra apenas as referências. O MID360 verifica a passagem novamente durante a execução. O botão **Enquadrar prévia** traz todos esses pontos para a tela. Na página normal, o link **Prévia de docking (teste)** abre essa visualização.

**Cinza claro indica piso desconhecido e bloqueado.** Durante o levantamento, o mapScan guarda as células de 15 cm onde o MID360 mediu o piso. O fundo escuro mostra essa cobertura. Uma parede, o traço do percurso e o eixo azul da estação não comprovam piso livre. Para navegar, o corredor inteiro precisa ter largura suficiente para o rover.

Mapas anteriores a esta mudança continuam disponíveis para localização e visualização. Para habilitar o docking, cubra com o LiDAR o acesso, o piso dentro da estação e a área de manobra. Verifique em **Vista superior** e use **Salvar mapa por ID** para enviar a revisão com a cobertura à Raspberry. Uma faixa cinza que corte o corredor impede o envio de uma rota por ali.

Use **Recalcular prévia de docking** depois de alterar o cenário. A prévia expira após dois minutos e sai da tela se o rover se mover mais de 35 cm, girar mais de 20° ou perder comunicação. Ao acionar **Docking mais próximo**, a prévia válida da mesma estação continua visível como referência enquanto a Raspberry verifica o acesso. Em **Ao vivo**, o traço rosa mostra os pontos restantes informados pelo executor. Se o acesso a P2 for bloqueado, a tela informa o motivo e deixa a rota de execução em branco. O eixo azul P2–P1–recarga permanece como referência da estação. A consulta funciona com o rover desarmado e o filtro experimental desligado. No mapa salvo, exige localização e a mesma revisão usada pela Raspberry. A missão calcula novamente o caminho no momento da execução. Para voltar à interface normal, abra [mapScan](http://127.0.0.1:8765/).

No PC conectado à rede do rover, verifique a estação cadastrada com o ID desejado (no exemplo, 0).

```bash
ssh rover@Rover-1.local 'docker exec rover-missao-dock /opt/rover/Rover/companion/entrypoint.sh python /opt/mapa/missao_tag.py --planejar-p2 0'
```

A prévia informa a pose, o P2 original e os pontos de passagem em `via_p2`, em metros no referencial FAST-LIO atual. Com o desvio habilitado, a Raspberry trata três situações.

- **P2 acessível.** A Raspberry procura a interceptação direta livre mais próxima no eixo, de P2 até 45 cm antes de P1. Quando esse acesso direto está bloqueado, calcula o contorno até P2 ou uma retomada livre.
- **P2 ocupado, eixo livre mais adiante.** A Raspberry escolhe um ponto alcançável no eixo entre P2 e P1, informado em `p2_rejoin`. Verifica o trecho desse ponto até P1 no mapa e, perto do ponto, confirma os próximos 40 cm com o MID360. Após o contorno, o rover se alinha nesse ponto e retoma o seguimento do eixo até o destino. O cadastro da estação conserva o P2 original.
- **P2 e retomada indisponíveis.** Se houver um ponto livre alcançável a até 1,50 m de P2, a prévia indica `p2_staging: true` e a rota termina nesse ponto de espera. O rover para ali e reavalia a cada varredura. Pode retomar tanto por P2 quanto por um ponto alternativo assim que houver folga. Se nem o próximo trecho puder ser validado, o executor zera a velocidade e tenta replanejar. Quatro segundos de bloqueio contínuo com varreduras válidas interrompem a aproximação.

Durante a entrada, o alvo de direção fica de 12 a 25 cm à frente da projeção do rover sobre o eixo. O alvo fica mais próximo quando o desvio lateral aumenta. A etapa **seguir eixo até P1** só termina quando duas poses recentes do FAST-LIO confirmam que o centro do MID360 cruzou o plano de P1 no sentido do dock a até **5 cm do eixo**. O mapScan mostra o erro lateral medido nessa passagem. Se a passagem não for confirmada, a entrada é interrompida. Uma nova ordem iniciada no corredor depois de P1 exige sair da estação para voltar a entrar. Depois de P1, o rover acompanha o eixo até a recarga e confirma a parada em HOLD.

O seguidor reduz gradualmente a correção lateral quando faltam de 65 a 20 cm para o destino. Nos **20 cm finais**, o comando de giro usa o rumo do eixo. Isso reduz as guinadas que surgiam quando poucos milímetros de erro lateral mudavam muito a direção para o ponto final. A distância continua determinando a frenagem. Para repetir o ensaio numérico de 240 entradas, execute no PC, a partir de `~/ardupilot/Rover`, `python3 mid360/mapa_web/ensaio_alinhamento.py`. O ensaio usa poses simuladas e não se conecta ao rover.

Com o desvio habilitado, o acesso estima a inclinação do piso com os retornos baixos distribuídos ao redor do MID360. Na região próxima encoberta pela montagem, o piso cadastrado conta quando há leituras recentes de chão adjacente. Retornos acima ou abaixo do plano podem bloquear o acesso. No eixo final, a cobertura é verificada pela distância entre o segmento percorrido e as células desconhecidas, considerando o raio do rover. Um retorno do mapa dentro desse raio também impede completar o eixo. A prévia e a entrada no dock usam um raio mínimo de **5 cm para obstáculos** e de **20 cm para a cobertura do piso**, no plano horizontal e centrado no MID360. Se a máscara da estrutura cadastrada no mapa tiver raio maior, prevalece a máscara. A saída e o deslocamento direto continuam com o mínimo de 30 cm. A distância padrão de recarga é de 40 cm da parede e pode ter ajuste por estação. Antes de operar, confira se o raio efetivo cobre a estrutura física do rover. A grade acrescenta margem ao verificar o piso e os obstáculos. A prévia informa o raio de proteção efetivo. O círculo da coleta ao vivo indica o raio configurado para o mapeamento. Cinco varreduras distintas com raios que atravessam a posição de um retorno antigo perto de P2 podem liberar essa posição para a manobra atual. Um obstáculo à frente que oculte o local impede essa liberação. O mapScan mostra o trajeto planejado na coleta correspondente. O QGroundControl continua usando o mesmo comando de docking.

### Medir a zona morta do giro em P2

Com o rover parado no piso a caracterizar, confira a área de giro e mantenha o rádio à mão. Interrompa a missão e selecione GUIDED com o rover armado. Execute no terminal do PC enquanto acompanha o veículo.

```bash
ssh rover@Rover-1.local 'docker exec rover-docking-xy /opt/rover/Rover/companion/entrypoint.sh python -u /opt/mapa/medir_giro_p2.py --executar'
```

O teste pede avanço zero e aplica pulsos de giro a partir do repouso em cada sentido. Cada tentativa dura até 2,5 s. Para contar como partida, o FAST-LIO precisa medir ao menos 0,8° de giro e a IMU da Cube precisa confirmar pelo menos 0,65° integrados e um pico de 1°/s no sentido pedido. O ensaio repete o primeiro comando que atende aos critérios e testa uma margem de 15% duas vezes, respeitando o teto de 0,225 rad/s (12,89°/s). A Cube retorna a HOLD ao concluir. Para refinar um sentido com pulsos de até 4 s, acrescente `--refinar esquerda` ou `--refinar direita`.

O perfil do rover fica em `/data/giro_p2.json` no container `rover-docking-xy`. O executor lê o perfil ao iniciar cada entrada. Na Raspberry do rover, o comando de partida em P2 é de **20°/s para a esquerda e para a direita**, com avanço zero e pulso de até **2,5 s**. Esse valor foi escolhido pelo operador. O ensaio físico anterior alcançou 12,89°/s. Quando o mínimo configurado supera o limite do controle proporcional (12,89°/s), o alinhamento em P2 usa pulsos em toda a faixa de erro de rumo, partindo com o rover praticamente parado. O controlador interrompe o pulso ao prever a chegada ao eixo, medir 1,4° de correção, atingir 4°/s ou esgotar a duração calibrada. Durante a pausa de 1,3 s, o FAST-LIO mede o giro pela odometria. Se o pulso e a pausa produzirem menos de 0,4° e ainda faltar correção no mesmo sentido, a próxima tentativa sobe de 20 para 22 e depois para 24°/s. O rumo absoluto para a passagem continua sendo o registrado no mapa. O início do seguimento do eixo em P2 aceita erro de rumo de até 10° durante pelo menos 0,5 s. A geometria do piso e a carga do veículo podem alterar a resposta.

### Segundo filtro de pose nas manobras da Raspberry

Por padrão, nas ordens X,Y, na entrada e na saída do dock, o executor `rover-docking-xy` dirige pela pose do MID360 medida pelo FAST-LIO e registrada no mapa da ordem. Isso também vale para missões iniciadas pelo QGroundControl com o PC desligado.

Ao marcar a caixa no mapScan, o PC transmite a seleção à Raspberry a cada 0,5 s. Nas ordens de X,Y avulso e na saída, a seleção permite combinar a pose registrada com o modelo descrito abaixo. A entrada na estação usa exclusivamente a medição FAST-LIO registrada, inclusive quando o filtro experimental está marcado para a coleta do mapa. Ao desmarcar a caixa, ou após 2 s sem receber a seleção, o executor descarta a previsão e volta a usar a medição. A confirmação em HOLD sempre usa a medição registrada.

A previsão usa os setpoints de avanço e giro enviados pelo executor ao MAVROS em GUIDED, com o instante de publicação. Um modelo de primeira ordem estima a resposta de velocidade longitudinal e angular. A cinemática planar integra essas velocidades em X, Y e rumo, inclusive na ré. Os valores iniciais das constantes de tempo são **0,45 s** para o avanço e **0,35 s** para o giro. São aproximações da resposta do conjunto Cube, motores e piso. A identificação física desses parâmetros requer comparar comandos e deslocamento medido em um ambiente com localização estável.

| Distância horizontal prevista ao destino final da ordem | Previsão pelo modelo | Medição LiDAR no mapa |
|---|---:|---:|
| Menos de 3 m | 85% | 15% |
| 3 m ou mais | 20% | 80% |

Os percentuais correspondem a um intervalo de 0,20 s. O ganho é ajustado ao tempo real entre medições. Cada correção exige uma varredura recente e aceita no mapa. Divergências superiores a 12 cm ou 10° entre previsão e medição suspendem o comando, assim como um deslocamento superior a 8 cm ou 6° em relação à referência de repouso após o modelo estabilizar com comando zero. A confirmação de chegada também exige uma janela estável da posição medida pelo LiDAR e uma nova verificação após HOLD. O modelo não fornece uma referência absoluta para recuperar um FAST-LIO que perdeu o mapa.

No arquivo `~/rover_apriltag/docking-xy/status.json`, `fast_lio_pose` é a leitura original convertida para os eixos do mapScan, `registered_pose` é a medição registrada no mapa e `pose` é a posição usada pelo executor. Quando `motion_filter_active` é `false`, `pose` é igual a `registered_pose` e `model_weight` é zero. Com o filtro ativo, `model_weight` indica o peso efetivo da previsão e `model_innovation_m` registra a diferença horizontal antes da fusão.

### Eixo de entrada e distância ao Home

Ao abrir o mapa ativo, a Raspberry transforma a parede e o destino para a sessão FAST-LIO atual. O eixo horizontal é perpendicular à parede e passa pelo centro dela. P2 fica a **3 m do destino** e P1 marca **1 m** na mesma reta. O botão **Ir até o AprilTag** e a missão pelo QGroundControl usam a mesma geometria.

1. **Interceptar o eixo.** A Raspberry procura a entrada direta livre mais próxima no segmento anterior a P1. Se houver obstáculo, usa os pontos de passagem do planejador. Ao chegar a P2 ou à retomada escolhida, alinha o rumo à estação. Se já começa dentro do corredor entre P2 e P1, pode iniciar a interceptação diretamente. O mapScan mostra o alvo de direção no eixo.
2. **Passar por P1.** O FAST-LIO mede o cruzamento no sentido de entrada. A Raspberry interpola entre duas posições consecutivas e registra o erro lateral em `p1_error_cm`. Com erro de até 5 cm, libera o trecho final. A confirmação aparece em `p1_confirmed` e no mapScan. A velocidade máxima alinhada é 12 cm/s, sujeita à folga, ao erro de direção e à frenagem perto do destino.
3. **Parada.** O destino padrão fica a 40 cm da parede, medidos pelo centro do MID360. O ajuste da estação prevalece sobre esse valor. A Raspberry limita a velocidade pela distância disponível, reservando 6 mm antes do plano do destino, 0,85 s de atraso e desaceleração de 0,20 m/s². Solicita HOLD ao entrar no raio de 1,2 cm, ao atingir a margem do plano ou quando o avanço praticamente cessa dentro de 1,4 cm com erro de direção de até 3°. Só registra sucesso após pelo menos 1 s de medições estáveis em HOLD, todas dentro de **5 cm em X,Y no mapa**. Se o rover ficar em repouso fora do raio e ainda houver espaço à frente, a Raspberry revalida a pose e pode fazer uma nova aproximação. Se o plano já foi atingido, se a segunda tentativa falhar ou se o LiDAR não confirmar o repouso em até 8 s após HOLD, a ordem é interrompida. O erro físico também depende da precisão do registro do LiDAR no mapa.

### ExternalNav na Cube e prioridade do GPS

O serviço Docker `externalnav` na Raspberry lê `/lio_pi/odometry` no domínio ROS 21 e usa o MAVROS do domínio 20 para enviar `VISION_POSITION_ESTIMATE` e `VISION_SPEED_ESTIMATE`. A velocidade vem da variação das posições do FAST-LIO ao longo de até 0,65 s. O registro no mapa da estação fica no executor de docking. A Cube recebe a odometria contínua no seu referencial local NED. Trocar o mapa no PC preserva a continuidade dessa odometria.

| Situação | LIO_SET no QGroundControl | Posição horizontal da Cube | Velocidade horizontal | Rumo |
|---|---:|---|---|---|
| Navegação com GPS e FAST-LIO disponíveis | 3 | GPS selecionado pela Cube | Derivada do FAST-LIO | Bússola |
| Docking confirmado, ou navegação com FAST-LIO disponível e GPS sem fix 3D | 2 | FAST-LIO | Derivada do FAST-LIO | FAST-LIO |
| Inicialização ou FAST-LIO indisponível na navegação comum | 1 | GPS | GPS | Bússola |

A placa combina as fontes com sua IMU. A altitude continua barométrica. No docking, a ordem da missão e o botão da interface continuam os mesmos. O executor solicita o perfil 2 em GUIDED e só libera avanço quando a Cube devolve `LIO_DOCK=1`. Durante a entrada, a perda da confirmação zera os comandos e leva à recuperação em HOLD se persistir. O encerramento das solicitações por 3 s, uma mudança de modo ou o desarmamento devolvem a seleção à lógica normal. Com ambas as fontes indisponíveis, o perfil 1 sozinho não fornece localização válida.

**Conferência no QGroundControl.** Abra o inspetor MAVLink e acompanhe `NAMED_VALUE_FLOAT` pelos nomes `LIO_SET` e `LIO_DOCK`. `LIO_SET=2` também pode indicar GPS indisponível na navegação comum. O valor `LIO_DOCK=1` confirma que a Cube recebeu o pedido específico do executor. O bit de visão em `SYS_STATUS.onboard_control_sensors_health` indica recepção recente. No computador, consulte o serviço na Raspberry com

```bash
ssh rover@Rover-1.local 'cd ~/rover_apriltag/telemetria && docker compose logs --tail=20 externalnav'
```

**EKF failsafe durante a entrada.** O firmware adaptado do Rover oferece a ação `FS_EKF_ACTION=3`. Com a entrada em GUIDED, a Cube pode manter o movimento durante um alerta do EKF enquanto recebe a pose do FAST-LIO, a confirmação do registro no mapa e os comandos recentes de avanço e giro. A Raspberry envia `DOCK_FIX` a cada nova varredura aceita, depois que a Cube confirma `LIO_DOCK=1`. A idade máxima da medição e do comando é 550 ms. A exceção requer o conjunto 2 do EKF3, odometria externa saudável, atitude válida, avanço de até 0,125 m/s e giro de até 0,46 rad/s.

O QGroundControl continua mostrando **EKF failsafe**. A mensagem **Dock: EKF failsafe, following FAST-LIO** identifica quando a exceção foi aceita. Se a confirmação expirar durante a falha, a Cube volta a HOLD. Em AUTO, na saída em ré e nas demais manobras dependentes de posição, a ação 3 aplica o HOLD habitual. Na frenagem final, a Raspberry solicita HOLD, verifica o modo na Cube e registra as medições de repouso disponíveis. Para voltar ao comportamento anterior no firmware adaptado, ajuste `FS_EKF_ACTION=1` com o rover desarmado. A versão oficial Rover 4.5.4 oferece as ações 0, 1 e 2.

**Montagem e partida.** Em `~/rover_apriltag/telemetria/.env` na Raspberry, `LIO_LIDAR_FROM_BASE_FLU_M="0.05 0 0"` é a posição aproximada do **centro do MID360** em relação à Cube, em metros, nos eixos frente, esquerda e cima. O X do sensor aponta para a frente e a montagem é invertida. A ponte desconta a distância entre o centro do LiDAR e a IMU interna a partir de `extrinsic_T` do FAST-LIO. A referência de altura zero é provisória. Para atualizar a montagem, meça fisicamente as três componentes e recrie apenas o serviço com `docker compose up -d externalnav` na pasta `~/rover_apriltag/telemetria`. Mantenha o rover parado e desarmado no início, com pose local e atitude válidas na Cube. A ponte alinha os referenciais uma vez e exige novo alinhamento após uma descontinuidade relevante. O GPS só dá posição absoluta quando tem fix. O FAST-LIO continua sujeito a deriva.

**Instalação em outra Cube.** Guarde os parâmetros originais. O perfil `Rover/companion/cube/fastlio-source.param` destina-se ao Rover com EKF3 e conjunto 1 já configurado para GPS e bússola. Carregue o perfil na placa desarmada, copie `Rover/companion/cube/fastlio-source.lua` para `APM/scripts/` do cartão e reinicie a Cube para ativar `VISO_TYPE=1`. O seletor usa a função auxiliar de scripting 307, que deve estar livre no rádio e nos outros scripts. Na Raspberry, habilite `LIO_DOCK_GATE=1` em `~/rover_apriltag/telemetria/.env` e execute `docker compose up -d externalnav docking-xy` nessa pasta. Antes de armar, confira a frequência dos dados e o perfil indicado pela placa. [Referência de navegação externa do ArduPilot](https://ardupilot.org/dev/docs/mavlink-nongps-position-estimation.html).

Ao salvar por ID, o JSON que acompanha o PLY no PC e o arquivo .xy na Raspberry guardam a sequência em `approach_points` (3 m, 1 m, recarga) e o destino em `goal`, em coordenadas X,Y do mapa. Sem parede calibrada, ambos guardam apenas a recarga. Mapas anteriores com parede continuam calculando a aproximação ao serem abertos.

Depois de assumir GUIDED e confirmar a localização, a Raspberry envia o destino final como **Home da Cube**. Ela usa as coordenadas WGS84 cadastradas ou, se faltarem, projeta o destino com posição global, rumo da Cube e pose FAST-LIO contemporâneos. A altitude usada é a altitude atual da Cube sobre o nível médio do mar. O aplicativo exibe a confirmação recebida em `HOME_POSITION`. **RTL passa a usar esse novo Home.** No QGroundControl, acompanhe a distância ao Home na tela Fly. Essa distância depende da estimativa geográfica da Cube. O campo **erro X,Y** do aplicativo mede a distância horizontal ao destino final pelo FAST-LIO, inclusive durante o trecho até o ponto de 3 m. Sem referência geográfica utilizável, o docking prossegue em X,Y e a Cube conserva o Home anterior.

No MAVROS da Raspberry, `/mavros/global_position/raw/receiver` identifica o receptor selecionado (1 ou 2). A seleção compara amostras recentes por tipo de fix, precisão horizontal informada, HDOP e satélites visíveis. `/mavros/global_position/raw/satellites` acompanha essa seleção. A posição global vem do estimador da Cube. O QGroundControl recebe também as mensagens MAVLink originais dos dois receptores, com a identificação física de cada GPS.

Para interromper a aproximação, mude para MANUAL pelo rádio ou pelo QGroundControl. Para repetir uma missão interrompida com apenas **HOME + Guided enable**, posicione o rover **fora da estação**, parado e com a nuvem do FAST-LIO atual. Com o gerenciador ligado e o MAVROS conectado, selecione **HOLD**, aguarde a confirmação desse modo pela Cube e então selecione **AUTO** com o rover armado. A Raspberry repete a localização no mapa e a seleção por distância antes de entregar uma nova ordem. **Dentro da estação**, se o FAST-LIO confirmar o ponto de recarga, a mesma transição solicita a **saída em ré**. Em missões com waypoint de aproximação também é possível recomeçar por esse waypoint.

Depois que o item foi atendido, manter AUTO, reiniciar o gerenciador ou recuperar a conexão já em AUTO conserva o bloqueio contra repetição. O log informa quando o item já foi atendido. Missões já gravadas com `NAV_SCRIPT_TIME` (42702), subcomando 42 e ID explícito em `arg1` também acionam o docking.

Na Raspberry, com o rover parado e o FAST-LIO ativo, confira a identificação e o registro no mapa local antes de executar a missão. O resultado informa a pose do MID360, o destino, a distância ao destino selecionado e o ID da estação. A Cube pode ficar em MANUAL durante o diagnóstico.

```bash
docker exec rover-missao-dock /opt/rover/Rover/companion/entrypoint.sh python /opt/mapa/missao_tag.py --verificar 0
docker logs --tail 20 rover-missao-dock
cat ~/rover_apriltag/docking-xy/status.json
```

No diagnóstico, `map_pose` contém X,Y,Z em metros e rumo em radianos no mapa salvo. `pose` usa a origem da sessão atual do FAST-LIO. `residual_m` é a mediana da distância entre pontos correspondentes. O campo `source` indica como a Raspberry localizou o rover. `fast_lio` indica registro direto da varredura no mapa. Se faltar cobertura, a Raspberry também tenta ler o MJPEG do Samsung. Mantenha a câmera transmitindo e o rover parado por pelo menos um segundo, com uma tag cadastrada visível. Duas imagens compatíveis fornecem a pose inicial. Três varreduras distintas precisam confirmá-la. Nesse caso, o resultado é `apriltag_lidar`. A navegação prossegue usando a nuvem e a odometria. A tag pequena usada para medir a distância final só serve como referência de localização se também tiver uma posição cadastrada.

Em locais com paredes ou baias repetidas, a busca compara quanto de cada região observada coincide com o mapa. Pontos sem correspondência também entram na comparação. No PC, as células medidas da coleta ao vivo ajudam a distinguir as posições candidatas. Na missão, a Raspberry faz a comparação diretamente com varreduras do MID360, inclusive com o PC desligado. Uma segunda varredura distinta precisa confirmar a posição escolhida. Se as alternativas continuarem equivalentes, o diagnóstico informa “Localização ambígua”. Uma vista de uma quina diferente ou de uma tag cadastrada ajuda a resolver esse caso.

Se aparecer uma idade elevada para a nuvem, confira a data da Pi e os logs de `rover-mid360-fastlio`. No perfil da Raspberry, um salto do relógio do sistema superior a um segundo encerra o estimador. O Docker inicia uma nova sessão, com uma nova origem de odometria. O mapa de docking gravado conserva suas coordenadas e precisa ser localizado novamente.

A exatidão do centro vertical depende da cobertura da altura real da parede. Compare o contorno verde com o dock antes de usar o ponto. Calibrar a parede registra a estação no mapa atual e mantém os valores de calibração óptica do Samsung.

O perfil no PC é `Rover/companion/config/docking_apriltag.yaml`. Use a resolução e os intrínsecos `K/D` calibrados, a orientação óptica medida em `T_base_camera` e o limite medido de atraso da imagem. O perfil registra `camera.position_from_lidar_m: [0.0, 0.0, 0.175]` em metros nos eixos frente, esquerda e cima. A câmera e o MID360 têm o mesmo X,Y. A altura de 17,5 cm é a estimativa central da faixa informada de 15 a 20 cm. Ao medir a montagem, atualize esse valor. Perfis anteriores que informam as posições dos dois sensores na base usam a diferença entre elas. O campo `validated: true` registra que essas medidas já foram verificadas. Com o perfil de exemplo, a câmera orienta a calibração da parede no PC. A referência física utilizada pelo executor vem das paredes medidas pelo LiDAR durante o cadastro. Para usar um perfil medido em outro arquivo, inicie o servidor com `--config-apriltag /caminho/perfil.yaml`.

Antes de medir a parede ou identificar a tag, execute **Start video capture** no MAVLink. Ao terminar, execute **Stop video capture**. O PC lê o MJPEG durante a captura. O mapa e a navegação pelo FAST-LIO funcionam com a câmera ociosa após a identificação. O lançador lê o endereço MJPEG do perfil de rede. Quando o celular retorna HTTP 503 por excesso de clientes, o PC tenta o relay do Samsung em `rtsp://127.0.0.1:9001/samsung`. Para esse caso, informe em `camera.rtsp_latency_bound_s` o limite de atraso medido **incluindo o conversor de vídeo do PC**. O MJPEG direto usa `camera.latency_bound_s`. O relay deve preservar o enquadramento da resolução calibrada. Os endereços podem ser sobrescritos com `ROVER_CAMERA_URL` e `ROVER_CAMERA_RTSP`.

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

### Várias tags na imagem e medição da parada

Ao calibrar a parede, o mapScan prioriza as tags de estação salvas no mapa atual. Entre várias candidatas de mesma prioridade, usa a que ocupa maior área na imagem. Quando aparece uma só tag, usa essa detecção. A medição da parada sempre usa a tag auxiliar **tag36h11 ID 2**.

Ao concluir uma entrada e confirmar repouso em **HOLD** pelo FAST-LIO, a Raspberry procura a **tag 2 de 5 cm** na imagem do Samsung. Mantenha a captura de vídeo ligada até a conclusão. A distância em metros é medida do centro óptico da câmera ao centro da tag. A Raspberry usa a mediana por coordenada de três imagens recentes cujas posições 3D concordam dentro de 1 cm. Na parada final, também tenta registrar essa medida se o FAST-LIO confirmar repouso fora da tolerância e encerrar a manobra. O resultado é uma estimativa enquanto os intrínsecos da câmera não forem calibrados para aquela resolução.

Cada entrada concluída gera uma linha JSON em `~/rover_apriltag/docking-xy/evidencias_docking/logsdedocking.txt` na Raspberry, com hora UTC, fonte da hora, ordem, estação, posição da tag e estado da calibração. No referencial óptico da câmera, `x_m` cresce para a direita, `y_m` para baixo e `z_m` para a frente. Os três valores em metros têm sinal. `distancia_m` é a norma do vetor 3D antes do arredondamento. Quando a medição falha, os quatro campos ficam nulos. A hora vem da Cube quando disponível, com o relógio da Raspberry como alternativa. Se a câmera estiver desligada, a tag estiver fora de vista ou o HOLD terminar antes da medição, o registro contém `distancia_m: null` e o motivo. O sincronizador de evidências copia o arquivo para o PC. Para acompanhar as próximas chegadas no PC:

```bash
tail -F ~/MapasRover/evidencias_docking/logsdedocking.txt
```

### Ensaio de confiabilidade de 20 ciclos

Comece em HOLD, com a Cube armada, a captura de vídeo do Samsung ligada e a estação confirmada no mapa. Reserve o corredor até 1 m além de P2. Acompanhe pelo rádio. A rotina usa a Raspberry para executar cada entrada e saída em GUIDED. Para interromper o ensaio pelo rádio, selecione MANUAL ou desarme. O relatório separa os ciclos físicos das entradas precisas (erro X,Y de até 5 cm). Uma parada estável fora da tolerância pode contar como manobra física. Para a saída, a Raspberry reconfirma que está dentro da estação e alinhada. Após a saída confirmada, o ensaio continua mesmo que o erro X,Y supere 50 cm. O aviso fica no registro da etapa. Reserve espaço para a frenagem além do alvo da ré. Perda de localização ou intervenção do operador interrompe o ensaio. A distância da câmera à tag 2 é uma medição independente.

No PC, dentro de `~/ardupilot/Rover`, com o mapScan e o sincronizador de fotos ativos, use um identificador novo para cada ensaio. O exemplo parte de dentro da estação 0. A primeira ré aparece como preparação e os 20 ciclos seguintes contam uma entrada e uma saída cada. Se o rover já partir de fora, use `--partida fora`. Ele pode partir de posições diferentes. A Raspberry localiza o rover no mapa e inicia a aproximação sem exigir coincidência com P2.

```bash
cd ~/ardupilot/Rover
ensaio=$(date +%Y%m%d-%H%M%S)
ssh rover@Rover-1.local "docker exec -d rover-docking-xy /opt/rover/Rover/companion/entrypoint.sh python -u /opt/mapa/ensaio_docking.py --ensaio $ensaio --estacao 0 --partida dentro"
/usr/bin/python3 mid360/mapa_web/relatorio_ensaio.py "$HOME/MapasRover/evidencias_docking/ensaio-$ensaio.json" --acompanhar
```

O PC mantém o relatório `ensaio-ID.html` na mesma pasta do manifesto. Abra o HTML no navegador e recarregue a página para acompanhar. Para recalcular depois, execute o último comando sem `--acompanhar`. O relatório incorpora os JPEGs, os valores X/Y/Z e a distância da tag, o erro XY no mapa e os resultados de cada etapa, identificados pela ordem. Uma tentativa interrompida permanece no relatório. A preparação e as etapas pendentes ficam fora da taxa de entradas concluídas.

As fotos da câmera da estação e do Samsung usam os nomes `ORDEM.jpg` e `ORDEM-samsung.jpg`. A Raspberry obtém os dois quadros em paralelo no fim da manobra e mantém cópias para sincronização com o PC. Na rede atual os fluxos são `http://192.168.1.5/docker` e `http://192.168.1.161:8080/stream.mjpg`. Capturas interrompidas recebem o sufixo `-interrompida` antes do identificador da câmera.
