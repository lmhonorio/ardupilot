# DOCK, CHARGE e UNDOCK no QGroundControl Rover

Para integrar esses itens a outra IHM, consulte o [guia do desenvolvedor](INTEGRACAO_MISSAO_EXTERNA.md) ou a [versão em PDF](INTEGRACAO_MISSAO_EXTERNA.pdf).

A versão de Linux inclui três modos no seletor do veículo e um item de estação no planejador. O firmware da Cube coordena cada ação. A Raspberry executa a localização e a trajetória usando o mapa salvo e o FAST-LIO. O PC pode fechar o planejador depois do envio se os requisitos de supervisão e os failsafes da instalação permitirem.

**Situação em 18/12/2026.** A Cube Orange+ da Rover-1 recebeu o firmware de estação. Na verificação após a atualização, a Cube informou `ST_ENABLE=1`, desarmada em HOLD. A Raspberry estava configurada para entrada direta, com limite de 5 cm até P1 e parada frontal desligada depois da passagem confirmada. Confira o espaço livre e a configuração do veículo antes de cada ensaio. [Proteção e limites no mapScan](../mid360/MAPA_WEB.md)

## Montar a missão no Linux

A interface com indicadores de etapa, recarga e desvio está no [Olhe5G-QGC Rover, branch rover-estacao](https://github.com/Grin-UFJF/qgroundcontrol-herelink/tree/rover-estacao). Feche outras versões que utilizam o mesmo link MAVLink. No PC com a instalação pronta, selecione **Olhe5G-QGC Rover (Herelink)** no menu ou rode

```bash
cd ~/qgroundcontrol-herelink
./rover/abrir.sh
```

1. No planejamento offline, selecione firmware **ArduPilot** e veículo **Rover**. Com o rover conectado, confira se esse é o veículo ativo.
2. Abra [ciclo_tempo.plan](../../estacao/ciclo_tempo.plan) para conhecer a sequência. Para criar os itens manualmente, adicione um item simples, abra o seletor de comando e escolha **Estação → Estação de recarga**.
3. Escolha **DOCK**. Use ID `-1` para a estação mais próxima no mapa ativo ou indique o ID salvo da estação. O ID identifica o cadastro. A manobra usa a localização no mapa, sem exigir leitura visual da tag no início.
4. Adicione outro item de estação. Selecione **CHARGE (s)** e digite de 1 a 65504 segundos inteiros, ou **CHARGE (V)** e digite a tensão total da bateria de 1 a 100 V com até duas casas decimais. Cada etapa guarda seu próprio valor. Ao mudar a unidade, preencha novamente o campo. O zero é inválido. Não altere o campo avançado de protocolo.
5. Adicione **UNDOCK** com `-1` para a estação atual ou o ID exato. Em seguida, adicione os waypoints da próxima inspeção, se houver. Para terminar dentro da estação, encerre o plano após DOCK ou CHARGE.
6. Salve, envie para a Cube e baixe de volta para conferir a ordem, o ID, o valor e a unidade. Confirme que o corredor está livre. Arme pelo procedimento normal e inicie a missão em **AUTO**. Para cancelar, selecione **HOLD** ou assuma em **MANUAL** pelo rádio.

O fluxo típico é **AUTO → DOCK → CHARGE → UNDOCK → próximo waypoint → HOLD**. Durante os três itens, o seletor continua em AUTO. A Cube espera a confirmação da etapa antes de avançar. O Olhe5G-QGC Rover mostra **AUTO · DOCKING**, **AUTO · CHARGING** ou **AUTO · UNDOCKING** conforme as mensagens da Cube. Sem atualização por 1,2 s, a indicação de etapa desaparece. Antes de carregar, **Recarga** e **Parâmetro** mostram o critério planejado e a meta em segundos ou volts. Usar “Set Flight Mode” como item de missão tiraria a missão de AUTO. Os comandos de estação resolvem esse problema.

### O que aparece em Parâmetro durante CHARGING

| Critério | Leitura no painel |
| --- | --- |
| **Tempo** | Para uma espera de 60 s, o campo mostra 60 s, 59 s e assim por diante. A contagem começa após a confirmação da estação. O zero aparece quando a Cube confirma a conclusão e permanece visível por 1,5 s mesmo que a saída comece logo em seguida. |
| **Tensão** | O campo mostra a tensão medida da bateria 1, por exemplo 21,91 V. A meta programada continua na missão. A Cube confirma o critério depois de 5 s contínuos no limite ou acima dele. |

A Cube repete a meta em `ST_TIME` ou `ST_VOLTS`. O QGC usa os informes de progresso `CHARGE` recebidos por `STATUSTEXT` a cada 10 s para atualizar a referência do relógio local. Se a Cube reiniciar a espera, a contagem se ajusta no próximo informe. Ao conectar no meio de uma carga por tempo, aguarde o primeiro informe para ver o tempo restante. O painel mostra **—** após 12,5 s sem progresso confirmado ou 2,5 s sem leitura válida de `BATTERY_STATUS` da bateria de ID 0. O painel apenas acompanha a operação. A decisão de avançar na missão é da Cube.

### LiDAR na quinta coluna do painel

| Indicador | Como interpretar |
| --- | --- |
| **FAST-LIO** | Frequência de novas poses recebidas pela Raspberry em `/lio_pi/odometry`, calculada nos últimos 3 s. A 5 Hz chega uma pose a cada 200 ms, em média. |
| **Idade LIO** | Tempo entre a medição e o envio da telemetria pela Raspberry, em milissegundos. Exclui o percurso do Wi-Fi até o PC. |
| **Fonte EKF** | Perfil selecionado pela Cube. **GPS** usa posição e velocidade do GPS. **GPS+LIO** combina posição GPS com velocidade do FAST-LIO. **LiDAR** usa posição horizontal, velocidade e rumo do FAST-LIO. |

O serviço `painel-dock` publica `LIO_DIAG` duas vezes por segundo. **Sem LIO** indica ausência de novas poses por mais de 1,5 s ou que a primeira ainda não chegou. **Relógio** indica uma marca de tempo mais de 100 ms no futuro ou uma idade acima de 65,535 s. Confira a sincronização da Raspberry. A Cube informa `LIO_SET` separadamente. Cada fonte perde a indicação após 2,5 s sem atualização e o painel mostra **—**. A frequência também fica em branco durante o primeiro segundo de medição.

Esses campos ajudam a diagnosticar a odometria. A confirmação de posição no mapa cabe ao gerenciador, e a liberação da fonte de docking exige `LIO_DOCK=1`.

### Planos de exemplo

| Exemplo para simulação | O que deve acontecer |
| --- | --- |
| [Tempo](../../estacao/ciclo_tempo.plan) | Entrada, espera de 2 s após confirmação da posição, saída e HOLD |
| [Tensão](../../estacao/ciclo_tensao.plan) | Entrada, espera por pelo menos 11,50 V contínuos durante 5 s, saída e HOLD |
| [Repetição](../../estacao/ciclo_repeticao.plan) | Dois ciclos completos com uma repetição por DO_JUMP e um atraso final de 1 s |

**Os valores dos exemplos são para SITL.** Ajuste o limite ao conjunto de baterias e ao carregador. Se a tensão já estiver acima do limite, a espera por tensão poderá terminar após apenas 5 s. Uma bateria com tensão suficiente em repouso também satisfaz esse critério.

## Acionar uma etapa pelo seletor de modos

Com a função habilitada e o veículo já armado, escolha o modo no seletor da tela de voo. Cada ação direta termina em HOLD. A troca de modo pelo operador cancela a sessão. Para outra ação direta, aguarde HOLD e confirme a área livre.

| Modo | Número | Ação |
| --- | ---: | --- |
| Dock | 8 | A Raspberry seleciona a estação mais próxima. Usa o acesso planejado ao eixo, P2 a 3 m, P1 a 1 m e o destino salvo. |
| Undock | 17 | A Raspberry confirma a pose dentro da estação e faz a ré por P1, P2 e mais 1 m no prolongamento do eixo. |
| Charge | 18 | Mantém os comandos dos motores em zero e aguarda o critério escolhido. |
| Hold | 4 | Interrompe a sessão. |
| Acro | 1 | Continua com sua função anterior. |

### Escolher o critério de Charge direto

1. Na tela de voo do **QGroundControl Rover**, selecione **Charge**. A janela abre com o campo vazio a cada acionamento.
2. Escolha **Tempo em segundos** e digite um número inteiro, ou **Tensão da bateria em volts** e informe a tensão total com até duas casas decimais. A janela aceita vírgula ou ponto. Trocar de unidade limpa o campo.
3. Clique em **OK**. O aplicativo grava o valor escolhido na Cube e zera o outro critério. Só solicita o modo 18 depois que a Cube confirmar os dois valores. Se a confirmação demorar mais de 8 s ou o rover mudar de modo durante a espera, o pedido de modo é cancelado. Se você cancelar após clicar em OK, os parâmetros já enviados podem permanecer gravados.

Os parâmetros abaixo valem para o acionamento direto, inclusive por outra interface que peça o modo 18. A missão usa o valor de cada item do plano.

| Critério direto | ST_CHG_SEC | ST_CHG_V |
| --- | ---: | ---: |
| Por tempo | 1 a 86400 s, inteiro | 0 |
| Por tensão | 0 | 1 a 100 V |

A Cube recusa Charge direto com ambos os valores positivos ou ambos zerados. A contagem começa quando a Raspberry confirma o rover parado, dentro e alinhado. Para tensão, uma leitura inválida ou abaixo do limite reinicia a janela de 5 s. A espera por tensão pode ser indefinida. O operador pode cancelar.

**Perda breve do FAST-LIO durante CHARGE (s) ou CHARGE (V).** Depois da primeira confirmação, se faltar uma observação, a Raspberry aguarda a mesma estação por até 1,3 s desde a última confirmação. Durante a falha, envia `ST_WAIT` e suspende `ST_AT`. A Cube mantém o rover parado. A contagem continua se a confirmação voltar em até 0,8 s. Acima disso, a Cube zera a contagem e precisa de nova confirmação para reiniciá-la.

Se a falta de posição persistir por 1,3 s, o gerenciador envia `ST_FAIL` e a Cube interrompe a missão em **HOLD**. A identificação de outra estação, várias estações simultâneas ou uma medição fora da posição ou do alinhamento permitido causa falha imediata. Se a comunicação com o gerenciador cair, permanece o limite independente de 1,8 s da Cube. O **UNDOCK** exige nova confirmação de posição antes de iniciar a ré.

**Limite elétrico.** O critério usa a tensão do monitor de índice 0 da Cube, **BATT_MONITOR / bateria 1**. Não há troca automática para a bateria 2. Compare o valor do monitor 1 no QGC com a tensão total exibida pelo BMS antes de usar CHARGE (V). Caso o BMS publique apenas em outro dispositivo, esse valor não entra no cálculo. O monitor mede tensão, sem comprovar corrente, contato, carga completa ou liberação mecânica. O rover permanece armado durante a espera. Use a saída automática somente com uma estação que possa ser desacoplada com segurança, sem cabos ou travas presos. O software não comanda relé, contator ou trava.

## Instalação na bancada

Antes de alterar o hardware, deixe a Cube desarmada em HOLD ou MANUAL, isole a tração e salve firmware anterior, parâmetros, missão, scripts do cartão e configuração da Raspberry. A instalação pode reiniciar a telemetria.

1. Confira o modelo na placa. O binário local `CubeOrangePlus-estacao.apj` destina-se **somente à Cube Orange+ com board ID 1063**. O Git inclui o código e a soma de verificação da imagem usada na bancada. Para uma compilação nova, siga as instruções de compilação abaixo e valide o modelo da placa. Só use o comando a seguir para conferir uma cópia da imagem original de bancada

   ```bash
   cd ~/ardupilot/Rover/estacao/firmware
   sha256sum -c SHA256SUMS
   ```

2. Na instalação existente da Raspberry com FAST-LIO, Docker e a imagem base `rover-companion:jazzy`, atualize a telemetria e os processos de estação. No PC conectado à rede do rover, rode

   ```bash
   cd ~/ardupilot/Rover
   ./companion/telemetria/deploy.sh
   ssh "$(python3 rede/rede_rover.py ssh)" 'cd ~/rover_apriltag/telemetria && docker compose ps && docker compose logs --tail 30 missao-dock docking-xy externalnav'
   ```

   Se o endereço mudou, use `ROVER_REMOTE=usuario@endereco ./companion/telemetria/deploy.sh` e o mesmo endereço no SSH. Confira o `ROVER_SYSID` no arquivo `~/rover_apriltag/telemetria/.env` da Raspberry. O valor padrão é 1 e precisa coincidir com o SYSID da Cube e o alvo do MAVROS. O domínio ROS 2 padrão da telemetria é 20. Confirme que o mapa da estação está ativo, com destino, parede e piso observados, e que a odometria e a nuvem estão chegando.
3. Por USB, na seção de firmware do QGC, escolha firmware personalizado e o APJ conferido. Mantenha a alimentação estável. Após a reinicialização, confira os parâmetros e mantenha `ST_ENABLE=0` durante a preparação.
4. No cartão da Cube com o conjunto CAN do projeto já instalado, atualize [mixer.lua](../../companion/cube/can/modules/mixer.lua) em `APM/scripts/modules/mixer.lua` e [fastlio-source.lua](../../companion/cube/fastlio-source.lua) em `APM/scripts/fastlio-source.lua`. Mantenha os demais módulos CAN compatíveis. Para a instalação PWM antiga, use [rover-controlallocation.lua](../../companion/cube/rover-controlallocation.lua) no lugar do controlador CAN. Nunca execute os dois alocadores juntos.
5. Reinicie a Cube, confira os avisos Lua e valide ExternalNav, rádio e parada em HOLD. Verifique se o perfil de fontes do EKF está configurado para o FAST-LIO do projeto. O executor exige confirmação da fonte antes de mover. Mantenha os failsafes. O bloqueio `DOCK_LOCK` continua impedindo AUTO quando ativo. Não o limpe com o rover dentro da estação.
6. Só depois habilite `ST_ENABLE=1` e confira a leitura de volta. Em zero, o modo 8 mantém o comportamento nativo do firmware, 17 e 18 ficam indisponíveis e uma missão nova de estação não deve ser executada. O QGC personalizado pode mostrar os nomes mesmo sem suporte da Cube.
7. Teste as etapas separadamente em área livre, sob supervisão pelo rádio. Verifique a parada e a intervenção manual antes de executar um ciclo automático. Se a missão começar com o rover já estacionado, programe UNDOCK primeiro e respeite o intertravamento de AUTO. É possível pedir Undock direto em vez de iniciar AUTO dentro da estação.

## Protocolo e diagnóstico

O planejador usa `MAV_CMD_NAV_SCRIPT_TIME` (42702) com perfil reservado. P1 do comando é a ação, P2 do comando é zero, P3 do comando é o valor e P4 é 716. Os campos 5 a 7 são zero. Estes números de parâmetro são distintos dos pontos físicos P1 e P2. Evite combinar o acionamento antigo por marcador de missão com os itens novos.

| Ação | P1 do comando | P3 do comando |
| --- | ---: | --- |
| DOCK | 42 | −1 ou ID inteiro de 0 a 2048 |
| UNDOCK | 43 | −1 ou ID inteiro de 0 a 2048 |
| CHARGE (s) | 44 | 1 a 65504 segundos inteiros |
| CHARGE (V) | 45 | 1,00 a 100,00 volts com até duas casas decimais |

A Cube anuncia a sessão por `NAMED_VALUE_INT` a 5 Hz. O componente 195 do mesmo sistema responde com o identificador da sessão e a sequência de movimento. Essa verificação evita aplicar pacotes de outro ciclo, mas não autentica os participantes da rede.

### Canal dedicado da Raspberry

No rover físico, `missao-dock` e `docking-xy` enviam os comandos `ST_*` por um socket Unix local para o serviço `link`. O supervisor usa a conexão existente com o MAVProxy, único processo que abre a serial USB da Cube. O MAVROS continua responsável pela telemetria, confirmação da sessão no executor, ExternalNav, serviços ROS e conexão com o QGroundControl. A lista de plugins ativos fica em [plugins_rover.yaml](../../companion/telemetria/plugins_rover.yaml). Em ambientes sem `STATION_SOCKET`, inclusive a simulação original, o envio permanece pelo MAVROS.

O canal descarta mensagens com mais de 100 ms na fila local. Comandos de movimento exigem a sessão correta, armamento, modo compatível e confirmação recente da fonte de docking. Se o canal falhar, o executor não reenvia velocidades por outro caminho. A proteção de 600 ms da Cube permanece ativa.

Para acompanhar no PC durante a missão, rode em outro terminal.

```bash
ssh rover@Rover-1.local 'cd ~/rover_apriltag/telemetria && docker compose logs -f --tail=20 link docking-xy missao-dock'
```

Procure **Canal estação**. Durante o envio, o supervisor informa os totais de mensagens enviadas e descartadas e os valores máximos a cada 5 s. `fila_max_ms` mede o tempo na fila local das mensagens aceitas. `intervalo_move_max_ms` mede o intervalo entre comandos de movimento encaminhados ao MAVProxy. Esses tempos não incluem a transmissão USB nem comprovam o recebimento pela Cube. Se o intervalo se aproximar de 600 ms ou houver descartes repetidos, mantenha o veículo em HOLD e examine os registros antes de repetir.

### Diagnóstico

| Observação | Verificação |
| --- | --- |
| Modo recusado | Confira versão da Cube, ST_ENABLE, armamento, bloqueio de modos GCS, EKF e os dois parâmetros de Charge direto. |
| Aguardando a estação | Confira FAST-LIO, mapa ativo, ID, pose e serviços. A aceitação inicial tem limite de 30 s. |
| Station aborted, HOLD | Examine os logs de missao-dock e docking-xy. O limite sem comandos de movimento é 600 ms, sem confirmação da sessão é 1,8 s e a manobra tem limite de 10 minutos. |
| CHARGE sem saída | Verifique a confirmação do dock, a saúde e tensão da bateria 1, o limite e se existe um próximo item UNDOCK. |

## Reproduzir os testes no PC

A partir da raiz do repositório com o ambiente do projeto instalado

```bash
cd ~/ardupilot
source Rover/ros2/setup.bash
./waf configure --board sitl
./waf rover -j4
python Rover/estacao/testar_sitl.py --mavros
OPENBLAS_NUM_THREADS=1 python -m unittest discover -s Rover/mid360/mapa_web
docker compose -f Rover/companion/telemetria/compose.yaml config --quiet
```

O ensaio usa a instância SITL 37, sistema 181, portas TCP locais 19632 e 19633 e, com `--mavros`, ROS 2 local no domínio 73. A posição no dock e o término da trajetória são simulados. Os testes de protocolo não medem precisão de estacionamento, contato elétrico nem autonomia real. O teste desativa verificações de armamento somente nos parâmetros descartáveis do simulador.

Para reconstruir o Olhe5G-QGC Rover, siga as [dependências e instruções da versão Herelink](https://github.com/Grin-UFJF/qgroundcontrol-herelink/blob/068e229c3aca67b46639a73b72e34ec9cf5e847f/README.md). Em uma instalação nova, após preparar as dependências, execute no PC

```bash
cd ~
git clone --branch rover-estacao https://github.com/Grin-UFJF/qgroundcontrol-herelink.git
cd qgroundcontrol-herelink
./rover/compilar.sh
./rover/testar.sh
./rover/instalar.sh
```

### Versão anterior do QGC e compilação da Cube

Para reconstruir a interface anterior em Linux x86_64, use uma máquina com dependências de desenvolvimento do QGC 5.1.5, GStreamer, Python 3 com venv, Ninja, git, patchelf, binutils, bubblewrap e desktop-file-utils. O instalador verifica o SHA-256 da AppImage 5.1.5 usada neste PC e monta uma cópia privada em `~/.local/opt/qgroundcontrol-rover-5.1.5`. A AppImage original é preservada.

```bash
cd ~/ardupilot/Rover
./estacao/compilar_qgc.sh "$HOME/Desktop/QGroundControl-x86_64.AppImage"
```

A adaptação anterior do QGroundControl está no [patch da versão 5.1.5](../../estacao/qgc-5.1.5.patch). Para recompilar o firmware use `./waf configure --board CubeOrangePlus` e `./waf rover` na raiz do projeto com a toolchain ARM instalada. O resultado é `build/CubeOrangePlus/bin/ardurover.apj`.

## Resultado dos ensaios de 18/12/2026

| Ambiente | Resultado |
| --- | --- |
| QGC Rover 5.1.5 em Linux x86_64 | O editor identificou a categoria e os valores padrão. Abriu, salvou e reabriu os três planos, conferindo as ações, os argumentos e o identificador de protocolo. |
| ArduRover SITL, MAVROS Jazzy no PC | Os três planos chegaram a HOLD. O plano com DO_JUMP completou duas entradas, duas esperas e duas saídas com confirmações de manobra simuladas. |
| MAVLink e firmware | 12 verificações no ensaio integrado. Incluíram seleção com MAV_CMD_DO_SET_MODE, sessão incorreta, perda de comandos, interrupção por MANUAL, recusa de avanço na ré, bloqueio por tensão insuficiente e releitura de 7201 s e 53,27 V. |
| Python | 180 testes da pasta mapa_web passaram, incluindo controle de estação, recuperação da localização e compatibilidade com o acionamento anterior. |
| Lua | Passaram os seis cenários do simulador CAN para estação, docking, velocidade manual, corrente manual, barramento ausente e CAN desabilitada. |
| Cube Orange+ | Firmware compilado, imagem descompactada e tamanho verificado. Nenhuma gravação na placa neste ensaio. |

Duas correções vieram dos ensaios. A interface passou a reiniciar o campo numérico só quando o operador muda a ação. A simples reconstrução do editor preserva o valor salvo. Os serviços `missao-dock` e `docking-xy` iniciam com `MAVLINK20=1` para manter o codificador de pacotes e o conversor do MAVROS na mesma versão desde o primeiro pacote. O teste ROS descarta notificações repetidas de etapas já respondidas quando o link da estação já avançou.
