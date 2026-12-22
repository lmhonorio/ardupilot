# Histórico de versões do rover

## 22/12/2026 · Herelink e integração de missões de estação

**QGroundControl** [`d191745` em rover-estacao](https://github.com/Grin-UFJF/qgroundcontrol-herelink/commit/d19174596b2598a94982087a5c2b50657ca49fde) · **Base do Rover** `17d77fca2c` em `roverCitenel`.

- **Herelink.** O pacote Android separado `com.olhe5g.qgroundcontrol.rover` configura A para armar, B para MANUAL, C para AUTO e D para desarmar em instalações novas com o perfil de botões reconhecido. A versão `4.4.2.3-rover.3` completa a grade com GPS2, recarga, desvio e FAST-LIO. O APK arm64 foi compilado e a assinatura verificada. Essa verificação não mede a resposta dos motores.
- **Integração.** O [guia para aplicações externas](docking/INTEGRACAO_MISSAO_EXTERNA.md) e o [exemplo Python](../estacao/exemplo_integracao.py) mostram como gerar um plano, codificar os itens em MAVLink 2 e acompanhar o resultado. O exemplo não abre conexão nem inicia missões.
- **Testes.** Cinco testes locais passaram, incluindo comparação com os planos do QGC e codificação e leitura dos pacotes. O [ensaio em SITL](../estacao/testar_sitl.py) completou as sequências por tempo, tensão e repetição em HOLD, com respostas simuladas da estação. Não houve ensaio físico de missão nessa etapa.

## 22/12/2026 · Partida do FAST-LIO e tolerâncias de manobra

**Commit** `fix(rover): valida a partida do FAST-LIO e separa as tolerâncias de entrada e saída`

**Base** `021c4cb078` em `roverCitenel`.

- **Localização.** A inicialização aguarda dados recentes do MID360 e da IMU e verifica o sincronismo entre nuvem e odometria. O monitor trata saltos do relógio da Raspberry. [Verificação na partida](mid360/MAPA_WEB.md#localização-ao-ligar-a-raspberry)
- **Entrada.** A tolerância de docking é de 5 cm. O mapScan distingue o limite ativo do valor usado na última tentativa. A navegação avulsa em X,Y mantém os 2 cm. [Executor](../mid360/mapa_web/executar_xy.py)
- **Saída.** A referência de 50 cm serve para diagnóstico. Depois da confirmação de etapa final, pose válida, HOLD e repouso, um erro de precisão na ré gera aviso e permite continuar a missão. [Controle de parada](../mid360/mapa_web/localizacao_xy.py)

Passaram 217 testes do mapScan e docking e quatro do monitor de relógio. No ensaio físico de 22/12, a Cube confirmou HOLD e a última leitura ficou a 2,32 cm do destino. O FAST-LIO não confirmou repouso em oito segundos e a missão foi interrompida antes da recarga. A causa da instabilidade permanece em investigação.

## 21/12/2026 · Mapa da estação 0 e configurações do Rover-1

**Commit** `chore(rover): versiona mapas, parâmetros da Cube e perfis do QGroundControl`

**Base** `2fc9df76ac` em `roverCitenel`, com o QGroundControl `78b569d` em `rover-estacao`.

- [Mapa operacional](../MapasRover/LEIA-ME.txt) com a nuvem, a cobertura do piso, a estação e o pacote para o executor. O ajuste final aproximou o destino 2 cm da parede e preservou a correção lateral. A referência ficou a 34,99 cm da parede.
- [Parâmetros e preferências](../Parameters/2026-12-21/162756_estacao/COMMIT.txt) com as duas exportações dos 1.064 parâmetros recebidos por MAVFTP em 21/12 e os campos de recarga e LiDAR do painel do Olhe5G-QGC. A Raspberry estava sem acesso por SSH durante o arquivamento.
- [Revisões anteriores](../Parameters/) de 14, 16 e 18/12, [scripts e parâmetros anteriores ao CAN](../backups/cube_antes_can_20261214_170824/) e [cinco gravações com legendas de telemetria](../Video/) de 03/12.

A validação comparou os dados do mapa após a codificação, releu as duas exportações da Cube e verificou os arquivos de integridade. A restauração em hardware não foi executada.

## 21/12/2026 · Recuperação do docking e acompanhamento da recarga

**Commit** `feat(rover): isola o canal da estação e ajusta o destino de recarga por mapa`

**Revisão de base** `f9b525dc0d` na branch `roverCitenel`. A interface correspondente é o [QGroundControl Herelink 78b569d](https://github.com/Grin-UFJF/qgroundcontrol-herelink/commit/78b569d7b339b4b9a9d32ad384bea454a2e3c7cb), na branch `rover-estacao`.

### Operação

- **Comunicação da estação.** O gerenciador e o executor enviam comandos por um socket local ao supervisor do link MAVLink. Ele verifica a sessão da Cube, descarta mensagens com mais de 100 ms de fila e impede a repetição de comandos de movimento antigos. [Canal local](../mid360/mapa_web/canal_estacao.py) · [Configuração e instalação](docking/ESTACAO_QGC.md)
- **Recuperação da localização.** Quando a entrada perde o registro no mapa, o gerenciador procura uma pose válida com o rover freado. O monitor exige confirmações recentes de frenagem, sessão, modo e fonte do EKF antes de autorizar o realinhamento de ExternalNav. O executor revalida a fonte antes de retomar o movimento. [Monitor](../mid360/mapa_web/monitor_docking.py) · [Recuperação](../mid360/mapa_web/recuperacao_dock.py)
- **Destino e eixo.** O mapScan e a Raspberry usam 40 cm da parede como referência padrão para o AprilTag. Cada estação pode guardar sua própria distância e correção lateral. P2, P1 e destino se deslocam juntos. O mapa operacional da estação 0 recebeu um ajuste de 3 cm à direita e 3 cm à frente no rumo do rover. Os mapas operacionais permanecem nos equipamentos. [Geometria e cadastro](mid360/MAPA_WEB.md#ajuste-do-ponto-de-recarga)
- **Painel do QGroundControl.** A interface exibe a frequência e a idade da odometria e a fonte do EKF. Durante CHARGING, o campo Parâmetro acompanha os segundos restantes ou a tensão da bateria 1. A Cube continua responsável pela conclusão da espera. [Leitura do painel](docking/ESTACAO_QGC.md#o-que-aparece-em-parâmetro-durante-charging)

### Verificação

| Ensaio | Resultado |
| --- | --- |
| mapScan e docking | 209 testes passaram com desvio ligado e os mesmos 209 passaram com desvio desligado. A cobertura inclui a transformação do eixo entre referenciais e a preservação da parede medida. |
| QGroundControl no Linux | Passaram as dez verificações offline, incluindo o painel, as fases da estação e os planos de tempo, tensão e repetição. |
| Reprodução de telemetria | Com 309 mensagens da espera de 60 s registrada na Cube, a interface calculou os 61 valores de 60 a 0, em ordem. As mudanças de tensão e a ausência de leitura foram verificadas com mensagens simuladas. |

O ajuste do mapa foi conferido no PC e na Raspberry. A reprodução de telemetria não movimentou o rover.

## 18/12/2026 · Missões de estação e alinhamento final pelo FAST-LIO

**Commit** `feat(rover): integra docking, recarga e saída em AUTO e prioriza o rumo no eixo`

**Revisão de base** `e25193e55a` na branch `roverCitenel`. A interface correspondente é o [QGroundControl Herelink 068e229](https://github.com/Grin-UFJF/qgroundcontrol-herelink/commit/068e229c3aca67b46639a73b72e34ec9cf5e847f), na branch `rover-estacao`.

### Operação e arquitetura

- **Missão na Cube.** O operador pode programar entrada, recarga por segundos ou tensão e saída em uma mesma missão AUTO. O firmware reserva o perfil 716 de `MAV_CMD_NAV_SCRIPT_TIME` para as ações 42 a 45. A gravação preserva segundos inteiros e centésimos de volt. O seletor também permite Dock (8), Undock (17) e Charge (18) como operações independentes. O parâmetro `ST_ENABLE` habilita a integração. [Procedimento e protocolo](docking/ESTACAO_QGC.md) · [Sessão no firmware](../mode_station.cpp)
- **Raspberry e Cube.** A Cube identifica a sessão e recebe comandos e confirmações da Raspberry por `NAMED_VALUE_INT`. A Raspberry registra o FAST-LIO no mapa salvo e valida o estacionamento antes da recarga e da ré. Durante a recarga, admite uma interrupção breve da localização por até 1,3 s após a confirmação inicial. A Cube reinicia a contagem se a confirmação faltar por mais de 0,8 s. Mudança de modo pelo operador cancela a sessão. A espera por tensão usa a bateria 1 e exige cinco segundos acima ou no limite. O sistema não aciona o carregador nem confirma a liberação mecânica. [Gerenciador](../mid360/mapa_web/estacao.py)
- **Trajeto e mapScan.** O mapa registra o piso observado. A prévia mostra o acesso, o eixo, P2 a 3 m, P1 a 1 m e o destino. Com desvio, o planejador usa Dijkstra e pode retomar o eixo entre P2 e P1. A passagem por P1 exige duas poses recentes e erro lateral interpolado de até 5 cm. O controle mantém uma referência contínua ao cruzar P1. Nos últimos 65 cm a correção lateral perde peso progressivamente. Nos 20 cm finais, o giro corrige somente o rumo do eixo. A frenagem continua usando a distância, com confirmação da parada em até 5 cm. [Seguidor](../mid360/mapa_web/localizacao_xy.py) · [Mapa, prévia e proteção](mid360/MAPA_WEB.md)
- **Supervisão no QGroundControl.** A barra indica a operação confirmada ao lado de AUTO. O painel exibe o critério de recarga, o valor programado, o estado do desvio e o raio de proteção. Com a entrada direta configurada no ensaio, o limite frontal era de 5 cm no MID360 até P1. Depois de P1, a parada frontal fica desligada. Esse raio pode ficar dentro do chassi. Confira o corredor e mantenha a supervisão pelo rádio. O perfil padrão do Compose habilita o desvio. [Publicação do painel](../mid360/mapa_web/painel_dock.py)
- **Acionamento e infraestrutura.** O Lua trata as etapas da estação nos perfis CAN e PWM. O perfil CAN permite testar em MANUAL as rodas com retorno e mantém a exigência de retorno completo nas manobras automáticas. A rede inclui preferência por 5 GHz com sinal suficiente e configuração de horário por NTP. [Controle CAN](lua/CUBE_CAN.md) · [Rede](rede/REDE_DO_ROVER.md) · [Integração da IHM](mission_manager/GUIA_INTEGRACAO_IHM.md)

### Verificação e pendências

| Ensaio | Resultado |
| --- | --- |
| Estação no SITL isolado | 12 verificações passaram. Os planos por tempo, tensão e repetição terminaram em HOLD com confirmações simuladas. |
| PC e Raspberry | 196 testes do mapa web passaram em cada configuração de desvio. Na Raspberry, 87 testes dirigidos passaram em contêiner isolado. Também passaram seis cenários Lua CAN e três testes do monitor de Wi-Fi no PC. |
| QGC no Linux | Nove verificações offline passaram. Com a Cube desarmada em HOLD, o painel exibiu Tempo, 60 s, Desvio Não e Limite 5 cm. |
| [Simulação do seguidor](../mid360/mapa_web/ensaio_alinhamento.py) | Nos mesmos 240 cenários, o erro angular mediano caiu de 1,50° para 0,42° e o máximo de 7,29° para 1,06°. O erro mediano em X,Y passou de 2,15 para 2,24 cm. Todos cruzaram P1 e pararam antes do plano final dentro de 5 cm. |

O seguidor foi instalado com a Cube desarmada. Os resultados de alinhamento acima são de um modelo numérico simplificado. Ainda falta medir a precisão no piso com esta revisão e verificar a frenagem da ré, que já ultrapassou o alvo em ensaio físico.

## 17/12/2026 · Relocalização do rover em mapas com paredes repetidas

**Commit** `feat(rover): confirma a localização no mapa com varreduras independentes`

**Revisão de base** `471a435c08` na branch `roverCitenel`.

- **Localização no mapa salvo.** No ensaio com o mapa 0, duas posições separadas por cerca de 9,5 m ajustavam bem os pontos de uma parede. O registro agora compara também os retornos sem correspondência, distribui o peso por região e exige que uma segunda varredura confirme a posição escolhida. O mapScan pode usar células medidas na coleta ao vivo para desempatar. A Raspberry executa sua busca com o MID360 mesmo com o PC desligado. Quando as posições continuam indistinguíveis, o diagnóstico informa ambiguidade. [Registro no mapa](../mid360/mapa_web/mapa_salvo.py)
- **Recuperação por AprilTag.** Com o rover parado e a câmera transmitindo, duas imagens compatíveis de uma tag cadastrada fornecem uma estimativa inicial. Três varreduras independentes do LiDAR precisam confirmá-la. O diagnóstico embarcado informa a fonte da localização, a pose no mapa salvo, a pose na sessão FAST-LIO e o resíduo de registro. [Diagnóstico e operação](mid360/MAPA_WEB.md)
- **Inicialização e relógio.** O Docker inicia o gerenciador de docking, o executor X,Y, a ExternalNav e a telemetria no boot da Raspberry. O serviço de sincronização pode ajustar o relógio pela Cube desarmada. Um salto superior a um segundo durante a execução encerra a sessão FAST-LIO para que o Docker inicie outra. O mapa de docking gravado permanece disponível para relocalização. [Serviços embarcados](../companion/telemetria/compose.yaml) · [Monitor do relógio](../mid360/fast_lio_raspberry/monitor_relogio.py)
- **Evidências e ensaio.** As fotos da estação e do Samsung são associadas à ordem de docking. A medição final registra a posição da tag 2 de 50 mm no referencial óptico e a distância total. O ensaio supervisionado prepara 20 ciclos de entrada e saída, e o relatório HTML reúne o manifesto, as medidas e as imagens disponíveis. [Medição final](../mid360/mapa_web/medicao_final_dock.py) · [Relatório do ensaio](../mid360/mapa_web/relatorio_ensaio.py)

### Validação desta revisão

| Verificação | Resultado |
| --- | --- |
| Reprodução com o rover parado | Dez pares de varreduras reais confirmaram a mesma região no mapa 0, tanto com LiDAR sozinho quanto com apoio da geometria acumulada no PC. |
| Diagnóstico ao vivo | PC e Raspberry localizaram o rover em aproximadamente X = 12,23 m e Y = −1,24 m. A Raspberry estimou 5,63 m até o destino. O resíduo de cerca de 5,2 cm mede o encaixe entre as nuvens. A precisão absoluta precisaria de uma referência externa. |
| Testes automatizados antes do commit | Passaram 148 testes da suíte do mapa web, três do sincronizador de hora da Cube e um do monitor de saltos de relógio do FAST-LIO. |

A validação da relocalização foi passiva, com a Cube desarmada em HOLD. A proposta de usar GLIM no PC para construir um mapa global e devolver a transformação `map → odom` à Raspberry ficou para uma próxima etapa.

## 11/12/2026 · Docking com correção de rumo após P2 e chegada a até 5 cm em HOLD

**Commit** `feat(rover): prioriza o rumo após P2 e confirma o docking a até 5 cm em HOLD`

**Revisão de base** `357d0d00ec` na branch `roverCitenel`.

- **Trajetória e parada.** De P2 ao destino, a Raspberry usa cada pose registrada do FAST-LIO para apontar a frente do rover para o X,Y de recarga. Com o rumo alinhado, o avanço chega a 12 cm/s até P1. A 12° de erro, o controlador usa cerca de 30% do avanço. A partir de 20°, gira no lugar e retoma o avanço ao voltar a 7°. Após P1, reduz a velocidade para frear antes do plano do destino. A chegada exige HOLD confirmado e pelo menos um segundo em repouso dentro de 5 cm no mapa. Se parar antes e fora do raio, pode revalidar a pose e tentar uma vez mais enquanto houver espaço à frente. O mapScan mostra o erro de rumo para o destino e o desvio lateral. [Operação do docking](mid360/MAPA_WEB.md)
- **Escolha da estação e localização.** Um mapa pode guardar várias estações, cada uma com ID de AprilTag e ponto de recarga. A missão pode escolher a estação cadastrada mais próxima da pose localizada. A Raspberry publica a odometria FAST-LIO para o EKF3. O perfil de docking usa ExternalNav para X,Y e o perfil de navegação dá prioridade ao GPS disponível. A ação opcional `FS_EKF_ACTION=3` permite manter GUIDED durante uma falha de EKF enquanto a Cube confirma localização externa recente e comandos de baixa velocidade. A perda das condições durante a manobra aciona HOLD. [Seletor de fontes na Cube](../companion/cube/fastlio-source.lua) · [Condições do failsafe](../ekf_check.cpp)
- **Limpeza do mapa ao vivo.** Para apagar um ponto antigo, o mapScan exige que cinco varreduras distintas em até 30 s atravessem sua célula e meçam uma superfície pelo menos 20 cm atrás. Um retorno mais próximo protege a região encoberta. Assim, o mapa pode remover o rastro de uma pessoa que saiu e preservar a parede quando alguém passa na frente dela. [Critério de visibilidade](../mid360/mapa_web/visibilidade.py)
- **Acionamento e câmera.** O repositório inclui o perfil Lua dos quatro C620 por CAN e a cópia do alocador PWM lido da Cube. O Lua reserva os itens de entrega do controle à Raspberry para que a missão de docking siga para GUIDED. A transmissão do Samsung passa a obedecer aos comandos MAVLink de iniciar e parar captura. A missão de exemplo solicita vídeo antes da entrada. [Perfil CAN e estado da placa](lua/CUBE_CAN.md) · [Operação da câmera](docking_apriltag/README.md)

### O que foi verificado

| Ambiente | Resultado |
| --- | --- |
| Última missão física antes do ajuste | A Cube passou de AUTO para GUIDED e terminou em HOLD. O registro da estação 0 indicou interrupção a 29,38 cm do destino, com 15,5 cm de desvio lateral e 33,17° entre a frente do rover e o destino. |
| Simulação do controlador atualizado | Nos 60 cenários com variações de atraso, resposta ao giro e ruído, o erro final ficou entre 1,92 e 4,65 cm. Todos confirmaram a parada antes de cruzar o plano do destino. Vinte cenários partiram da geometria da última interrupção, incluindo o caso espelhado. |
| Testes no PC | Passaram 136 testes do mapScan, 14 de docking por AprilTag e 2 de controle de vídeo por MAVLink. O teste Lua confirmou a entrega da missão à Raspberry. |
| ArduRover SITL | Os cinco casos de failsafe passaram. O simulador confirmou HOLD com registro expirado, fonte GPS, velocidade acima do limite e ação convencional de EKF. A seleção de MANUAL pelo operador foi respeitada. |
| Rover físico após o ajuste | O executor foi atualizado na Raspberry. A precisão final do novo controle ainda precisa ser medida no rover em movimento. |

## 10/12/2026 · Mapeamento com filtro de movimento e docking pelo eixo da estação

**Commit** `feat(rover): integra o filtro de movimento ao mapScan e o seguimento do eixo ao docking`

**Revisão de base** `f66ac32e14` na branch `roverCitenel`.

- **mapScan.** O PC mantém a coleta original do FAST-LIO e permite acumular uma segunda nuvem com correção de X, Y e rumo por varredura. O corte mínimo passou para 40 cm no plano horizontal em torno do MID360. A caixa de seleção alterna entre as coletas, e o salvamento registra a escolha. Se a pose expirar, a aba **Ao vivo** mostra a nuvem acumulada e indica a pausa. O marcador do rover reaparece quando chega uma pose recente. [Manual do mapScan](mid360/MAPA_WEB.md)
- **Entrada no dock.** P2 fica a 3 m e P1 a 1 m do destino. Em P2, o controlador aceita um erro de rumo de até 10° antes de seguir o eixo da estação. A confirmação de chegada usa tolerâncias de 5 cm em X,Y e 3° de rumo. O Lua aplica uma rampa à saída dos motores em GUIDED. [Controle de aproximação](../mid360/mapa_web/localizacao_xy.py) · [Ensaio de giro em P2](mid360/ENSAIO_GIRO_P2.csv)
- **Aquisição do MID360.** O adaptador permite selecionar uma em cada N varreduras para o FAST-LIO. O diagnóstico da Raspberry mede a idade e o intervalo dos pares de nuvem e odometria usados no docking. [Operação e diagnóstico](mid360/fast_lio_raspberry/README.md)

**Validação.** Os 98 testes automatizados de mapa, filtragem, navegação e docking passaram no PC. Durante uma perda de comunicação com a Raspberry, o navegador exibiu os 1.690 pontos acumulados da coleta original. A precisão do mapa experimental com o rover em movimento ainda precisa ser comparada com uma referência medida no piso.

## 09/12/2026 · Entrada, saída e retomada do docking pelo QGroundControl

**Commit** `feat(rover): controla entrada, saída e retomada do docking pelo QGroundControl`

**Revisão de base** `6afa88f9c0` na branch `roverCitenel`.

### Operação desta versão

- **Entrada pelo eixo da estação.** A Raspberry identifica o mapa pelo AprilTag e usa o FAST-LIO para conduzir o rover em GUIDED. O destino fica no eixo perpendicular à parede do fundo. P2 e P1 ficam a 2 m e 1 m do destino. Se o rover já passou pela transversal de P2, a entrada começa por P1. Para confirmar a chegada, o executor verifica posição e rumo antes e depois de HOLD. Os limites de 2 cm e 2° se aplicam à estimativa no mapa. [Trajetória e critério de parada](mid360/MAPA_WEB.md)
- **Repetição da missão.** Na missão simples com HOME e `Guided enable`, uma tentativa interrompida deixava o item marcado como atendido mesmo depois de o operador reiniciar a missão. Agora, com o rover fora da estação, uma nova transição observada de HOLD para AUTO permite repetir a identificação e a entrada. O gerenciador conserva o registro anterior durante a percepção e confere a identidade da ordem ao entregar a próxima. Reconectar em AUTO ou receber novamente o mesmo item mantém a proteção contra repetição. [Gerenciador da missão](../mid360/mapa_web/missao_tag.py)
- **Saída e ensaios em ciclo.** Se a estação for reconhecida com o rover no ponto de recarga, a transição para AUTO aciona a saída em ré por P1 e P2 até 1 m além de P2, onde a Cube confirma HOLD. O plano simples solicita uma entrada. Para ensaios repetidos, o tutorial documenta os itens adicionais de espera e salto e como o gerenciador usa o contador de repetições da Cube. [Saída e ciclo de missão](mid360/MAPA_WEB.md)
- **MapScan e evidências.** O operador pode abrir um mapa salvo, localizar o rover nele e limpar o percurso exibido. O MapScan supervisiona a conexão e a atualidade dos dados. A Raspberry tenta obter uma foto da câmera da estação ao término de cada entrada, identifica o JPEG pela ordem e distingue as interrupções no nome do arquivo. O PC sincroniza as fotos disponíveis. [Mapa salvo](../mid360/mapa_web/mapa_salvo.py) · [Captura e sincronização](../mid360/mapa_web/evidencias_docking.py)

### Verificação e estágio

| Ambiente | Resultado |
| --- | --- |
| PC com ROS 2 Jazzy | 89 testes aprovados antes do commit. Foram 71 de mapa, navegação e docking, 14 de AprilTag/MJPEG e 4 de integração AprilTag. |
| Raspberry do rover | 5 testes dirigidos aprovados no contêiner. O gerenciador atualizado iniciou com a Cube em MANUAL e o nó ROS foi confirmado. |
| Rover físico | Antes da correção, o QGroundControl registrou o item 1 ativo em AUTO e a Raspberry o reconheceu como já atendido. A ordem anterior terminou por mudança para MANUAL, com erro estimado de 3,5 mm e 1,21°. A retomada com movimento e a precisão no piso seguem pendentes de ensaio. |

O uso de um filtro global para combinar GPS e FAST-LIO durante toda a missão permanece em discussão.

## 03/12/2026 · Docking em três etapas e seleção do melhor GPS no MAVROS

**Commit** `feat(rover): alinha o docking em três etapas e seleciona o melhor GPS`

**Revisão de base** `7b9b8c1300` na branch `roverCitenel`.

### Mudanças para o operador

- **Entrada no dock.** Quando a missão em AUTO chega ao item final de docking, a Raspberry identifica o AprilTag e carrega o mapa da estação. Em cada carga, projeta dois pontos sobre a reta que parte da tag e passa pelo destino, no lado da entrada. Em GUIDED, o rover visita o ponto a 5 m do destino, passa pelo de 3 m e segue até o ponto de recarga. Ao parar, a Cube confirma HOLD. O botão **Ir até o AprilTag** usa a mesma sequência. A interface mostra os pontos de aproximação e a etapa em execução. [Operação pelo mapa e pelo QGroundControl](mid360/MAPA_WEB.md)
- **Home no destino.** Durante a navegação por FAST-LIO, a Pi solicita à Cube que defina o Home no ponto final e confere a resposta em `HOME_POSITION`. Usa as coordenadas geográficas cadastradas ou projeta o ponto a partir do fix, do rumo e da pose atuais. Isso permite acompanhar a distância no QGroundControl e muda o destino de RTL. Sem referência geográfica, o aplicativo mostra a distância em X,Y e a navegação continua pelo mapa.
- **Seleção de GPS.** O MAVROS compara as amostras recentes de GPS1 e GPS2 por tipo de fix, precisão horizontal, HDOP e número de satélites. Os tópicos de posição bruta e contagem de satélites acompanham o receptor escolhido, identificado em `/mavros/global_position/raw/receiver`. A posição global é a estimativa da Cube.
- **Cadastro e retomada do mapa.** O mapa por ID guarda o ponto de recarga X,Y mesmo sem GPS e registra o motivo da ausência das coordenadas geográficas. Uma ordem X,Y avulsa preserva o cadastro da estação. O aplicativo pode retomar uma cópia recente da coleta quando confirma a mesma sessão FAST-LIO e montagem. O raio mínimo de aquisição passou de 60 cm para 50 cm.

### Verificação desta versão

| Ambiente | Resultado |
| --- | --- |
| Testes automatizados no PC | 61 aprovados antes do commit. Foram 43 na suíte do mapa web, 14 de docking AprilTag/MJPEG e 4 de integração AprilTag. O teste cinemático do mapa percorreu as três etapas a partir de quatro poses iniciais. |
| ArduRover SITL | O simulador confirmou em `HOME_POSITION` as coordenadas enviadas para o destino. |
| MAVROS com dois receptores simulados | Selecionou o GPS2 com fix 3D, trocou para o GPS1 com RTK, voltou ao GPS2 ao perder o GPS1 e indicou ausência de fix ao perder ambos. |
| Raspberry e Cube físicas | Em HOLD, o GPS1 informou zero satélites e o MAVROS publicou os 23 satélites do GPS2 com fix 3D. A precisão da parada e do alinhamento após o percurso em três etapas ainda precisa ser medida no rover em movimento. |

## 03/12/2026 · `7b9b8c1300` · Docking por mapa e câmera Samsung sob demanda

**Base de comparação.** O commit `00432c514f`, de 13/11/2026, já continha a aquisição do MID360 físico, o FAST-LIO na Raspberry e o gerenciador de missões.

**Estágio.** A aquisição de vídeo sob demanda foi implantada no PC e na Raspberry Pi 5 e testada com o Samsung. O docking por mapa concluiu a sequência de modos em simulação. No rover físico, a identificação da estação e a localização do destino foram verificadas com o veículo parado. A repetibilidade da chegada e a recarga elétrica continuam em comissionamento.

### O que mudou para o operador

| Componente | Mudança desde a base e efeito na operação |
| --- | --- |
| Mapa e MID360 | O serviço de boot inicia o driver, o adaptador e o FAST-LIO na Pi. No PC, o mapa web recebe pose e nuvem por SSH, mostra o caminho percorrido e conserva células com retornos estáveis por mais de 10 s. O operador calibra a parede do fundo, confere o contorno na nuvem e salva o mapa pelo ID da estação. A referência fica persistida na Pi para uso em outras missões. [Operação do mapa](mid360/MAPA_WEB.md) |
| Missão pelo QGroundControl | O operador acrescenta **Guided enable = On** (MAVLink 92) depois do waypoint de aproximação, como último item. Com a Cube armada em AUTO e o rover parado, a Pi identifica a tag, abre o mapa correspondente e confirma a parede com o MID360. Fixa o destino X,Y a 50 cm do centro da parede na direção do rover. Depois de confirmar a localização, solicita GUIDED, comanda avanço e giro pelo MAVROS e solicita HOLD ao parar. A condução usa o FAST-LIO e o mapa. O PC pode ser desligado após o envio da missão. Esse percurso direto requer caminho livre. [Manual de migração, seção 8](companion/MIGRACAO_BANCADA_ROVER_REAL.md) |
| Gerenciador por arquivo | O perfil físico ganhou uma opção de percepção por AprilTag e MJPEG, com cadastro de estação, verificação de identidade e parâmetros de calibração. Esse gerenciador tem seu próprio ciclo de entrada e saída. No fluxo de missão pelo QGroundControl descrito acima, quem observa o item 92 e entrega o destino ao executor é o serviço embarcado `rover-missao-dock`. [Perfis e arquitetura](companion/MIGRACAO_BANCADA_ROVER_REAL.pdf) |
| Rede e telemetria | O perfil de rede reúne os endereços do Samsung, da Pi, do MID360 e do PC. O LiDAR usa Ethernet direta e o celular usa Wi-Fi. A Pi acompanha a disponibilidade das redes cadastradas e a reconexão USB da Cube. O QGroundControl recebe MAVLink no PC pela porta UDP 14550. A folha de consulta reúne endereços, portas e comandos de diagnóstico. [Rede do rover](rede/REDE_DO_ROVER.md) · [Cheat sheet](CHEAT_SHEET.pdf) |

### Mudança mais recente · Ciclo de uso da câmera

Antes, o serviço de imagem abria o MJPEG ao iniciar e o conversor RTSP tentava ler o Samsung continuamente. Agora o aplicativo do telefone pode manter o servidor HTTP disponível com a transmissão desligada.

1. **Aquisição.** Quando o docking, a calibração do mapa ou um diagnóstico pede imagem, o leitor consulta `GET /mjpeg/status`. Se necessário, envia `POST /mjpeg/on` e abre `/stream.mjpg` no mesmo host e porta. O publicador ROS da Pi também atende assinantes da imagem marcada ou dos cantos da tag. [Leitor MJPEG](../python/docking_apriltag/camera.py) · [Publicador ROS](../python/docking_apriltag/publicar_imagem.py)
2. **Visualização no QGroundControl.** O primeiro leitor do caminho RTSP `/samsung` inicia o FFmpeg no PC. Os leitores seguintes compartilham a captura. Ao sair o último leitor RTSP, o MediaMTX aguarda dois segundos e encerra o conversor. [Configuração do MediaMTX](../rtsp/mediamtx.yml)
3. **Liberação.** O consumidor fecha a própria conexão e consulta a contagem de clientes no telefone. Com zero clientes, pede `POST /mjpeg/off`. Assim o operador pode fechar o vídeo no PC enquanto a Raspberry ainda lê a câmera. No docking por mapa, depois de fixar o destino, a missão pode prosseguir com a câmera desligada. [Conversor do PC](../rtsp/converter.sh)

### Resultados e limites conhecidos

Na geração do mapa web, cada varredura passou a descartar retornos com distância horizontal inferior a 60 cm do MID360, antes de contar a estabilidade das células. O corte acompanha a pose de aquisição e vale também para o PLY, o mapa enviado à Pi e a nuvem acumulada publicada pelo aplicativo. O teste de regressão cobre sensor deslocado da IMU, retorno elevado, limite de 60 cm e deslocamento do veículo. Os 37 testes da suíte do mapa passaram. Em cinco varreduras reais, o filtro descartou de 122 a 136 retornos internos por varredura. Nenhum deles entrou no mapa de teste.

| Verificação | Resultado registrado |
| --- | --- |
| Testes automatizados no ensaio da câmera | 54 aprovados. São 14 do módulo AprilTag/MJPEG, 4 de integração e imagem AprilTag e 36 do mapa web, localização e ordens X,Y. O teste de dois leitores verifica que o primeiro pode fechar e que o último desliga o servidor. [Teste do ciclo da câmera](../python/docking_apriltag/tests/test_camera_power.py) |
| Samsung, PC e Pi físicos · 03/12 | O PC recebeu MJPEG a 1088 × 1088 e RTSP a 640 × 640. O telefone informou dois clientes simultâneos. Após fechar o leitor do PC, restou um cliente na Pi. Ao terminar a leitura da Pi, o telefone informou `enabled: false` e `clients: 0`. Um assinante ROS recebeu a imagem JPEG marcada. O ensaio verificou a liberação do stream. O ganho de autonomia da bateria ainda precisa ser medido. |
| Docking com Cube e sensores emulados · 01/12 | Duas execuções, cada uma com uma única imagem, com atrasos de 0,9 s e 3 s. Ambas concluíram AUTO → GUIDED → HOLD com erro final estimado de aproximadamente 2 cm. [Registro no manual](companion/MIGRACAO_BANCADA_ROVER_REAL.md) |
| Docking físico | Com a Cube em MANUAL e o rover imóvel, a Pi identificou o ID 0 e localizou o alvo a 4,66 m. O resíduo de 3,5 cm mede o ajuste entre nuvens. Também houve tentativa interrompida com a mensagem `Rumo incompatível perto do dock`. Falta repetir a aproximação física com diferentes posições iniciais e medir, no piso, a posição e o rumo após HOLD. |
| Recarga | O gerenciador dispõe de recarga simulada no SITL. Para aprovar a recarga física, ainda faltam confirmação de contato, medição de corrente e validação do intertravamento antes da saída. [Critérios de liberação](companion/MIGRACAO_BANCADA_ROVER_REAL.md) |

### Como reproduzir as suítes de testes

No PC com ROS 2 Jazzy e as dependências Python do projeto, execute em um terminal Bash. Essas suítes usam dados de teste e um servidor HTTP local para exercitar o ciclo da câmera.

```bash
cd ~/ardupilot/Rover
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$PWD/python:$PWD/mid360/mapa_web:$PYTHONPATH"
/usr/bin/python3 -m unittest discover -s python/docking_apriltag/tests
/usr/bin/python3 -m unittest discover -s python/tests -p 'test_apriltag*'
/usr/bin/python3 -m unittest discover -s mid360/mapa_web
```

## Como registrar os próximos commits

Acrescente a entrada mais nova no topo com a data, o título e a revisão de base. Descreva o comportamento anterior, a mudança observável e os componentes envolvidos. Registre separadamente o que passou em teste automatizado, em simulação e no veículo físico, incluindo falhas e medidas. Na entrada seguinte, o hash já existente pode identificar o commit anterior sem exigir que um commit contenha o próprio hash.
