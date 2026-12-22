# Estação de recarga em uma aplicação externa

**Guia de integração • Rover-1 • 22/12/2026**<br>
Firmware ArduPilot `roverCitenel` e Olhe5G Rover `rover-estacao`.

## 1. Escolha como entregar a missão

Para uma IHM que já planeja inspeções, acrescente três itens à lista de navegação. **DOCK** conduz o rover à estação, **CHARGE** aguarda o critério configurado e **UNDOCK** dá ré para liberar a estação. A Cube mantém a missão em AUTO e só avança depois de concluir a etapa. Você pode terminar dentro da estação omitindo a saída.

| Se a sua aplicação… | Implemente |
| --- | --- |
| Exporta arquivos para revisão pelo operador | Gere um arquivo QGroundControl `.plan` conforme a seção 2. Python 3.8 ou superior basta para o gerador. |
| Já envia missões ao ArduPilot | Acrescente os itens `MISSION_ITEM_INT` da seção 3 ao transmissor existente. O exemplo Python usa `pymavlink`. |
| Só acompanha a execução | Leia as mensagens da seção 4. O processamento do LiDAR continua na Raspberry. |

### Quem toma cada decisão

**Aplicação externa → Cube → Raspberry → Cube → aplicação externa**

1. A IHM escolhe a estação, o critério de recarga e a sequência. O QGroundControl modificado permite revisar e editar esses itens. A IHM pode usar MAVLink diretamente, sem ROS 2 ou MQTT no PC.
2. A Cube valida os parâmetros e inicia uma sessão com a Raspberry ao chegar a cada item. Para isso precisa do firmware modificado, de `ST_ENABLE=1` e de estar armada durante a execução.
3. A Raspberry usa o mapa ativo e o FAST-LIO para localizar o rover e executar as manobras. Confira os serviços `missao-dock`, `docking-xy`, `externalnav` e o link com a Cube. A estação deve estar cadastrada no mapa.
4. A Cube decide quando avançar. **CHARGE por tempo apenas confirma a espera.** Para tensão, a Cube exige bateria 1 válida no limite ou acima dele por 5 s contínuos. Nenhum desses critérios prova que circulou corrente ou que um conector mecânico foi liberado.

> **Antes do primeiro ensaio** • Confirme a estação e o espaço de entrada e ré. A configuração de proximidade pode suspender a parada frontal após P1. Faça a primeira validação em SITL. Mantenha o rádio disponível para intervenção no teste físico.

## 2. Gere e inspecione um plano QGroundControl

No PC, a partir da pasta do projeto, escolha uma das alternativas abaixo. O gerador usa [ciclo_tempo.plan](../../estacao/ciclo_tempo.plan) como modelo, inclusive o HOME de exemplo. Ele cria um novo arquivo, preserva arquivos existentes e não envia comandos.

```bash
cd ~/ardupilot/Rover/estacao
python3 exemplo_integracao.py tempo.plan --estacao 0 --segundos 60
python3 exemplo_integracao.py tensao.plan --estacao 0 --volts 53.27
```

Use ponto decimal no código. **53,27 V é um valor de teste** e precisa ser substituído por uma tensão compatível com a bateria e o BMS. Abra o arquivo no planejador do Olhe5G Rover, revise o HOME, o ID e a ordem. O gerador cria apenas o ciclo de estação.

### Adicione a uma inspeção que já existe

Importe [exemplo_integracao.py](../../estacao/exemplo_integracao.py) no seu programa. Este trecho pressupõe um plano ArduPilot Rover com itens simples, sem desvios de fluxo, e uma inspeção que termina em local de aproximação válido.

```python
import json
from pathlib import Path
from exemplo_integracao import ciclo

plano = json.loads(Path("inspecao.plan").read_text(encoding="utf-8"))
missao = plano["mission"]
if (missao["firmwareType"], missao["vehicleType"]) != (3, 10):
    raise ValueError("Esperado ArduPilot Rover")
itens = missao["items"]
if any(i["type"] != "SimpleItem" or i["command"] != 16 for i in itens):
    raise ValueError("Revise a sequência antes de incluir a estação")
inicio = max((i["doJumpId"] for i in itens), default=0) + 1
itens.extend(ciclo(inicio, estacao=0, segundos=60))
with open("inspecao_com_dock.plan", "x", encoding="utf-8") as f:
    json.dump(plano, f, indent=2, allow_nan=False)
```

Para sair e continuar a inspeção, coloque o próximo waypoint **depois de UNDOCK**. Para terminar na recarga, use `ciclo(inicio, 0, segundos=60)[:2]`. Para sair de um dock já ocupado, use `item(inicio, 43, -1)` após importar `item`. Confira a posição real antes da partida.

`doJumpId` identifica o item dentro do arquivo. Mantenha IDs únicos. Em planos com saltos, itens complexos ou retorno à base, revise também os destinos de cada salto e a possibilidade de o fluxo nunca alcançar a estação.

## 3. Integre ao transmissor MAVLink

Cada ação é um item de navegação **MAV_CMD_NAV_SCRIPT_TIME (42702)** com perfil reservado pelo projeto. Use `frame=2` (MISSION), `current=0`, `autocontinue=1` e `mission_type=0`. A lista tem sete valores na ordem `[ação, 0, argumento, 716, 0, 0, 0]`. O marcador 716 distingue os itens de estação dos scripts comuns.

| Operação | Exemplo dos sete parâmetros | Faixa do argumento |
| --- | --- | --- |
| DOCK | `[42, 0, 0, 716, 0, 0, 0]` | ID de 0 a 2048 ou −1 para a mais próxima |
| CHARGE por tempo | `[44, 0, 60, 716, 0, 0, 0]` | 1 a 65504 segundos inteiros |
| CHARGE por tensão | `[45, 0, 53.27, 716, 0, 0, 0]` | 1 a 100 V, até duas casas decimais |
| UNDOCK | `[43, 0, 0, 716, 0, 0, 0]` | ID de 0 a 2048 ou −1 para a atual |

**ID 0 é uma estação específica.** Preserve o zero ao serializar. Os números 42–45 ficam em `param1`. Os modos avulsos DOCK 8, UNDOCK 17 e CHARGE 18 são outra interface. Usar `DO_SET_MODE` dentro do plano pode interromper AUTO.

### Monte os pacotes localmente

```python
from exemplo_integracao import ciclo, pacote

linhas = ciclo(1, estacao=0, volts=53.27)
# IDs ilustrativos do SITL. Na integração, use o HEARTBEAT da Cube.
mensagens = {s: pacote(181, 1, s, i) for s, i in enumerate(linhas, 1)}
print(mensagens[2])  # param1=45, param3 em V, param4=716
```

1. Identifique sistema e componente pelo HEARTBEAT do autopiloto. Use um único remetente de missão. Com o veículo parado e desarmado, baixe e preserve a missão anterior. O upload completo a substitui.
2. Envie `MISSION_COUNT` para a lista completa. No protocolo direto deste Rover, a sequência 0 é HOME. No exemplo são quatro entradas, incluindo HOME. Se sua biblioteca já monta HOME, evite duplicá-lo.
3. Responda a cada `MISSION_REQUEST_INT` ou `MISSION_REQUEST` do alvo com o item correspondente. Para a estação use `link.mav.send(mensagens[req.seq])` somente quando o índice corresponder. Atenda repetições com o mesmo conteúdo. Imponha prazo e limite de tentativas.
4. Exija `MISSION_ACK.type=0` e releia a missão com `MISSION_REQUEST_LIST` e `MISSION_REQUEST_INT`. Compare sequência, comando e parâmetros, admitindo 0,001 V para arredondamento. Finalize a leitura com ACK. Bloqueie a partida se houver divergência.

## 4. Confirme a execução e trate as falhas

Após a revisão, autorize a partida pelo operador e confirme o índice inicial. O rover executa a missão em **AUTO (10)**. Um ACK de upload confirma armazenamento. Para saber se o rover entrou e saiu, acompanhe o índice, a etapa e a conclusão, sempre filtrando o sistema e o componente da Cube.

| Mensagem recebida | Interpretação na IHM |
| --- | --- |
| `HEARTBEAT` e `MISSION_CURRENT` | Modo, armamento e sequência ativa. Mostre perda de link quando os dados vencerem. |
| `NAMED_VALUE_INT` com `ST_DOCK` ou `ST_EXIT` | Entrada ou saída solicitada. O valor é o ID ou −1. `ST_HELD` indica pausa com freio na sessão, ainda sem conclusão. |
| `ST_TIME` ou `ST_VOLTS` | Meta em segundos ou **milivolts**. Divida 53270 por 1000 para exibir 53,27 V. No item de missão use volts. |
| `STATUSTEXT` e `BATTERY_STATUS` | Progresso de CHARGE a cada 10 s e tensão da bateria de ID 0. Uma interrupção na confirmação da estação pode reiniciar a contagem. |
| `MISSION_ITEM_REACHED` e avanço de índice | Registre o item concluído. Correlacione com a ação esperada e os textos de conclusão. Em laços, registre cada passagem. |

A Cube publica a sessão a 5 Hz. Em `NAMED_VALUE_INT` da estação, `time_boot_ms` é o identificador da sessão. A IHM deve apenas observar os sinais `ST_*`. Deixe as respostas e os comandos de velocidade com o gerenciador embarcado, componente 195.

### Decida se o ciclo terminou

- Procure `DOCK complete`, `CHARGE: criterion reached` e `UNDOCK complete` conforme as etapas programadas. Para um plano que termina na estação ou na saída, confira a conclusão da missão e HOLD (4). **HOLD sozinho também pode indicar falha.** Se faltar evidência, mostre resultado indeterminado e confira os registros.
- Em `Station item rejected`, confira firmware, `ST_ENABLE`, armamento e disponibilidade de navegação. Em `Station: invalid sequence`, verifique se há novo DOCK ou deslocamento antes de UNDOCK.
- Em `Station aborted: HOLD`, suspenda a sequência da IHM. Verifique localização, estação, telemetria e serviços. Respeite a intervenção em MANUAL ou HOLD. Não rearme nem reinicie automaticamente.

### Teste sem movimentar o rover

```bash
cd ~/ardupilot/Rover/estacao
python3 -B -m unittest -v test_exemplo_integracao
python3 testar_sitl.py
```

Os testes usam `pymavlink`. O segundo comando requer o binário modificado em `build/sitl/bin/ardurover` na raiz do repositório. Ele simula as respostas da estação. Não valida a geometria do dock, o carregador físico nem o rádio. Consulte [operação no QGC](ESTACAO_QGC.md) e [lógica de estação da Cube](../../mode_station.cpp).
