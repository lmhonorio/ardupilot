# Cube do rover · acionamento dos quatro C620 por CAN

O perfil está em [companion/cube/can](../../companion/cube/can/). O arquivo de entrada é `rover.lua` e as dependências estão em `modules/`. A base é o trabalho dos alunos na branch [auto-tunning-can, revisão 9db3cac](https://github.com/lmhonorio/ardupilot/tree/9db3cac3b9728fad903f9c240463e2f9c19cf226/Rover/scripts).

## O que a Cube da Rover-1 tinha em 11/12/2026

A leitura do cartão por MAVFTP encontrou `APM/scripts/rover-controlallocation.lua` com o mesmo SHA-256 da cópia PWM de bancada (`4418ca41…`). Ele chama `set_output_pwm_chan_timeout` nos canais 0 a 3. Os módulos do cartão eram `functions.lua` e `pid.lua`. A tabela de 997 parâmetros da Cube, consultada desarmada em MANUAL, mostrou os seguintes valores.

| Parâmetros | Valor lido | Interpretação |
| --- | --- | --- |
| `CAN_P1_DRIVER` / `CAN_D1_PROTOCOL` | 1 / 1 | CAN1 configurado para DroneCAN |
| `CAN_D1_UC_ESC_BM` / `CAN_D1_UC_SRV_BM` | 0 / 0 | Nenhuma saída de ESC ou servo selecionada nessas máscaras |
| `CAN_P2_DRIVER` / `CAN_D2_PROTOCOL` | 2 / 0 | CAN2 associado ao driver 2, com protocolo desabilitado |
| `CAN_D1_PROTOCOL2` / `CAN_D2_PROTOCOL2` | 0 / 0 | Sem protocolo secundário configurado |
| `CAN_P1_BITRATE` / `CAN_P2_BITRATE` | 1000000 / 1000000 | Ambos configurados a 1 Mbit/s |
| `SCR_ENABLE` / `SCR_USER5` / `SCR_USER1` | 1 / 2 / 0 | Scripting habilitado, rover selecionado, operação normal |
| `ESC_CAN`, `ESC_STAT`, `C620_CAN`, `MIXER_FREQ` | Ausentes | A Cube não expôs os parâmetros dos scripts CAN dos alunos |
| `SCR_HEAP_SIZE` / `SCR_VM_I_COUNT` | 204800 / 10000 | Com esse perfil, o SITL indicou memória insuficiente para carregar o pacote |

## O que muda no controle

- O mixer entrega comandos de lado esquerdo e direito ao driver dos alunos. Ele usa os encoders dos C620, o controle de velocidade por roda, as máscaras de lado e inversão e os limites de corrente da instalação. O perfil omite o módulo de propulsão PWM. As escritas de largura zero nas saídas MAIN 1 a 4 suprimem os pulsos que poderiam fazer o C620 sair do modo CAN.
- Em GUIDED, o mixer lê avanço e giro do ArduRover a cada 20 ms. Cada lado tem rampa de subida de 1 unidade normalizada por segundo e de descida de 2. Uma inversão passa pelo zero. Comando neutro, entrada inválida ou parada de emergência zeram imediatamente a referência. O sentido de avanço segue a configuração `THRO_INV` dos alunos, inclusive na ré de saída do dock.
- Em AUTO, o Lua reconhece a passagem por um waypoint comum e mantém o alinhamento por rumo codificado na altitude. A altitude `-1` indica passagem livre. HOME, recuo de índice, retomada de AUTO, missão inativa e os itens de entrega do docking não disparam STEERING por passagem de waypoint. A Raspberry continua responsável pela transferência AUTO → GUIDED e pelo retorno a HOLD. Quando o piloto seleciona STEERING, o mixer transmite a saída do ArduRover.
- O driver mantém a verificação de feedback e as rotinas de sintonia dos alunos. A falta do barramento ou do seletor `ESC_CAN=1` bloqueia o pré-armamento deste perfil. O software da Raspberry, incluindo o mapScan e o FAST-LIO, usa a mesma interface de comandos GUIDED.

## Condições para ativação na Cube física

1. Identifique o conector ligado aos quatro C620, a correspondência dos IDs com as rodas e a polaridade já validada pelos alunos (`ESC_LMASK`, `ESC_REV` e `THRO_INV`). A velocidade de rede e o nome do driver nos parâmetros não identificam a fiação. O perfil C620 precisa de um driver Scripting (protocolo 10) na porta dos motores.
2. Com a Cube desarmada, preserve uma cópia do cartão e dos parâmetros. O conjunto a instalar em `APM/scripts/` é o conteúdo de `companion/cube/can/`, com os módulos da mesma revisão. Mantenha o `system-start.lua` da placa para continuar registrando os parâmetros `BATT_SOC*`. Guarde os alocadores antigos fora do diretório de execução. O lançador detecta arquivos de versões conflitantes.
3. Verifique a memória disponível do modelo de Cube antes de alterar o orçamento do Lua. No SITL, `SCR_HEAP_SIZE=520000` e `SCR_VM_I_COUNT=100000` carregaram 13 módulos no boot. Os valores e o consumo de RAM da placa física precisam ser conferidos na própria placa.
4. Com a rede física configurada, confira no QGroundControl a identificação `r2612-manual-can`, o resumo dos módulos, o seletor `ESC_CAN` e o feedback de cada ESC. Valide a associação esquerda/direita, o sentido e a parada em bancada antes de testar uma missão de docking.

## Testar em MANUAL com uma roda sem feedback

O bit 3 de `ESC_OPT` permite testar individualmente os motores que respondem ao rádio em MANUAL, com `SCR_USER1=0` e `SCR_USER5=2`. Na configuração da Rover-1, habilitar esse bit muda `ESC_OPT` de `1` para `9`. Para voltar a exigir todos os motores também em MANUAL, volte a `1`. Em veículos com outras opções ativas, preserve os demais bits.

Com as rodas suspensas, confirme primeiro que os quatro campos de corrente do barramento estão em zero com o rover desarmado. Em MANUAL, o Lua aceita os IDs associados a funções de motor que tenham enviado feedback nos últimos 100 ms. Se um ID expirar, seu campo de corrente passa a zero e os demais continuam respondendo. Se ele voltar enquanto o stick estiver acionado, retorne aceleração e direção ao neutro para incluí-lo no próximo comando. A ausência de todas as rodas, a perda de RC, a chave de segurança ou a parada de emergência inibem o acionamento nesse teste. Com rodas ausentes, o veículo pode puxar para um lado no piso.

No inspetor MAVLink observe os valores `ESCn_ICMD` e `ESCn_RPM` de cada roda. A letra `n` representa o ID entre 1 e 4. A corrente solicitada e o giro medido permitem distinguir um ESC que recebe comando de uma roda que efetivamente girou. AUTO, GUIDED, docking e sintonia continuam com a exigência de feedback do conjunto completo.

## Repetir o teste sem movimentar o rover

No PC, a partir da raiz do repositório, execute com Lua 5.3. O simulador exercita o lançador, o mixer e o driver com quatro rodas simuladas. As verificações cobrem o comando efetivo de cada lado, os quadros CAN, a emergência, a perda de feedback e as mudanças de modo.

```bash
for caso in manual-speed manual-current docking no-bus can-disabled; do
  lua5.3 Rover/tests/can_sim.lua Rover/companion/cube/can "/tmp/rover-$caso.trace" "$caso" rover.lua || break
done
```

No ensaio de 11/12/2026, a perda simulada do feedback do ESC 2 zerou a corrente dos quatro motores após 100 ms. No cenário separado de autotuning, tanto a versão original dos alunos quanto a integrada encerraram o ensaio de yaw por oscilação excessiva. Esse ensaio não produziu ganhos de rumo validados.
