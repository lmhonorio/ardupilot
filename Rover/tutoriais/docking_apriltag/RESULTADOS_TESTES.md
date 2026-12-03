# Validação — LiDAR + AprilTag/MJPEG

Data: **18/11/2026**. Resultados locais neste PC, sem atuação de veículo.

| Verificação | Resultado |
| --- | --- |
| 9 testes do novo módulo | Aprovados |
| 3 testes de integração da seleção do backend/identidade | Aprovados |
| 48 testes existentes de Mission Manager | Aprovados |
| 8 testes existentes dos perfis companion | Aprovados |
| Diagnóstico MJPEG real, 6 s | 41 imagens recebidas; nenhum AprilTag identificado |
| Sintaxe do instalador shell | Aprovada |
| Instalação e teste ARM64 na Pi | Imagem `rover-companion:apriltag` construída; 9 testes do módulo aprovados |
| MJPEG dentro do Docker da Pi, 20 s | 172 e 192 imagens em dois ensaios, nenhum AprilTag identificado; nenhum comando ao veículo |
| PNG e PDF da tag ID 0 | ID 0 detectado no PNG e na rasterização do PDF A4 |
| 12 testes existentes de saída em ré | Aprovados (3 m, sem giro, proteções de alinhamento/obstáculo) |
| Entrada/saída física com AprilTag + LiDAR | Não executada; faltam calibração e cadastro reais |

Os 9 testes novos cobrem: proteção contra configuração não validada, matrizes
inválidas/IDs duplicados/atraso inválido, detecção de pixels AprilTag reais gerados,
transformações câmera/base/estação com posições laterais e yaw de ambos os sinais,
rejeição de tag pequena ou divergente, isolamento de identidade por estação,
limites da fusão/tempo/movimento, expiração da imagem e leitor MJPEG com
reconexão e recusa de resolução diferente da calibração.

Os 3 testes de integração verificam que o perfil encaminha `--vision-config`
em vez de `--no-qr`, que a câmera HTTP substitui ROS/QR sem comandos pan/tilt,
e que a ausência/expiração da tag impede obter pose para entrada/saída.

Durante a implementação foram corrigidas duas incompatibilidades encontradas
nos testes: criação de DetectorParameters no OpenCV 4.6 e hipóteses IPPE próximas
a rotação de pi. A pose agora refina as hipóteses planares e inclui uma hipótese
iterativa submetida às mesmas verificações de qualidade/ambiguidade.

Repetir testes locais:

```bash
cd ~/ardupilot/Rover
PYTHONPATH=python /usr/bin/python3 -m unittest discover -s python/docking_apriltag/tests -v
source ros2/setup.bash
python -m unittest discover -s python/tests -p test_apriltag_integration.py -v
python -m unittest discover -s python/tests -p test_mission_manager.py -v
python -m unittest discover -s python/tests -p test_companion_profiles.py -v
PYTHONPATH="python/docking_lidar:$PYTHONPATH" python -m unittest discover -s python/tests -p test_exit_reverse_only.py -v
```

Diagnóstico sem controle:

```bash
cd ~/ardupilot/Rover
PYTHONPATH=python /usr/bin/python3 -m docking_apriltag.diagnostico \
  --config companion/config/docking_apriltag.yaml --seconds 20
```

Não foi medido erro real de posicionamento. Os GPS, K/D e extrínsecos no
YAML distribuído são exemplos; a tag ID 0 gerada mede 16 cm; não estão habilitados para comandar o veículo.
