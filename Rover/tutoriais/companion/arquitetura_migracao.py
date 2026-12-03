"""Desenho vetorial compartilhado pelo PDF A4 e pelo SVG do manual."""
from reportlab.graphics.shapes import Drawing, Polygon, PolyLine, Rect, String
from reportlab.lib.colors import HexColor

WIDTH, HEIGHT = 500, 463


def arquitetura():
    drawing = Drawing(WIDTH, HEIGHT)
    ink = HexColor('#163047')
    edge = HexColor('#425e70')
    blue = HexColor('#dcecf6')
    green = HexColor('#d9eee6')
    gold = HexColor('#fbecc9')

    def label(x, top, value, size=9, *, bold=False, centered=True):
        drawing.add(String(x, HEIGHT-top, value, fontName='Helvetica-Bold' if bold else 'Helvetica',
                           fontSize=size, fillColor=ink, textAnchor='middle' if centered else 'start'))

    def box(x, y, width, height, title, lines, fill):
        drawing.add(Rect(x, HEIGHT-y-height, width, height, rx=5, ry=5, fillColor=fill,
                         strokeColor=edge, strokeWidth=.8))
        label(x+width/2, y+16, title, 11, bold=True)
        for i, line in enumerate(lines):
            label(x+width/2, y+30+i*12, line)

    def arrow(*points):
        path = [(x, HEIGHT-y) for x, y in points]
        drawing.add(PolyLine([v for pair in path for v in pair], strokeColor=edge,
                             strokeWidth=1.3, fillColor=None))
        (ax, ay), (bx, by) = path[-2:]
        length = ((bx-ax)**2+(by-ay)**2)**.5
        dx, dy = (bx-ax)/length, (by-ay)/length
        drawing.add(Polygon([bx, by, bx-6*dx+3*dy, by-6*dy-3*dx,
                             bx-6*dx-3*dy, by-6*dy+3*dx], fillColor=edge, strokeColor=None))

    box(3, 2, 152, 52, 'MID360', ['Pontos e IMU', 'Ethernet direta à Pi'], blue)
    box(174, 2, 152, 52, 'Samsung', ['Imagem MJPEG', 'Wi-Fi do rover'], blue)
    box(345, 2, 152, 52, 'PC de operação', ['Mapa web e RViz', 'Ponte SSH para a Pi'], blue)

    drawing.add(Rect(1, HEIGHT-355, 498, 280, rx=8, ry=8, strokeColor=edge,
                     strokeWidth=1.2, fillColor=HexColor('#f5f9f8')))
    label(11, 91, 'RASPBERRY PI 5   /   ROS 2', bold=True, centered=False)
    box(12, 107, 138, 58, 'FAST-LIO', ['Driver Livox + adaptador', 'Pose e nuvem · domínio 21'], green)
    box(181, 107, 138, 58, 'Detector AprilTag', ['Decodifica o ID da estação', 'ROS 2 · domínio 20'], green)
    box(350, 107, 138, 58, 'Mapas por ID', ['Parede calibrada', 'mapas/<ID>.xy'], gold)
    arrow((79,54),(79,68),(160,68),(160,100),(81,100),(81,107))
    arrow((250,54),(250,107))
    arrow((421,54),(421,107))
    box(163, 190, 174, 52, 'rover-missao-dock', ['Confere o item da missão e o ID', 'Fixa o destino X,Y no mapa'], green)
    arrow((81,165),(81,180),(183,180),(183,190))
    arrow((250,165),(250,190))
    arrow((419,165),(419,180),(317,180),(317,190))
    box(12, 279, 196, 59, 'rover-docking-xy', ['Registra a nuvem no mapa', 'Calcula velocidade e giro'], green)
    box(301, 279, 186, 59, 'MAVROS + link serial', ['Estado, missão e modos da Cube', 'Comandos de velocidade · domínio 20'], green)
    arrow((81,180),(81,279))
    arrow((210,242),(210,258),(146,258),(146,279))
    arrow((382,279),(382,216),(337,216))
    arrow((208,307),(301,307))
    label(254,300,'Comandos',8)
    box(12, 380, 196, 56, 'QGroundControl no PC', ['Envia a missão e recebe telemetria', 'UDP 14550 no PC / 14558 na Pi'], blue)
    box(301, 380, 186, 56, 'Cube com ArduRover', ['Executa AUTO, GUIDED e HOLD', 'Direção e tração do rover'], gold)
    arrow((324,338),(324,362),(110,362),(110,380))
    arrow((133,380),(133,371),(343,371),(343,338))
    arrow((385,338),(385,380))
    arrow((403,380),(403,338))
    label(423,363,'USB',8)
    label(250,458,'O QGroundControl e o mapa web podem rodar no mesmo PC.',9)
    return drawing


def perfis():
    """Circuitos que complementam o docking físico, cada um com sua própria origem."""
    drawing = Drawing(500, 405)
    ink = HexColor('#163047')
    for top, heading, steps, transport in [
        (16, 'Bancada com companion remoto',
         [('PC · Gazebo', 'Sensores e física'), ('PC · SITL', 'ArduRover + MAVProxy'),
          ('Pi · companion', 'SLAM e gestão da missão')], ('Simulação', 'MAVLink')),
        (112, 'Perfil integrado por arquivo de missão',
         [('PC · ROS 2', 'StartMission / status'), ('Pi · mission_manager', 'Missão, entrada e saída'),
          ('Cube ou SITL', 'Executa a missão')], ('Serviço', 'MAVLink')),
        (208, 'Preparação de waypoint geográfico pelo mapa web',
         [('PC · mapa web', 'Ponto X,Y escolhido'), ('Pi · MAVROS', 'Missão + perfil mapa-auto'),
          ('Cube · AUTO', 'Último waypoint')], ('SSH', 'MAVLink')),
        (304, 'Vídeo opcional para a estação de operação',
         [('Samsung', 'Servidor de imagem'), ('PC · conversor', 'FFmpeg + MediaMTX'),
          ('QGroundControl', 'Vídeo na LAN')], ('MJPEG', 'RTSP')),
    ]:
        drawing.add(String(0, 405-top, heading, fontName='Helvetica-Bold',
                           fontSize=12, fillColor=ink))
        for i, (title, detail) in enumerate(steps):
            x = i*181
            y = 405-top-59
            drawing.add(Rect(x, y, 138, 42, rx=4, ry=4, fillColor=HexColor('#eaf1f4'),
                             strokeColor=ink, strokeWidth=.7))
            drawing.add(String(x+69,y+25,title,fontName='Helvetica-Bold',fontSize=9.5,
                               textAnchor='middle',fillColor=ink))
            drawing.add(String(x+69,y+10,detail,fontName='Helvetica',fontSize=9,
                               textAnchor='middle',fillColor=ink))
            if i < 2:
                drawing.add(PolyLine([x+138,y+20,x+180,y+20],strokeColor=ink,fillColor=None))
                drawing.add(Polygon([x+180,y+20,x+175,y+23,x+175,y+17],fillColor=ink,strokeColor=None))
                drawing.add(String(x+159,y+26,transport[i],fontName='Helvetica',fontSize=8,
                                   textAnchor='middle',fillColor=ink))
    return drawing
