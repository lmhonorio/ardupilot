"""Home geográfico para a telemetria. O controle de movimento usa o destino X,Y."""
import math
import time

from mavros_msgs.msg import HomePosition
from mavros_msgs.srv import CommandInt
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Float64

from controle_web import waypoint_gps


def coordinates(lat, lon):
    if (isinstance(lat, (float, int)) and isinstance(lon, (float, int)) and
            -90 <= lat <= 90 and -180 <= lon <= 180):
        x, y = round(lat*1e7), round(lon*1e7)
        if x or y:  # In ArduPilot sending (0,0) means use current position.
            return x, y


class HomeDestino:
    def __init__(self, node, meta):
        self.saved = meta.get('home_gps') or {}
        self.goal = meta['goal']
        self.fix = self.heading = self.alt = self.echo = None
        self.future = self.target = None
        self.sent_at = None
        self.status = 'aguardando referência global'
        self.client = node.create_client(CommandInt, '/mavros/cmd/command_int')
        def watch(topic, typ, key):
            node.create_subscription(typ, '/mavros/'+topic,
                lambda msg: setattr(self, key, (time.monotonic(), msg)), qos_profile_sensor_data)
        watch('global_position/global', NavSatFix, 'fix')
        watch('global_position/altitude_amsl', Float64, 'alt')
        watch('global_position/compass_hdg', Float64, 'heading')
        watch('home_position/home', HomePosition, 'echo')

    def step(self, pose, stamp):
        now = time.monotonic()
        if self.sent_at is not None:
            if self.echo and self.echo[0] >= self.sent_at:
                point = self.echo[1].geo
                if coordinates(point.latitude, point.longitude) == self.target:
                    self.status = 'confirmado pela Cube'
                    return self.status
            if self.future and self.future.done() and (self.future.exception() or not self.future.result().success):
                self.status = 'envio recusado pelo MAVROS'
            elif now-self.sent_at > 6:
                self.status = 'envio sem confirmação de HOME_POSITION'
            return self.status
        target = coordinates(self.saved.get('latitude'), self.saved.get('longitude'))
        if not target:
            fix, heading = self.fix, self.heading
            if not fix or not heading or now-min(fix[0], heading[0]) > 1:
                return self.status
            msg = fix[1]
            ts = msg.header.stamp
            if (msg.status.status < 0 or not coordinates(msg.latitude, msg.longitude) or
                    not 0 <= heading[1].data < 360 or abs(stamp-ts.sec-ts.nanosec*1e-9) > .3):
                return self.status
            try:
                target = coordinates(*waypoint_gps(self.goal, pose, dict(
                    lat=msg.latitude, lon=msg.longitude, heading=heading[1].data)))
            except (ValueError, OverflowError):
                return 'referência global fora do intervalo de projeção'
        if not target or not self.alt or now-self.alt[0] > 1 or not math.isfinite(self.alt[1].data):
            return self.status
        if not self.client.service_is_ready():
            self.status = 'serviço MAVROS indisponível'
            return self.status
        # GLOBAL/AMSL; COMMAND_INT preserves sub-metre lat/lon. Request once per job.
        req = CommandInt.Request(command=179, frame=0, x=target[0], y=target[1], z=self.alt[1].data)
        self.target, self.sent_at = target, now
        self.future = self.client.call_async(req)
        self.status = 'enviado; aguardando HOME_POSITION da Cube'
        return self.status
