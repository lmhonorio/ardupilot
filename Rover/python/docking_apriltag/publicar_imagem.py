"""Standalone AprilTag viewer for commissioning; stop when mission manager owns camera."""
import argparse
import re
import time
import rclpy
from rclpy.duration import Duration
from geometry_msgs.msg import PolygonStamped, Point32
from rclpy.qos import qos_profile_sensor_data
from .config import load
from .camera import MjpegCamera
from .detector import Detector
from .debug_image import DebugImage


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config',required=True)
    args=parser.parse_args()
    config=load(args.config)
    rclpy.init()
    node=rclpy.create_node('apriltag_visualizacao')
    debug=DebugImage(node,config)
    camera=None
    detector=Detector(config)
    tags = {tag['id']: tag for station in config['registry'] for tag in station['apriltags']}
    pixels = {i: node.create_publisher(PolygonStamped, f'/docking/apriltag_{i}/pixels', qos_profile_sensor_data)
             for i in tags}
    last=None; warning=0.
    next_discovery = 0.
    node.get_logger().info('Publicando /docking/debug/image/compressed quando houver assinantes')
    try:
        while rclpy.ok():
            rclpy.spin_once(node,timeout_sec=.02)
            if time.monotonic() >= next_discovery:
                # A station added to a map can request its pixel topic before it
                # is listed in the camera profile. Detection only needs the family.
                next_discovery = time.monotonic()+1.
                for name, types in node.get_topic_names_and_types():
                    topic = re.fullmatch(r'/docking/apriltag_(0|[1-9][0-9]{0,5})/pixels', name)
                    if topic and 'geometry_msgs/msg/PolygonStamped' in types:
                        tag_id = int(topic[1])
                        if tag_id not in pixels and tag_id < len(detector.dictionary.bytesList):
                            pixels[tag_id] = node.create_publisher(PolygonStamped, name, qos_profile_sensor_data)
                for tag_id in list(pixels.keys() - tags.keys()):
                    if not node.count_subscribers(f'/docking/apriltag_{tag_id}/pixels'):
                        node.destroy_publisher(pixels.pop(tag_id))
            wanted = [i for i, pub in pixels.items() if pub.get_subscription_count()]
            if debug.pub.get_subscription_count()==0 and not wanted:
                if camera is not None:
                    camera.close()
                    camera=None
                    last=None
                time.sleep(.1);continue
            try:
                if camera is None:
                    camera=MjpegCamera(config['camera'])
                frame,received,seq=camera.snapshot()
                if seq==last:continue
                last=seq
                found = detector.detect(frame)
                debug.submit(frame,found)
                # One MJPEG client serves the display and the onboard controller.
                for i in wanted:
                    if i not in found:
                        continue
                    msg = PolygonStamped()
                    msg.header.frame_id = 'docking_camera_optical'
                    age = time.monotonic() - received
                    msg.header.stamp = (node.get_clock().now() - Duration(seconds=age)).to_msg()
                    msg.polygon.points = [Point32(x=float(x), y=float(y)) for x,y in found[i]]
                    pixels[i].publish(msg)
                time.sleep(1/debug.hz)
            except Exception as exc:
                if time.monotonic()-warning>5:
                    node.get_logger().warning(str(exc));warning=time.monotonic()
                time.sleep(.1)
    except KeyboardInterrupt:pass
    finally:
        if camera is not None:camera.close()
        debug.close();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
