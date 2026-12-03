import time
import unittest
from unittest.mock import MagicMock
import cv2
import numpy as np
from builtin_interfaces.msg import Time
from docking_apriltag.debug_image import DebugImage


class Debug(unittest.TestCase):
    def test_subscribers_scaling_and_throttle(self):
        node=MagicMock()
        node.get_clock.return_value.now.return_value.to_msg.return_value=Time()
        pub=node.create_publisher.return_value
        pub.get_subscription_count.return_value=0
        debug=DebugImage(node,{'registry':[{'apriltags':[{'id':0}]}]})
        frame=np.zeros((1088,1088,3),np.uint8)
        detections={0:np.array([[100,100],[200,100],[200,200],[100,200]])}
        try:
            debug.submit(frame,detections)
            self.assertIsNone(debug.pending)
            pub.get_subscription_count.return_value=1
            debug.submit(frame,detections)
            for _ in range(100):
                if pub.publish.called:break
                time.sleep(.01)
            self.assertTrue(pub.publish.called)
            msg=pub.publish.call_args.args[0]
            im=cv2.imdecode(np.frombuffer(bytes(msg.data),np.uint8),cv2.IMREAD_COLOR)
            self.assertEqual(im.shape,(640,640,3))
            self.assertGreater(im.sum(),0)
            self.assertEqual(frame.sum(),0)
            count=pub.publish.call_count
            debug.submit(frame,detections)
            time.sleep(.02)
            self.assertEqual(pub.publish.call_count,count)
        finally:debug.close()

if __name__=='__main__':unittest.main()
