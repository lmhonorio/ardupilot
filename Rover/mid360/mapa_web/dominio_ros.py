"""Cria um nó com executor próprio em um domínio ROS 2 explícito."""
import contextlib
import threading

import rclpy
from rclpy.context import Context
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor


@contextlib.contextmanager
def domain(name, number):
    ctx = Context()
    rclpy.init(context=ctx, domain_id=number)
    node = rclpy.create_node(name, context=ctx)
    executor = SingleThreadedExecutor(context=ctx)
    executor.add_node(node)
    stop = threading.Event()
    def spin():
        try:
            while not stop.is_set() and ctx.ok():
                executor.spin_once(timeout_sec=.2)
        except ExternalShutdownException:
            pass
    thread = threading.Thread(target=spin, daemon=True)
    thread.start()
    try:
        yield node
    finally:
        stop.set()
        executor.wake()
        thread.join()
        executor.shutdown()
        node.destroy_node()
        ctx.try_shutdown()
