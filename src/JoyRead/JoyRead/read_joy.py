import asyncio
import json
import websockets
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from src.config.config import JoyReadConfig
config=JoyReadConfig()
def json_to_joy(json_str):
    d = json_str
    msg = Joy()
    # 按你现在的顺序填充 axes
    msg.axes = [
        d["left_col"],
        d["left_line"],
        d["right_col"],
        d["right_line"],
    ]
    msg.buttons = [
        d["A"],
        d["B"],
        d["X"],
        d["Y"],
        d["L1"],
        d["R1"],
        d["L2"],
        d["R2"],
    ]
    return msg

class JoyRecvNode(Node):
    def __init__(self):
        super().__init__(config.node_name)
        self.pub = self.create_publisher(Joy, config.joy_topic, 10)

    def publish_twist(self, d):
        msg = json_to_joy(d)
        # 示例映射：左摇杆
        self.pub.publish(msg)

node = None

async def handler(websocket):
    node.get_logger().set_level(config.log_level)
    while True:
        raw = await websocket.recv()
        d = json.loads(raw)
        node.publish_twist(d)

async def serve_forever():
    async with websockets.serve(handler, config.adds, config.port):
        node.get_logger().info("连接成功")
        await asyncio.Future()

def main():
    global node
    rclpy.init()
    try:
        node = JoyRecvNode()  # 必须在 rclpy.init() 之后创建
        asyncio.run(serve_forever())
    finally:
        rclpy.shutdown()
if __name__ == "__main__":
    main()
