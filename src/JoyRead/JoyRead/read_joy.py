import asyncio
import json
import sys
from pathlib import Path

import websockets
import websockets.exceptions
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult
from sensor_msgs.msg import Joy
from src.config.config import JoyReadConfig,PARAM_CHECK_PERIOD,LOG_LEVEL
config=JoyReadConfig()

def json_to_joy(json_str):
    d = json_str
    msg = Joy()
    # 按你现在的顺序填充 axes；缺失字段按 0 处理，避免客户端未发送方向键时报错
    msg.axes = [
        float(d.get("left_col", 0.0)),
        float(d.get("left_line", 0.0)),
        float(d.get("right_col", 0.0)),
        float(d.get("right_line", 0.0)),
    ]
    msg.buttons = [
        int(d.get("A", 0)),
        int(d.get("B", 0)),
        int(d.get("X", 0)),
        int(d.get("Y", 0)),
        int(d.get("L1", 0)),
        int(d.get("R1", 0)),
        int(d.get("L2", 0)),
        int(d.get("R2", 0)),
        int(d.get("UP", 0)),
        int(d.get("DOWN", 0)),
        int(d.get("LEFT", 0)),
        int(d.get("RIGHT", 0)),
        int(d.get("SELECT", 0)),
        int(d.get("START", 0)),
        int(d.get("LEFT_AXES", 0)),
        int(d.get("RIGHT_AXES", 0)),
    ]
    return msg

class JoyRecvNode(Node):
    def __init__(self,config=config):
        super().__init__(config.node_name)
        self._param = {k:v for k, v in vars(config).items()}
        self.declare_param(self._param)
        self.get_logger().set_level(LOG_LEVEL)

        self.pub = self.create_publisher(Joy, self._param["joy_topic"], 10)
        self.create_timer(PARAM_CHECK_PERIOD, self._get_param)
    
    def declare_param(self,param):
        for k,v in param.items():
            self.declare_parameter(k,v)
    def _get_param(self,):
        for k,v in self._param.items():
            new_value=self.get_parameter(k).value
            if  new_value==self._param[k]:
                continue
            self.get_logger().info(f"参数从{self._param[k]}更改为{new_value}")
            self._param[k]=new_value

    def publish_twist(self, d):
        msg = json_to_joy(d)
        # 示例映射：左摇杆
        self.pub.publish(msg)

node = None

async def handler(websocket):
    node.get_logger().info("手柄 websocket 已连接")
    try:
        async for raw in websocket:
            try:
                d = json.loads(raw)
            except json.JSONDecodeError:
                node.get_logger().warn(f"收到非法 JSON，已忽略: {raw!r}")
                continue
            node.publish_twist(d)
    except websockets.exceptions.ConnectionClosed:
        pass
    finally:
        node.get_logger().warn("手柄 websocket 已断开")

async def serve_forever():
    loop = asyncio.get_running_loop()
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    server = None
    current_addr = None
    try:
        while True:
            # 后台 spin 一次：处理参数回调/定时器，且不阻塞事件循环
            await loop.run_in_executor(
                None, lambda: executor.spin_once(timeout_sec=0.05)
            )

            # 监听地址变了就重建 websocket 服务（端口无法原地修改，只能重绑）
            addr = (node._param["ws_adds"], int(node._param["ws_port"]))
            if addr != current_addr:
                if server is not None:
                    server.close()
                    await server.wait_closed()
                    node.get_logger().info("旧 websocket 服务已关闭")
                try:
                    server = await websockets.serve(handler, *addr)
                    current_addr = addr
                    node.get_logger().info(f"websocket 监听 ws://{addr[0]}:{addr[1]}")
                except OSError as e:
                    current_addr = None
                    node.get_logger().error(
                        f"监听 ws://{addr[0]}:{addr[1]} 失败: {e}，1 秒后重试"
                    )
                    await asyncio.sleep(1.0)
                    continue

            await asyncio.sleep(0.05)
    finally:
        if server is not None:
            server.close()
            await server.wait_closed()
        executor.remove_node(node)

def main():
    global node
    rclpy.init()
    try:
        node = JoyRecvNode()  # 必须在 rclpy.init() 之后创建
        asyncio.run(serve_forever())
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()
if __name__ == "__main__":
    main()
