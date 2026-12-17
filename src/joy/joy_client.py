'''
本机运行客户端，websockets传给wsl
'''
import pygame
from dataclasses import dataclass
import asyncio
import json
import websockets

@dataclass
class JoyConfig:
    joy_index: int = 0
    send_hz: int = 50
    ws_host: str = "172.30.2.0"  # 改成你的 WSL IP
    ws_port: int = 8765

joy_config = JoyConfig()

pygame.init()
pygame.joystick.init()
count = pygame.joystick.get_count()
if count == 0:
    print("没有找到手柄！")
    exit()

joy = pygame.joystick.Joystick(joy_config.joy_index)
joy.init()
print(f"手柄名称：{joy.get_name()}")
print(f"轴数量：{joy.get_numaxes()}")
print(f"按键数量：{joy.get_numbuttons()}")
print("===== 开始发送，Ctrl+C 退出 =====")

async def joy_send_loop():
    uri = f"ws://{joy_config.ws_host}:{joy_config.ws_port}"
    while True:
        try:
            async with websockets.connect(uri) as websocket:
                print("连接成功")
                while True:
                    pygame.event.pump()
                    hat_x, hat_y = joy.get_hat(0) if joy.get_numhats() > 0 else (0, 0)
                    data = {
                        "left_col": -round(joy.get_axis(1), 3),
                        "left_line": round(joy.get_axis(0), 3),
                        "right_col": -round(joy.get_axis(3), 3),
                        "right_line": round(joy.get_axis(2), 3),
                        "A": joy.get_button(0),
                        "B": joy.get_button(1),
                        "X": joy.get_button(2),
                        "Y": joy.get_button(3),
                        "L1": joy.get_button(4),
                        "R1": joy.get_button(5),
                        "L2": 0 if round(joy.get_axis(4), 3) < 0.8 else 1,
                        "R2": 0 if round(joy.get_axis(5), 3) < 0.8 else 1,
                        "UP": 1 if hat_y == 1 else 0,
                        "DOWN": 1 if hat_y == -1 else 0,
                        "LEFT": 1 if hat_x == -1 else 0,
                        "RIGHT": 1 if hat_x == 1 else 0,
                        "SELECT":joy.get_button(6),
                        "START":joy.get_button(7),
                        "LEFT_AXES":joy.get_button(8),
                        "RIGHT_AXES":joy.get_button(9),


                    }
                    await websocket.send(json.dumps(data))
                    await asyncio.sleep(1.0 / joy_config.send_hz)
        except Exception as e:
            print(f"连接断开，重试：{e}")
            await asyncio.sleep(0.5)

if __name__ == "__main__":
    asyncio.run(joy_send_loop())
