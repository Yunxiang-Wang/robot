import asyncio
import json
import websockets
from src.config.config import JoyServiceConfig
config=JoyServiceConfig()
async def handler(websocket):
    print("客户端连上了")
    while True:
        raw = await websocket.recv()
        d = json.loads(raw)
        print("收到手柄数据：", d)

async def main():
    # 注意：websockets.serve 的第一个参数是地址，第二个是端口
    async with websockets.serve(handler, config.ws_adds, config.ws_port):
        print(f"websocket 监听 ws://{config.ws_adds}:{config.ws_port}")
        await asyncio.Future()

if __name__ == "__main__":
    asyncio.run(main())
