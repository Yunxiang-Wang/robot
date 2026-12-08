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
    async with websockets.serve(handler, config.service_port, config.service_port):
        await asyncio.Future()

if __name__ == "__main__":
    asyncio.run(main())
