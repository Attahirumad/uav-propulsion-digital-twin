"""Local MQTT broker for the twin (no internet needed). Listens on 0.0.0.0:1883.

    python tools/start_broker.py

The ESP32 connects to this laptop's IP; MATLAB and the emulator use localhost.
Swap for Mosquitto in deployment (docker-compose.yml) - same topics, same port.
"""
import asyncio
import logging

from amqtt.broker import Broker

CONFIG = {
    "listeners": {"default": {"type": "tcp", "bind": "0.0.0.0:1883", "max_connections": 50}},
    "sys_interval": 0,
    "auth": {"allow-anonymous": True, "plugins": ["auth_anonymous"]},
    "topic-check": {"enabled": False},
}


async def main():
    broker = Broker(CONFIG)
    await broker.start()
    print("MQTT broker running on 0.0.0.0:1883  (Ctrl+C to stop)", flush=True)
    while True:
        await asyncio.sleep(3600)


if __name__ == "__main__":
    logging.basicConfig(level=logging.WARNING)
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
