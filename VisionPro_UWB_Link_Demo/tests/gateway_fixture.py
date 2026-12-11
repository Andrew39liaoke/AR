"""Actual Python gateway fixture for the macOS NWConnection integration test."""
import asyncio
from pathlib import Path
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "gateway"))
from uwb_gateway import Gateway, SessionLog


async def main():
    with tempfile.TemporaryDirectory(prefix="uwblink-fixture-") as root:
        log = SessionLog(root)
        gateway = Gateway(log)
        server = await asyncio.start_server(gateway.handle_client, "127.0.0.1", 0)
        print(server.sockets[0].getsockname()[1], flush=True)
        source = asyncio.create_task(gateway.mock(60))
        try:
            async with server:
                await asyncio.sleep(2)
        finally:
            source.cancel()
            await asyncio.gather(source, return_exceptions=True)
            await gateway.close()
            log.close()


asyncio.run(main())
