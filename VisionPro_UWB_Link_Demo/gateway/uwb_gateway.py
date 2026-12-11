#!/usr/bin/env python3
"""UWB range -> TCP/NDJSON gateway. Python 3.9+, no dependencies in mock mode."""
import argparse
import asyncio
import base64
import contextlib
import datetime
import json
import math
from pathlib import Path
import re
import signal
import sys
import time
import uuid

MAX_LINE_BYTES = 4096
ID_PATTERN = re.compile(r"[A-Za-z0-9_.:-]{1,64}\Z")


def identifier(value):
    if not ID_PATTERN.fullmatch(value):
        raise ValueError("ID must be 1–64 ASCII letters/digits or _ . : -")
    return value


def parse_serial_line(raw):
    """Only normalized CSV is supported. Never guess Qorvo CLI/UCI fields."""
    if len(raw) > MAX_LINE_BYTES:
        raise ValueError("serial line too long")
    fields = raw.decode("utf-8", errors="strict").strip().split(",")
    if len(fields) != 2:
        raise ValueError("expected normalized CSV: anchor_id,distance_m")
    anchor = identifier(fields[0].strip())
    distance = float(fields[1].strip())
    if not math.isfinite(distance) or distance < 0:
        raise ValueError("distance must be finite and >= 0 metres")
    return anchor, distance


def parse_uwb3_line(raw):
    """Explicit flow-test adapter for observed 20-column $UWB3 records.

    The user authorizes treating column 15 as metres. This is not a verified
    firmware specification. Preserve the original line and this assumption.
    """
    if len(raw) > MAX_LINE_BYTES:
        raise ValueError("serial line too long")
    original = raw.decode("utf-8", errors="strict").strip()
    text = original
    if text.startswith("$UWB3$UWB3,"):
        text = text[len("$UWB3"):]
    body, separator, checksum = text.rpartition("*")
    if not separator or not re.fullmatch(r"[0-9A-Fa-f]{4}", checksum):
        raise ValueError("expected UWB3 line with four-digit checksum suffix")
    fields = body.split(",")
    if fields[0] == "$UWB3INFO":
        return dict(kind="info", raw_line=original)
    if len(fields) != 20 or fields[0] != "$UWB3" or fields[1] != "1":
        raise ValueError("expected observed UWB3 v1, 20-column layout")
    node = identifier(fields[5])
    device_seq = int(fields[3])
    if device_seq < 0:
        raise ValueError("negative device sequence")
    metadata = dict(format="uwb3", distance_unit_assumed="m", distance_column=15,
                    device_session=identifier(fields[2]), device_seq=device_seq,
                    device_node_id=node, device_status=identifier(fields[7]),
                    raw_line=original, checksum=checksum, checksum_validated=False)
    if fields[7] != "OK" or fields[6] != "1" or fields[8] != "1":
        return dict(kind="status", serial=metadata)
    distance = float(fields[14])
    if not math.isfinite(distance) or distance < 0:
        raise ValueError("UWB3 distance column must be finite and >= 0")
    # Explicit display labels for this demo, not surveyed anchor identities.
    anchor = {"1": "A", "2": "B", "3": "C"}.get(node, node)
    return dict(kind="range", anchor=anchor, distance=distance, serial=metadata)


class SerialFramer:
    """Bound partial lines; recover only after the next newline on overflow."""
    def __init__(self):
        self.buffer = bytearray()
        self.discarding = False

    def feed(self, chunk):
        for byte in chunk:
            if byte == 10:
                if not self.discarding:
                    yield bytes(self.buffer)
                self.buffer.clear()
                self.discarding = False
            elif not self.discarding:
                self.buffer.append(byte)
                if len(self.buffer) > MAX_LINE_BYTES:
                    self.buffer.clear()
                    self.discarding = True
                    yield None  # One error per oversized line.


class SessionLog:
    def __init__(self, root):
        stamp = datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        self.directory = Path(root) / (stamp + "-" + uuid.uuid4().hex[:8])
        self.directory.mkdir(parents=True, exist_ok=False)
        self.files = {}

    def write(self, name, value):
        if name not in self.files:
            self.files[name] = (self.directory / (name + ".ndjson")).open("a", encoding="utf-8")
        self.files[name].write(json.dumps(value, ensure_ascii=False, allow_nan=False) + "\n")
        self.files[name].flush()

    def event(self, event, **fields):
        value = dict(event=event, gateway_time_ns=time.time_ns(), **fields)
        self.write("events", value)
        print(json.dumps(value, ensure_ascii=False), flush=True)

    def close(self):
        for handle in self.files.values():
            handle.close()


class Gateway:
    def __init__(self, log, tag_id="T01", queue_size=256):
        self.log = log
        self.tag_id = identifier(tag_id)
        self.queue_size = queue_size
        self.clients = {}  # Each client has its own bounded send queue.
        self.client_tasks = set()
        self.seq = 0

    def publish(self, anchor, distance, source, serial_metadata=None):
        identifier(anchor)
        if not math.isfinite(distance) or distance < 0:
            raise ValueError("invalid distance")
        self.seq += 1
        message = dict(schema_version=1, type="uwb_range", source=source,
                       tag_id=self.tag_id, anchor_id=anchor, distance_m=distance,
                       seq=self.seq, gateway_time_ns=time.time_ns())
        if serial_metadata is not None:
            message["serial"] = serial_metadata
        line = (json.dumps(message, separators=(",", ":"), allow_nan=False) + "\n").encode()
        self.log.write("forwarded", message)
        for writer, queue in list(self.clients.items()):
            if queue.full():
                # No global backpressure or silent per-client drops.
                self.log.event("slow_client_disconnected", peer=str(writer.get_extra_info("peername")))
                del self.clients[writer]
                writer.close()
            else:
                queue.put_nowait(line)
        return message

    async def handle_client(self, reader, writer):
        task = asyncio.current_task()
        self.client_tasks.add(task)
        queue = asyncio.Queue(maxsize=self.queue_size)
        self.clients[writer] = queue
        peer = str(writer.get_extra_info("peername"))
        self.log.event("client_connected", peer=peer, seq=self.seq)

        async def send():
            while True:
                line = await queue.get()
                writer.write(line)
                await asyncio.wait_for(writer.drain(), timeout=5)

        async def monitor():
            while await reader.read(1024):
                pass  # This demo has no upstream command protocol.

        workers = [asyncio.create_task(send()), asyncio.create_task(monitor())]
        try:
            done, _ = await asyncio.wait(workers, return_when=asyncio.FIRST_COMPLETED)
            for worker in done:
                worker.result()
        except (ConnectionError, OSError, asyncio.TimeoutError) as error:
            self.log.event("client_error", peer=peer, error=str(error))
        finally:
            for worker in workers:
                worker.cancel()
            await asyncio.gather(*workers, return_exceptions=True)
            self.clients.pop(writer, None)
            writer.close()
            with contextlib.suppress(ConnectionError, OSError):
                await writer.wait_closed()
            self.log.event("client_disconnected", peer=peer, seq=self.seq)
            self.client_tasks.discard(task)

    async def close(self):
        tasks = list(self.client_tasks)
        for task in tasks:
            task.cancel()
        await asyncio.gather(*tasks, return_exceptions=True)

    async def mock(self, hz):
        index = 0
        started = time.monotonic()
        while True:
            anchor = ("A", "B", "C")[index % 3]
            phase = time.monotonic() - started
            distance = (3.4, 5.2, 4.6)[index % 3] + 0.25 * math.sin(phase + index % 3)
            self.publish(anchor, round(distance, 4), "mock")
            index += 1
            await asyncio.sleep(1 / hz)  # Total rate, not per-anchor rate.

    async def serial(self, port, baudrate, serial_format="normalized_csv"):
        try:
            import serial
        except ImportError as error:
            raise RuntimeError("serial mode requires: python3 -m pip install -r gateway/requirements.txt") from error
        device = serial.Serial(port, baudrate=baudrate, timeout=0.25)
        framer = SerialFramer()
        self.log.event("serial_opened", port=port, baudrate=baudrate,
                       serial_format=serial_format, distance_unit_assumed=serial_format == "uwb3")
        try:
            while True:
                chunk = await asyncio.to_thread(device.read, min(4096, max(1, device.in_waiting)))
                if not chunk:
                    continue
                # Base64 preserves every original byte, even invalid UTF-8 or binary logs.
                self.log.write("serial_raw", dict(gateway_time_ns=time.time_ns(),
                                                 bytes_base64=base64.b64encode(chunk).decode("ascii")))
                for raw in framer.feed(chunk):
                    try:
                        if raw is None:
                            raise ValueError("serial line exceeded 4096 bytes; discarded through newline")
                        if serial_format == "uwb3":
                            parsed = parse_uwb3_line(raw)
                            if parsed["kind"] == "info":
                                self.log.event("device_info", raw_line=parsed["raw_line"])
                                continue
                            parsed["serial"]["received_time_ns"] = time.time_ns()
                            if parsed["kind"] == "status":
                                self.log.event("device_status", serial=parsed["serial"])
                                continue
                            anchor, distance = parsed["anchor"], parsed["distance"]
                            metadata = parsed["serial"]
                        else:
                            anchor, distance = parse_serial_line(raw)
                            metadata = None
                    except (ValueError, UnicodeError) as error:
                        self.log.event("serial_parse_error", error=str(error))
                    else:
                        self.publish(anchor, distance, "serial_normalized", metadata)
        finally:
            device.close()
            self.log.event("serial_closed", incomplete_bytes=len(framer.buffer))


async def run(args):
    log = SessionLog(args.log_dir)
    gateway = Gateway(log, args.tag_id)
    stopped = asyncio.Event()
    loop = asyncio.get_running_loop()
    installed_signals = []
    for sig in (signal.SIGINT, signal.SIGTERM):
        try:
            loop.add_signal_handler(sig, stopped.set)
            installed_signals.append(sig)
        except NotImplementedError:  # Windows: asyncio.run handles Ctrl+C.
            pass
    source = stop_task = None
    try:
        server = await asyncio.start_server(gateway.handle_client, args.bind, args.tcp_port)
        async with server:
            log.event("listening", addresses=[str(s.getsockname()) for s in server.sockets],
                      mode=args.mode, tag_id=args.tag_id, log_dir=str(log.directory), hz=args.hz)
            source = asyncio.create_task(gateway.mock(args.hz) if args.mode == "mock"
                                         else gateway.serial(args.serial_port, args.baudrate, args.serial_format))
            stop_task = asyncio.create_task(stopped.wait())
            done, _ = await asyncio.wait([source, stop_task], return_when=asyncio.FIRST_COMPLETED)
            if source in done:
                source.result()  # A broken serial device stops the service visibly.
    except Exception as error:
        log.event("fatal_error", error=str(error))
        raise
    finally:
        for task in (source, stop_task):
            if task is not None:
                task.cancel()
        await asyncio.gather(*(t for t in (source, stop_task) if t is not None), return_exceptions=True)
        await gateway.close()
        log.event("stopped", generated_messages=gateway.seq)
        log.close()
        for sig in installed_signals:
            loop.remove_signal_handler(sig)


def arguments(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("mock", "serial"), default="mock")
    parser.add_argument("--bind", default="0.0.0.0")
    parser.add_argument("--tcp-port", type=int, default=8765)
    parser.add_argument("--hz", type=float, default=10, help="mock total messages/sec; A/B/C rotate")
    parser.add_argument("--tag-id", default="T01")
    parser.add_argument("--serial-port")
    parser.add_argument("--baudrate", type=int, default=115200)
    parser.add_argument("--serial-format", choices=("normalized_csv", "uwb3"), default="normalized_csv",
                        help="uwb3: flow test; observed column 15 is assumed to be metres; node 1/2/3 -> A/B/C")
    parser.add_argument("--log-dir", default="logs")
    args = parser.parse_args(argv)
    if not 1 <= args.tcp_port <= 65535:
        parser.error("--tcp-port must be 1..65535")
    if not math.isfinite(args.hz) or not 0 < args.hz <= 1000:
        parser.error("--hz must be finite and > 0, <= 1000")
    if args.baudrate <= 0:
        parser.error("--baudrate must be positive")
    try:
        identifier(args.tag_id)
    except ValueError as error:
        parser.error(str(error))
    if args.mode == "serial" and not args.serial_port:
        parser.error("--serial-port is required for serial mode")
    return args


if __name__ == "__main__":
    try:
        asyncio.run(run(arguments()))
    except KeyboardInterrupt:
        pass
    except Exception as error:
        print("Gateway stopped: " + str(error), file=sys.stderr)
        sys.exit(1)
