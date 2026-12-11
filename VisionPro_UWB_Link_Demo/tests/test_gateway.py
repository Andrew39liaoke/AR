import asyncio
import base64
import json
from pathlib import Path
import queue
import sys
import types
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "gateway"))
from uwb_gateway import Gateway, MAX_LINE_BYTES, SerialFramer, arguments, parse_serial_line, parse_uwb3_line

UWB3_OK = b"$UWB3,1,0EEB8EFB,377,0,1,1,OK,1,37609276,37621585,37615430,37629979,29,1.935,1.935,-78.55,-92.97,1,0*3778"
UWB3_TIMEOUT = b"$UWB3,1,0EEB8EFB,378,0,2,0,RESP_TIMEOUT,0,0,0,0,37734979,0,nan,nan,nan,nan,0,0*2A68"


class UWB3Tests(unittest.TestCase):
    def test_observed_packet_maps_node_and_records_assumption(self):
        parsed = parse_uwb3_line(UWB3_OK)
        self.assertEqual((parsed["kind"], parsed["anchor"], parsed["distance"]), ("range", "A", 1.935))
        self.assertEqual(parsed["serial"]["raw_line"], UWB3_OK.decode())
        self.assertEqual(parsed["serial"]["device_seq"], 377)
        self.assertEqual(parsed["serial"]["distance_unit_assumed"], "m")
        self.assertFalse(parsed["serial"]["checksum_validated"])

    def test_timeout_does_not_produce_zero_or_nan_distance(self):
        parsed = parse_uwb3_line(UWB3_TIMEOUT)
        self.assertEqual(parsed["kind"], "status")
        self.assertEqual(parsed["serial"]["device_status"], "RESP_TIMEOUT")
        self.assertNotIn("distance", parsed)

    def test_info_and_observed_duplicate_prefix(self):
        self.assertEqual(parse_uwb3_line(b"$UWB3INFO,1,0EEB8EFB,0,TAG,115200,200,TIM5_US,RF1,M0*0285")["kind"], "info")
        self.assertEqual(parse_uwb3_line(b"$UWB3" + UWB3_OK)["distance"], 1.935)

    def test_unknown_layout_invalid_success_values_and_bad_suffix_are_rejected(self):
        for raw in (UWB3_OK.replace(b",1.935,", b",nan,", 1),
                    UWB3_OK.replace(b",1.935,", b",-2,", 1),
                    UWB3_OK.replace(b"$UWB3,1,", b"$UWB3,2,", 1),
                    UWB3_OK[:-1], b"garbage" + UWB3_OK, b"A,3.2"):
            with self.subTest(raw=raw[:40]), self.assertRaises(ValueError):
                parse_uwb3_line(raw)

    def test_csv_remains_default_and_uwb3_is_explicit(self):
        self.assertEqual(arguments([]).serial_format, "normalized_csv")
        args = arguments(["--mode", "serial", "--serial-port", "fake", "--serial-format", "uwb3"])
        self.assertEqual(args.serial_format, "uwb3")


class MemoryLog:
    def __init__(self):
        self.records = []

    def write(self, name, value):
        self.records.append((name, value))

    def event(self, event, **fields):
        self.write("events", dict(event=event, **fields))


class ParsingTests(unittest.IsolatedAsyncioTestCase):
    def test_normalized_serial_only(self):
        self.assertEqual(parse_serial_line(b"A,3.42\r\n"), ("A", 3.42))
        self.assertEqual(parse_serial_line(b"B,0"), ("B", 0))

    def test_reject_unknown_firmware_and_invalid_values(self):
        for raw in (b"JS0010ABC", b"A,nan", b"A,inf", b"A,-1", b"A,2,3",
                    b"A/other,2", b"\xff,2", b"A," + b"1" * MAX_LINE_BYTES):
            with self.subTest(raw=raw[:30]), self.assertRaises((ValueError, UnicodeError)):
                parse_serial_line(raw)

    def test_framer_fragments_multiple_lines_and_recovers_after_overflow(self):
        framer = SerialFramer()
        self.assertEqual(list(framer.feed(b"A,3")), [])
        self.assertEqual(list(framer.feed(b".2\nB,4\nC")), [b"A,3.2", b"B,4"])
        self.assertEqual(list(framer.feed(b"x" * (MAX_LINE_BYTES + 1))), [None])
        self.assertEqual(list(framer.feed(b"trailing\nA,5\n")), [b"A,5"])

    def test_bad_cli_is_rejected_before_startup(self):
        for args in (["--hz", "nan"], ["--hz", "0"], ["--tcp-port", "0"],
                     ["--mode", "serial"], ["--tag-id", "a/b"], ["--baudrate", "0"]):
            with self.subTest(args=args), patch("sys.stderr"), self.assertRaises(SystemExit):
                arguments(args)

    async def test_slow_client_does_not_stall_other_clients(self):
        class Writer:
            closed = False
            def get_extra_info(self, _): return "test-peer"
            def close(self): self.closed = True
        gateway = Gateway(MemoryLog(), queue_size=1)
        slow, healthy = Writer(), Writer()
        slow_queue, healthy_queue = asyncio.Queue(maxsize=1), asyncio.Queue(maxsize=2)
        gateway.clients = {slow: slow_queue, healthy: healthy_queue}
        gateway.publish("A", 1, "mock")
        gateway.publish("B", 2, "mock")
        self.assertTrue(slow.closed)
        self.assertNotIn(slow, gateway.clients)
        self.assertEqual(healthy_queue.qsize(), 2)
        self.assertFalse(healthy.closed)


class NetworkTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.log = MemoryLog()
        self.gateway = Gateway(self.log)
        self.server = await asyncio.start_server(self.gateway.handle_client, "127.0.0.1", 0)
        self.port = self.server.sockets[0].getsockname()[1]
        self.writers = []

    async def asyncTearDown(self):
        self.server.close()
        await self.server.wait_closed()
        for writer in self.writers:
            writer.close()
            await writer.wait_closed()
        await self.gateway.close()

    async def connect(self):
        reader, writer = await asyncio.open_connection("127.0.0.1", self.port)
        self.writers.append(writer)
        return reader

    async def wait_for(self, predicate):
        for _ in range(200):
            if predicate(): return
            await asyncio.sleep(0.01)
        self.fail("timed out waiting for gateway state")

    async def test_fanout_same_sequence_and_disconnect_isolation(self):
        first, second = await self.connect(), await self.connect()
        await self.wait_for(lambda: len(self.gateway.clients) == 2)
        expected = self.gateway.publish("A", 3.42, "mock")
        for reader in (first, second):
            actual = json.loads(await asyncio.wait_for(reader.readline(), 1))
            self.assertEqual(actual, expected)
            self.assertIsInstance(actual["distance_m"], float)
            self.assertIsInstance(actual["gateway_time_ns"], int)
        self.writers[0].close()
        await self.writers[0].wait_closed()
        await self.wait_for(lambda: len(self.gateway.clients) == 1)
        self.gateway.publish("B", 2.3, "mock")
        self.assertEqual(json.loads(await asyncio.wait_for(second.readline(), 1))["seq"], 2)

    async def test_mock_rotates_three_independent_anchors(self):
        reader = await self.connect()
        await self.wait_for(lambda: len(self.gateway.clients) == 1)
        source = asyncio.create_task(self.gateway.mock(100))
        try:
            rows = [json.loads(await asyncio.wait_for(reader.readline(), 1)) for _ in range(9)]
        finally:
            source.cancel()
            await asyncio.gather(source, return_exceptions=True)
        self.assertEqual([row["anchor_id"] for row in rows], list("ABCABCABC"))
        self.assertEqual([row["seq"] for row in rows], list(range(1, 10)))
        self.assertEqual({row["source"] for row in rows}, {"mock"})

    async def test_serial_input_adapter_to_real_tcp_and_raw_log(self):
        chunks = queue.Queue()
        class SerialDevice:
            in_waiting = 0
            closed = False
            def read(self, _):
                try: return chunks.get(timeout=0.05)
                except queue.Empty: return b""
            def close(self): self.closed = True
        device = SerialDevice()
        reader = await self.connect()
        await self.wait_for(lambda: len(self.gateway.clients) == 1)
        raw_chunks = [b"A,1", b".25\nJS0010fake\nB,nan\n", b"B,2.75\r\nC,0\n"]
        with patch.dict(sys.modules, {"serial": types.SimpleNamespace(Serial=lambda *a, **k: device)}):
            source = asyncio.create_task(self.gateway.serial("fake", 115200))
            try:
                for chunk in raw_chunks: chunks.put(chunk)
                rows = [json.loads(await asyncio.wait_for(reader.readline(), 2)) for _ in range(3)]
            finally:
                source.cancel()
                await asyncio.gather(source, return_exceptions=True)
        self.assertEqual([row["distance_m"] for row in rows], [1.25, 2.75, 0])
        self.assertEqual([row["source"] for row in rows], ["serial_normalized"] * 3)
        errors = [row for name, row in self.log.records if row.get("event") == "serial_parse_error"]
        self.assertEqual(len(errors), 2)
        raw = b"".join(base64.b64decode(row["bytes_base64"]) for name, row in self.log.records if name == "serial_raw")
        self.assertEqual(raw, b"".join(raw_chunks))
        self.assertTrue(device.closed)

    async def test_uwb3_fragmented_serial_to_tcp_preserves_raw_and_skips_timeout(self):
        chunks = queue.Queue()
        class SerialDevice:
            in_waiting = 0
            def read(self, _):
                try: return chunks.get(timeout=0.05)
                except queue.Empty: return b""
            def close(self): pass
        reader = await self.connect()
        await self.wait_for(lambda: len(self.gateway.clients) == 1)
        with patch.dict(sys.modules, {"serial": types.SimpleNamespace(Serial=lambda *a, **k: SerialDevice())}):
            source = asyncio.create_task(self.gateway.serial("fake", 115200, "uwb3"))
            try:
                chunks.put(UWB3_OK[:30])
                chunks.put(UWB3_OK[30:] + b"\r\n" + UWB3_TIMEOUT + b"\r\n")
                chunks.put(UWB3_OK + b"\n")
                rows = [json.loads(await asyncio.wait_for(reader.readline(), 2)) for _ in range(2)]
            finally:
                source.cancel()
                await asyncio.gather(source, return_exceptions=True)
        self.assertEqual([row["seq"] for row in rows], [1, 2])
        self.assertEqual([row["anchor_id"] for row in rows], ["A", "A"])
        self.assertEqual([row["distance_m"] for row in rows], [1.935, 1.935])
        self.assertEqual(rows[0]["source"], "serial_normalized")
        self.assertEqual(rows[0]["serial"]["raw_line"], UWB3_OK.decode())
        self.assertTrue(any(row.get("event") == "device_status" for _, row in self.log.records))


if __name__ == "__main__":
    unittest.main()
