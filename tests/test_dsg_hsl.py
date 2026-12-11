"""Gearbox (DQ250 MQB) high-speed logging: protocol client, USB link sharing, logger.

The fake TCU below follows the request/answer rules of the BinToolz "DQ250 HSL" patch
handler (service 0x29) as read from its code; the same client was also run against the
patch code itself in an emulator (simos-research, scripts/dsg_hsl_emulate.py).
"""

import os
import queue
import struct
import tempfile
import threading
import time
import unittest

from lib import dsg_hsl
from lib.connections import usb_isotp_connection

HEAP = 0xD0005F2C


class FakeTCU:
    def __init__(self, software=b"4940"):
        self.ram = {}
        self.software = software
        self.poke(HEAP, struct.pack("<II", 0xD000A21C, 0xD000DF00))

    def poke(self, addr, data):
        for i, b in enumerate(data):
            self.ram[addr + i] = b

    def peek(self, addr, n):
        return bytes(self.ram.get(addr + i, 0) for i in range(n))

    def handle(self, req):
        if req == b"\x22\xf1\x89":
            return b"\x62\xf1\x89" + self.software
        if req[0] != 0x29:
            return bytes([0x7F, req[0], 0x11])
        body = req[1:]
        n = len(body)
        if n == 0:
            return b"\x7f\x29\x13"
        sub = body[0]
        if n == 1:
            return b"\x69\x00" if sub & 0x7F == 0 else b"\x7f\x29\x12"
        if sub == 1:
            return b"\x69\x01\x01\xff"
        if sub == 2:
            ln = int.from_bytes(body[5:7], "big") if n >= 7 else 0
            if n < 7 or ln == 0 or n - 7 != ln:
                return b"\x7f\x29\x13"
            self.poke(int.from_bytes(body[1:5], "big"), body[7:])
            return b"\x69" + body[5:7]
        if sub == 3:
            if n != 7:
                return b"\x7f\x29\x13"
            ln = int.from_bytes(body[5:7], "big")
            if ln >= 0x200:
                return b"\x7f\x29\x14"
            return b"\x69" + self.peek(int.from_bytes(body[1:5], "big"), ln)
        if sub == 4:
            if n != 7:
                return b"\x7f\x29\x13"
            table = int.from_bytes(body[1:5], "big")
            count = int.from_bytes(body[5:7], "big")
            out = b""
            for i in range(count):
                ln = self.ram.get(table + 5 * i, 0)
                if ln == 0:
                    break
                if len(out) + ln >= 0x200:
                    return b"\x7f\x29\x14"
                addr = int.from_bytes(self.peek(table + 5 * i + 1, 4), "big")
                out += self.peek(addr, ln)
            return b"\x69" + out
        return b"\x7f\x29\x12"


class FakeConn:
    def __init__(self, tcu):
        self.tcu = tcu
        self.q = queue.Queue()

    def send(self, payload):
        self.q.put(self.tcu.handle(bytes(payload)))

    def wait_frame(self, timeout=None):
        return self.q.get(timeout=timeout)


PARAMS_CSV = """Name,Unit,Equation,Format,Address,Length,Signed,Type,ProgMin,ProgMax,WarnMin,WarnMax,Smoothing,Enabled,Tabs,Assign To
Clutch 1 Pressure,bar,x / 100,%01.1f,0xd00032a8,2,TRUE,int,0,20,-10,200,0,TRUE,,
Clutch Status,,x,%01.0f,0xd00033ac,1,FALSE,int,0,5,-100,1000,0,TRUE,,
Output Shaft Speed,RPM,x,%01.0f,0xd00031cc,4,FALSE,float,0,8000,-1000,100000,0,TRUE,,
Clutch 1 Slip,RPM,x,%01.0f,0xd000318c,4,FALSE,int,0,1000,-1000,10000,0,TRUE,,dsg_slip
Disabled,,x,%01.0f,0xd0003000,2,FALSE,int,0,1,0,1,0,FALSE,,
"""


def write_params(directory, name="dsg.csv"):
    path = os.path.join(directory, name)
    with open(path, "w") as f:
        f.write(PARAMS_CSV)
    return path


def fill_values(tcu):
    tcu.poke(0xD00032A8, (-1234).to_bytes(2, "little", signed=True))
    tcu.poke(0xD00033AC, b"\x03")
    tcu.poke(0xD00031CC, struct.pack("<f", 2345.5))
    tcu.poke(0xD000318C, (70000).to_bytes(4, "little"))


class TestProtocol(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp()
        self.params = dsg_hsl.load_parameter_file(write_params(self.dir))
        self.tcu = FakeTCU()
        fill_values(self.tcu)

    def test_load_skips_disabled(self):
        self.assertEqual(
            [p["Name"] for p in self.params],
            [
                "Clutch 1 Pressure",
                "Clutch Status",
                "Output Shaft Speed",
                "Clutch 1 Slip",
            ],
        )

    def test_setup_and_poll(self):
        d = dsg_hsl.DsgHsl(FakeConn(self.tcu), self.params)
        d.setup()
        table = self.tcu.peek(0xD000A800, 21)
        self.assertEqual(table[:5], b"\x02\xd0\x00\x32\xa8")
        self.assertEqual(table[-1], 0)
        d.poll()
        raw = {p["Name"]: p["Raw"] for p in self.params}
        self.assertEqual(raw["Clutch 1 Pressure"], -1234)
        self.assertEqual(raw["Clutch Status"], 3)
        self.assertAlmostEqual(raw["Output Shaft Speed"], 2345.5)
        self.assertEqual(raw["Clutch 1 Slip"], 70000)

    def test_unknown_software_refused(self):
        self.tcu.software = b"4521"
        d = dsg_hsl.DsgHsl(FakeConn(self.tcu), self.params)
        with self.assertRaises(dsg_hsl.DsgHslError):
            d.setup()
        self.assertEqual(self.tcu.peek(0xD000A800, 4), b"\x00" * 4)

    def test_missing_patch_refused(self):
        tcu = self.tcu
        tcu.handle_orig = tcu.handle
        tcu.handle = lambda req: (
            b"\x7f\x29\x11" if req[0] == 0x29 else tcu.handle_orig(req)
        )
        d = dsg_hsl.DsgHsl(FakeConn(tcu), self.params)
        with self.assertRaisesRegex(dsg_hsl.DsgHslError, "service not supported"):
            d.setup()

    def test_heap_guard(self):
        d = dsg_hsl.DsgHsl(FakeConn(self.tcu), self.params)
        d.setup()
        self.tcu.poke(HEAP + 4, struct.pack("<I", 0xD000BA00))
        d.next_guard = 0
        with self.assertRaisesRegex(dsg_hsl.DsgHslError, "too low"):
            d.poll()

    def test_split_lists(self):
        many = [{"Length": 4, "Address": 0xD0003000 + 4 * i} for i in range(200)]
        groups = dsg_hsl.split_lists(many)
        self.assertTrue(all(sum(p["Length"] for p in g) <= 0x1FF for g in groups))
        self.assertEqual(sum(len(g) for g in groups), 200)


class FakeSerial:
    """Stands in for the dongle's serial port: answers ECU (7E0) and TCU (7E1) frames."""

    def __init__(self, *args, **kwargs):
        self.port = None
        self.dtr = self.rts = 0
        self.buf = bytearray()
        self.cond = threading.Condition()
        self.closed = False
        self.tcu = FakeSerial.tcu
        self.writes = []

    def open(self):
        pass

    def close(self):
        with self.cond:
            self.closed = True
            self.cond.notify_all()

    def write(self, data):
        self.writes.append(bytes(data))
        cmd, rxid, txid, size = data[1], *struct.unpack("<HHH", data[2:8])
        payload = bytes(data[8 : 8 + size])
        if cmd != 0:
            return
        if txid == 0x7E1:
            answer = self.tcu.handle(payload)
        elif payload[:2] == b"\x3e\x02":
            answer = b"\x7e\x02"
        elif payload[:2] == b"\x3e\x04":
            answer = b"\x7e" + (3000).to_bytes(2, "little")
        else:
            answer = b"\x7f" + payload[:1] + b"\x11"
        frame = b"\xf1\x00" + struct.pack("<HHH", txid, rxid, len(answer)) + answer
        with self.cond:
            self.buf += frame
            self.cond.notify_all()

    def read(self, n):
        with self.cond:
            while len(self.buf) < n:
                if self.closed:
                    raise OSError("closed")
                self.cond.wait(0.2)
            out = bytes(self.buf[:n])
            del self.buf[:n]
            return out


class TestLoggerWithGearbox(unittest.TestCase):
    def test_ecu_and_tcu_in_one_csv(self):
        d = tempfile.mkdtemp()
        os.makedirs(os.path.join(d, "csv"))
        write_params(os.path.join(d, "csv"), "parameters_dsg_F49.csv")
        with open(os.path.join(d, "csv", "parameters_3e.csv"), "w") as f:
            f.write(
                "Name,Unit,Equation,Format,Address,Length,Signed,ProgMin,ProgMax,"
                "WarnMin,WarnMax,Smoothing,Enabled,Tabs,Assign To\n"
                "Engine Speed,rpm,x,%01.0f,0xd0012496,2,FALSE,0,7000,0,8000,0,TRUE,,rpm\n"
            )
        with open(os.path.join(d, "log_config.yaml"), "w") as f:
            f.write(
                'Log Prefix: "T"\nLog Trigger: "rpm > 100"\n'
                "Mode3E:\n    fps: 50\n    param_file: csv/parameters_3e.csv\n"
                "ModeDSG:\n    param_file: csv/parameters_dsg_F49.csv\n"
            )
        tcu = FakeTCU()
        fill_values(tcu)
        FakeSerial.tcu = tcu
        original = usb_isotp_connection.serial.Serial
        usb_isotp_connection.serial.Serial = FakeSerial
        try:
            from lib import simos_hsl

            logger = simos_hsl.hsl_logger(
                mode="HSL", path=d + "/", interface="USBISOTP_FAKE", singleCSV=True
            )
            t = threading.Thread(target=logger.startLogger, daemon=True)
            t.start()
            time.sleep(1.5)
            logger.stop()
            t.join(5)
        finally:
            usb_isotp_connection.serial.Serial = original
        csvs = [n for n in os.listdir(d) if n.endswith(".csv")]
        self.assertEqual(len(csvs), 1)
        lines = open(os.path.join(d, csvs[0])).read().splitlines()
        self.assertEqual(
            lines[0],
            "Time,Engine Speed,Clutch 1 Pressure,Clutch Status,Output Shaft Speed,Clutch 1 Slip",
        )
        self.assertGreater(len(lines), 3)
        self.assertEqual(
            lines[-1].split(",")[1:], ["3000", "-12.34", "3", "2345.5", "70000"]
        )


if __name__ == "__main__":
    unittest.main()
