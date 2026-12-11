"""High-speed logging (HSL) of DQ250 MQB gearbox units through the BinToolz
"DQ250 HSL - F4xM" program patch.

The patch puts a handler for UDS service 0x29 into the TCU (in place of the empty
0x3D entry of the service table). Request layout read from the patch code
(F49M, handler at 0x800CC012); every multi-byte field in a request is big-endian:

    29 01 xx                         presence: answers 69 01 01 FF
    29 02 AAAAAAAA NNNN <N bytes>    write N bytes to address A; answers 69 NNNN
    29 03 AAAAAAAA NNNN              read N bytes (N < 0x200) from A; answers 69 <data>
    29 04 TTTTTTTT CCCC              read the list at T (at most C entries of
                                     {u8 length, u32 address}, ended by length 0);
                                     answers 69 <all values back to back>, < 0x200 bytes

Negative answers: 7F 29 13 (length), 7F 29 12 (sub-function), 7F 29 14 (too long).
The values come back as raw memory: little-endian, 4-byte values either integers or
IEEE floats (the parameter file says which, column "Type").

The list itself must sit in TCU RAM that nothing else uses. On F49M the program keeps a
calibration-overlay heap in 0xD000A000-0xD000DF00: its table grows up from 0xD000A000
(end pointer at 0xD0005F2C) and its data grows down from 0xD000DF00 (start pointer at
0xD0005F30); 0xD000B000-0xD000BBFF holds the EEPROM mirror. The list goes to
0xD000A800 by default and the two pointers are read before writing and checked again
while logging: if either heap end comes near the list, gearbox logging stops.
"""

import csv
import logging
import struct
import time

from udsoncan.exceptions import TimeoutException

SID = 0x29
POSITIVE = 0x69
SUB_INFO = 0x01
SUB_WRITE = 0x02
SUB_READ = 0x03
SUB_LIST = 0x04
MAX_LIST_BYTES = 0x1FF  # sub 4 refuses a frame of 0x200 bytes or more
MAX_READ_BYTES = 0x1FF

NRC_NAMES = {
    0x11: "service not supported (HSL patch not in the TCU?)",
    0x12: "sub-function not supported",
    0x13: "incorrect message length",
    0x14: "response too long",
    0x22: "conditions not correct",
    0x31: "request out of range",
    0x7F: "service not supported in active session",
}

# Per TCU software: where the list may go and which heap pointers guard it.
# Read from the F49M program of 0D9300012 4940; 4908 has the same program bytes. Other
# software needs its own check of the program before it is added here.
F49M_LAYOUT = {
    "default_table": 0xD000A800,
    "heap_pointers": 0xD0005F2C,  # u32 table end, then u32 data start
    "heap_table_base": 0xD000A000,
    "heap_data_top": 0xD000DF00,
    "free_low": 0xD000A000,  # list must stay inside [free_low, free_high)
    "free_high": 0xD000B000,  # EEPROM mirror starts here
    "data_floor": 0xD000BC00,  # heap data must not come below the mirror's end
    "margin": 0x40,
}
SOFTWARE_LAYOUTS = {"4908": F49M_LAYOUT, "4940": F49M_LAYOUT}


class DsgHslError(Exception):
    pass


def load_parameter_file(path):
    """Read a logger parameter CSV (same columns as the ECU files, plus optional Type)."""
    params = []
    with open(path, "r", encoding="utf-8-sig") as f:
        for row in csv.DictReader(f):
            if str(row.get("Enabled", "TRUE")).strip().upper() == "FALSE":
                continue
            length = int(row["Length"])
            if length not in (1, 2, 4):
                raise DsgHslError("%s: length %d not supported" % (row["Name"], length))
            kind = (row.get("Type") or "").strip().lower()
            if kind not in ("", "int", "float"):
                raise DsgHslError("%s: unknown Type %r" % (row["Name"], kind))
            if kind == "float" and length != 4:
                raise DsgHslError("%s: float needs length 4" % row["Name"])
            params.append(
                {
                    "Name": row["Name"],
                    "Address": int(row["Address"], 16),
                    "Length": length,
                    "Signed": str(row.get("Signed", "FALSE")).strip().upper() == "TRUE",
                    "Float": kind == "float",
                    "Equation": row["Equation"].lower(),
                    "Assign To": (row.get("Assign To") or "").strip().lower(),
                    "Value": 0.0,
                    "Raw": 0.0,
                }
            )
    if not params:
        raise DsgHslError("no enabled parameters in " + path)
    return params


def split_lists(params, limit=MAX_LIST_BYTES):
    """Group parameters so that each list answers in fewer than 0x200 bytes."""
    groups, current, size = [], [], 0
    for p in params:
        if current and size + p["Length"] > limit:
            groups.append(current)
            current, size = [], 0
        current.append(p)
        size += p["Length"]
    if current:
        groups.append(current)
    return groups


def build_list(group):
    out = bytearray()
    for p in group:
        out += bytes([p["Length"]]) + p["Address"].to_bytes(4, "big")
    out += b"\x00"
    return bytes(out)


def decode_value(p, raw):
    if p["Float"]:
        return struct.unpack("<f", raw)[0]
    return int.from_bytes(raw, "little", signed=p["Signed"])


class DsgHsl:
    """Sets up and polls the HSL lists of one TCU over an open ISO-TP connection."""

    def __init__(
        self,
        conn,
        params,
        table_address=None,
        guard_interval=5.0,
        timeout=1.0,
        logger=None,
    ):
        self.conn = conn
        self.params = params
        self.layout = F49M_LAYOUT  # confirmed against the unit's software in setup()
        self.table_address = (
            table_address if table_address is not None else self.layout["default_table"]
        )
        self.guard_interval = guard_interval
        self.timeout = timeout
        self.log = logger or logging.getLogger("DsgHSL")
        self.groups = split_lists(params)
        self.lists = []  # (address, payload, group)
        addr = self.table_address
        for g in self.groups:
            payload = build_list(g)
            self.lists.append((addr, payload, g))
            addr += (len(payload) + 3) & ~3
        self.table_end = addr
        self.next_guard = 0.0
        self.active = False

    # --- transport -------------------------------------------------------------
    def request(self, payload):
        self.conn.send(bytes(payload))
        deadline = time.time() + self.timeout
        while True:
            left = deadline - time.time()
            if left <= 0:
                raise DsgHslError("no answer from TCU to %s" % bytes(payload[:2]).hex())
            try:
                resp = self.conn.wait_frame(timeout=left)
            except TimeoutException:
                resp = None
            if resp is None:
                continue
            resp = bytes(resp)
            if len(resp) >= 3 and resp[0] == 0x7F and resp[1] == payload[0]:
                if resp[2] == 0x78:  # response pending
                    deadline = time.time() + self.timeout
                    continue
                raise DsgHslError(
                    "TCU refused %s: NRC 0x%02X %s"
                    % (bytes(payload[:2]).hex(), resp[2], NRC_NAMES.get(resp[2], ""))
                )
            if resp[0] != payload[0] + 0x40:
                self.log.debug("ignoring unrelated frame " + resp.hex())
                continue
            return resp

    def read_memory(self, address, length):
        if not 0 < length <= MAX_READ_BYTES:
            raise DsgHslError("read length %d out of range" % length)
        resp = self.request(
            bytes([SID, SUB_READ])
            + address.to_bytes(4, "big")
            + length.to_bytes(2, "big")
        )
        data = resp[1:]
        if len(data) != length:
            raise DsgHslError(
                "read 0x%08X: wanted %d bytes, got %d" % (address, length, len(data))
            )
        return data

    def write_memory(self, address, data):
        resp = self.request(
            bytes([SID, SUB_WRITE])
            + address.to_bytes(4, "big")
            + len(data).to_bytes(2, "big")
            + data
        )
        if resp[1:3] != len(data).to_bytes(2, "big"):
            raise DsgHslError(
                "write 0x%08X: unexpected answer %s" % (address, resp.hex())
            )

    # --- checks ------------------------------------------------------------------
    def read_software(self):
        """Software version (DID F189), e.g. '4940'."""
        resp = self.request(b"\x22\xf1\x89")
        if resp[1:3] != b"\xf1\x89":
            raise DsgHslError("unexpected F189 answer " + resp.hex())
        return resp[3:].decode("ascii", "replace").strip()

    def check_patch(self):
        resp = self.request(bytes([SID, SUB_INFO, 0x00]))
        if resp[1:] != b"\x01\x01\xff":
            raise DsgHslError(
                "HSL presence answer %s, expected 69 01 01 ff" % resp.hex()
            )

    def check_heap(self):
        """Read the overlay heap pointers and make sure the lists are clear of them."""
        lay = self.layout
        raw = self.read_memory(lay["heap_pointers"], 8)
        table_end, data_start = struct.unpack("<II", raw)
        start, end, m = self.table_address, self.table_end, lay["margin"]
        problems = []
        if not lay["heap_table_base"] <= table_end <= lay["heap_data_top"]:
            problems.append("heap table end 0x%08X implausible" % table_end)
        if not lay["heap_table_base"] <= data_start <= lay["heap_data_top"]:
            problems.append("heap data start 0x%08X implausible" % data_start)
        if table_end > start - m:
            problems.append("heap table end 0x%08X reaches the list" % table_end)
        if data_start < lay["data_floor"] or data_start < end + m:
            problems.append("heap data start 0x%08X too low" % data_start)
        if start < lay["free_low"] or end > lay["free_high"]:
            problems.append(
                "list 0x%08X-0x%08X outside 0x%08X-0x%08X"
                % (start, end, lay["free_low"], lay["free_high"])
            )
        if problems:
            raise DsgHslError("RAM check failed: " + "; ".join(problems))
        return table_end, data_start

    # --- set-up and polling -----------------------------------------------------
    def setup(self):
        software = self.read_software()
        self.log.info("TCU software: " + software)
        if software not in SOFTWARE_LAYOUTS:
            raise DsgHslError(
                "TCU software %s: free RAM area not checked for it (known: %s)"
                % (software, ", ".join(sorted(SOFTWARE_LAYOUTS)))
            )
        self.layout = SOFTWARE_LAYOUTS[software]
        self.check_patch()
        table_end, data_start = self.check_heap()
        self.log.info(
            "TCU overlay heap: table end 0x%08X, data start 0x%08X; lists at 0x%08X-0x%08X"
            % (table_end, data_start, self.table_address, self.table_end)
        )
        for addr, payload, group in self.lists:
            self.write_memory(addr, payload)
            back = self.read_memory(addr, len(payload))
            if back != payload:
                raise DsgHslError("list at 0x%08X reads back different" % addr)
        self.log.info(
            "TCU HSL: %d values in %d list(s)" % (len(self.params), len(self.lists))
        )
        self.next_guard = time.time() + self.guard_interval
        self.active = True

    def poll(self):
        """One frame: updates p['Raw'] for every parameter. Raises DsgHslError on trouble."""
        if not self.active:
            raise DsgHslError("not set up")
        if time.time() >= self.next_guard:
            self.check_heap()
            self.next_guard = time.time() + self.guard_interval
        for addr, payload, group in self.lists:
            resp = self.request(
                bytes([SID, SUB_LIST])
                + addr.to_bytes(4, "big")
                + len(group).to_bytes(2, "big")
            )
            data = resp[1:]
            need = sum(p["Length"] for p in group)
            if len(data) != need:
                raise DsgHslError(
                    "list 0x%08X: %d bytes, expected %d" % (addr, len(data), need)
                )
            pos = 0
            for p in group:
                p["Raw"] = decode_value(p, data[pos : pos + p["Length"]])
                pos += p["Length"]

    def stop(self):
        self.active = False
