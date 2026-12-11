# Gearbox high-speed logging (DQ250 MQB)

The logger can poll the gearbox control unit together with the engine and write both
into one CSV. It needs the BinToolz `DQ250 HSL - F49M` program patch in the TCU
(https://github.com/Switchleg1/BinToolz, `patches/DSG/`).

Supported: **0D9300012 software 4908 and 4940 (F49M)**. Other DQ250 software is refused
until its RAM layout has been checked (see "Where the list goes").

## Use

In `log_config.yaml` next to the engine mode:

```yaml
ModeDSG:
    param_file: csv/parameters_dsg_F49.csv
    # table_address: 0xD000A800   # default
    # enabled: false              # switch off without deleting the section
```

Start the logger as usual (GUI logger, mode HSL). The gearbox
columns follow the engine columns in every row. Interfaces: `USBISOTP` (one serial link
carries both control units) and `SocketCAN`. BLE and J2534 are refused.

If the gearbox part cannot start (patch missing, unknown software, RAM check failed) or
stops while logging, the engine log carries on and the gearbox columns stay empty; the
reason is in `simos_hsl.log` and in the GUI status line.

`parameters_dsg_F49.csv` has the 53 values of the community SimosTools list (the same
addresses as simos.app's family-49 map). Same columns as the engine files plus `Type`:
`int` or `float` for 4-byte values (the engine files always read 4 bytes as float).

## Protocol

The patch adds UDS service 0x29 (in place of the empty 0x3D slot). Read from the patch
code; multi-byte request fields are big-endian, values come back as raw little-endian
memory:

| Request | Answer |
|---|---|
| `29 01 00` | `69 01 01 FF` (presence) |
| `29 02 AAAAAAAA NNNN <N bytes>` | `69 NNNN` (write to RAM) |
| `29 03 AAAAAAAA NNNN` | `69 <N bytes>`, N < 0x200 |
| `29 04 TTTTTTTT CCCC` | `69 <values>`: list at T, up to C entries of `{u8 length, u32 address}`, ended by length 0, answer < 0x200 bytes |

Refusals: `7F 29 13` length, `7F 29 12` sub-function, `7F 29 14` too long. The service
works in the default session (same access flags as 0x22).

## Where the list goes

The list (5 bytes per value + 1) must live in TCU RAM nothing else uses. In F49M the
area 0xD000A000-0xD000DF00 is a calibration-overlay heap: its table grows up from
0xD000A000 (end pointer at 0xD0005F2C, at most 45 entries, so up to 0xD000A21C), its data
grows down from 0xD000DF00 (start pointer at 0xD0005F30), and 0xD000B000-0xD000BBFF holds
the EEPROM mirror. The list goes to 0xD000A800. Before writing, the logger reads the two
heap pointers and refuses if the table end is within 0x40 bytes of the list or the data
start is below 0xD000BC00; it repeats the check every 5 s while logging and stops the
gearbox part if it fails. The list is read back after writing.

## Tests

`tests/test_dsg_hsl.py`: protocol client against a model of the handler, the shared USB
link, and the logger writing engine and gearbox values into one CSV through a fake
dongle. The client was also run against the patch code itself (TriCore emulation of the
patched 4940 image).
