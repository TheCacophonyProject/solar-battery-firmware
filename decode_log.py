#!/usr/bin/env python3
"""
Battery manager serial log decoder.

Reads binary log codes from the ATtiny1616 over UART and prints
human-readable output. Codes and payload formats must match log_codes.h.

Usage:
    python3 decode_log.py [port] [baud] [csv]
    python3 decode_log.py --gpio PIN [--baud BAUD] [--csv FILE]

    port  - serial device, default /dev/ttyUSB0
    baud  - baud rate,     default 9600
    csv   - output CSV file, default battery_YYYYMMDD_HHMMSS.csv

    --gpio PIN  use a GPIO pin (BCM numbering) for bit-bang UART RX instead of a
                serial port. Wire the ATtiny TX to that pin (through a level
                shifter / divider if it is a 5 V signal — the Pi's GPIO is 3.3 V).
                Requires the pigpio daemon: sudo pigpiod

Install dependencies:
    Real UART:  pip3 install pyserial
    GPIO mode:  pip3 install pigpio     (pyserial not needed)

Examples (on a Raspberry Pi, ATtiny TX on GPIO15 / physical pin 10):
    sudo pigpiod
    python3 decode_log.py --gpio 15 --baud 9600
"""

import csv
import datetime
import struct
import sys
import time

try:
    import serial  # pyserial — only needed for a real UART device, not GPIO mode
except ImportError:
    serial = None


class GPIOSerial:
    """Bit-bang UART RX on a GPIO pin using pigpio."""

    def __init__(self, gpio, baud):
        import pigpio
        self._gpio = gpio
        self._pi = pigpio.pi()
        if not self._pi.connected:
            raise RuntimeError("pigpio daemon not running — start it with: sudo pigpiod")
        try:
            self._pi.bb_serial_read_close(gpio)  # close if left open from a previous run
        except Exception:
            pass
        self._pi.bb_serial_read_open(gpio, baud)
        self._buf = bytearray()

    def read(self, n):
        deadline = time.monotonic() + 2.0
        while len(self._buf) < n:
            _, data = self._pi.bb_serial_read(self._gpio)
            if data:
                self._buf.extend(data)
            elif time.monotonic() > deadline:
                break
            else:
                time.sleep(0.001)
        result = bytes(self._buf[:n])
        self._buf = self._buf[n:]
        return result

    def close(self):
        self._pi.bb_serial_read_close(self._gpio)
        self._pi.stop()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

# ── Code table ────────────────────────────────────────────────────────────────
# Each entry: code -> (label, struct_fmt, field_names)
#
# struct_fmt uses little-endian prefix '<' and standard type codes:
#   b = int8, B = uint8, h = int16, H = uint16
#
# field_names drive the pretty-printer; names ending in '_mv' are shown as mV,
# '_c_x10' is divided by 10 and shown as °C.

CODES = {
    # Main ── 0x01–0x1F
    0x01: ("Starting",                         None,    []),
    0x02: ("BQ25798 found",                    None,    []),
    0x03: ("BQ25798 not found",                None,    []),
    0x04: ("BQ76920 found",                    None,    []),
    0x05: ("BQ76920 not found",                None,    []),
    0x06: ("AHT20 found",                      None,    []),
    0x07: ("AHT20 not found",                  None,    []),
    0x08: ("AHT20 read failed at startup (legacy, superseded by 0x1D)", None, []),
    0x09: ("Startup temps",                    "<hhh",  ["th_c_x10", "bal_c_x10", "chg_c_x10"]),
    0x0A: ("Startup temp out of range",        None,    []),
    0x0B: ("Startup temps disagree > 10 °C",  None,    []),
    0x0C: ("Cell population check failed",     None,    []),
    0x0D: ("Entering sleep mode",              None,    []),
    0x0E: ("Input source detected, waking",    None,    []),
    0x0F: ("No input for 20 s, sleeping",      None,    []),
    0x10: ("Poor source, sleeping",            None,    []),
    0x11: ("Restarting",                       None,    []),
    0x12: ("Charger interrupt fired",          None,    []),
    0x13: ("Balancer interrupt fired",         None,    []),
    0x14: ("EEPROM found",                     None,    []),
    0x15: ("EEPROM not found",                 None,    []),
    0x16: ("PCB version",                      "<BBB",  ["pcb_major", "pcb_minor", "pcb_patch"]),
    0x17: ("PCB version incompatible",         "<BBB",  ["pcb_major", "pcb_minor", "pcb_patch"]),
    0x18: ("EEPROM CRC mismatch",              None,    []),
    0x19: ("EEPROM data layout version unsupported", "<B", ["version"]),
    0x1A: ("Battery ID",                       "<H",    ["battery_id"]),
    0x1B: ("HDC2080 found",                    None,    []),
    0x1C: ("HDC2080 not found",                None,    []),
    0x1D: ("Temp/humidity sensor read failed at startup", None, []),
    0x1E: ("Fuses not programmed",             "<BB",   ["wdtcfg", "bodcfg"]),

    # Protection ── 0x20–0x2F
    0x20: ("UV cell recovered",                None,    []),
    0x21: ("Short circuit discharge",          None,    []),
    0x22: ("Overcurrent discharge",            None,    []),
    0x23: ("OCD/SCD fault cleared",            None,    []),
    0x24: ("Cell over voltage",                None,    []),
    0x25: ("Cell under voltage",               None,    []),
    0x26: ("Cell UV and OV simultaneously",    None,    []),
    0x27: ("BQ76920 temp",                     "<h",    ["temp_c_x10"]),
    0x28: ("VBAT over voltage protection",     None,    []),
    0x29: ("BQ25798 temperature fault",        None,    []),
    0x2A: ("Temp/humidity reading",             "<hH",   ["temp_c_x10", "humidity_pct_x10"]),
    0x2B: ("Protection state change",          "<B",    ["state_flags"]),
    0x2C: ("BQ25798 NTC temp",                 "<h",    ["temp_c_x10"]),

    # AHT20 ── 0x50–0x58
    0x50: ("AHT20 status read failed",         None,    []),
    0x51: ("AHT20 init command failed",        None,    []),
    0x52: ("AHT20 status after init failed",   None,    []),
    0x53: ("AHT20 not calibrated after init",  None,    []),
    0x54: ("AHT20 trigger failed",             None,    []),
    0x55: ("AHT20 readResult without trigger", None,    []),
    0x56: ("AHT20 busy",                       None,    []),
    0x57: ("AHT20 CRC mismatch",               None,    []),
    0x58: ("AHT20 measurement timeout",        None,    []),
    0x59: ("AHT20 status",                     "<B",    ["aht_status"]),

    # HDC2080 ── 0xA0–0xA7
    0xA0: ("HDC2080 manufacturer ID read failed", None,  []),
    0xA1: ("HDC2080 manufacturer ID mismatch", "<H",     ["manuf_id"]),
    0xA2: ("HDC2080 measurement config write failed", None, []),
    0xA3: ("HDC2080 trigger write failed",     None,    []),
    0xA4: ("HDC2080 readResult without trigger", None,  []),
    0xA5: ("HDC2080 DRDY status read failed",  None,    []),
    0xA6: ("HDC2080 busy (conversion not complete)", None, []),
    0xA7: ("HDC2080 data register read failed", None,   []),

    # Util ── 0x60
    0x60: ("Buzzer frequency error",           None,    []),
    0x61: ("Debug",                            "<BB",   ["id", "value"]),

    # Debug ── 0xD0
    0xD0: ("Debug",                            "<BB",   ["id", "value"]),

    # I2C ── 0x80–0x81
    0x80: ("I2C failed to queue reg byte",     None,    []),
    0x81: ("I2C endTransmission error",        "<B",    ["err_code"]),

    # Periodic status ── 0x90 (handled specially in run())
    # temp_th_x10/humidity_pct come from whichever temp/humidity sensor is fitted (AHT20 or HDC2080).
    0x90: ("Status", "<BHIhhhBHHHHHHhh5s4sB",
           ["fw_version", "battery_id", "seconds", "temp_th_x10", "temp_bq76920_x10",
            "temp_bq25798_x10", "humidity_pct", "cell1_mv", "cell2_mv", "cell3_mv",
            "vbus_mv", "ibus_ma", "vbat_mv", "ibat_ma", "ibat_cc_ma",
            "chg_stat", "bq_stat", "heater_on"]),

    # BQ25798 ── 0x70–0x7F
    0x70: ("CHG bad part number",              "<B",    ["reg_data"]),
    0x71: ("CHG bad cell count",               None,    []),
    0x72: ("CHG bad PWM frequency",            None,    []),
    0x73: ("CHG init",                         None,    []),
    0x74: ("CHG HIZ disabled",                 None,    []),
    0x75: ("CHG MPPT enabled",                 None,    []),
    0x76: ("CHG VBUS wakeup disabled",         None,    []),
    0x77: ("CHG VBUS wakeup enabled",          None,    []),
    0x78: ("CHG charge status",                "<B",    ["chg_status"]),
    0x79: ("CHG VBUS status",                  "<B",    ["vbus_status"]),
    0x7A: ("CHG FAULT_Status_0",               "<B",    ["fault0"]),
    0x7B: ("CHG FAULT_Status_1",               "<B",    ["fault1"]),
    0x7C: ("CHG flags",                        "<6B",   ["r22", "r23", "r24", "r25", "r26", "r27"]),
    0x7D: ("CHG write error",                  None,    []),
    0x7E: ("CHG read error",                   None,    []),
    0x7F: ("CHG write mismatch",               "<BHH",  ["reg", "written", "read_back"]),

    # BQ76920 ── 0x30–0x4F
    0x30: ("BQ76920 temp out of range",       "<h",   ["temp_c_x10"]),
    0x31: ("BQ76920 CRC err (readReg)",        None,   []),
    0x32: ("BQ76920 CRC[0] err (readBlock)",   None,   []),
    0x33: ("BQ76920 CRC[n] err (readBlock)",   None,   []),
    0x34: ("BQ76920 cell missing",             None,   []),
    0x35: ("BQ76920 cell extra",               None,   []),
    0x36: ("BQ76920 cell voltage read failed", None,   []),
    0x37: ("BQ76920 balancing started",        None,   []),
    0x38: ("BQ76920 balancing stopped",        None,   []),
    0x39: ("BQ76920 balance diff",             "<H",   ["diff_mv"]),
    0x3A: ("BQ76920 balancing cell",           "<BHH", ["cell", "max_mv", "min_mv"]),
    0x3B: ("BQ76920 min cell voltage",         "<H",   ["min_mv"]),
    0x3C: ("BQ76920 OV trip out of range",     None,   []),
    0x3D: ("BQ76920 UV trip out of range",     None,   []),
    0x3E: ("BQ76920 OV trip set",              "<H",   ["trip_mv"]),
    0x3F: ("BQ76920 UV trip set",              "<H",   ["trip_mv"]),
    0x40: ("BQ76920 OV/UV write failed",       None,   []),
    0x41: ("BQ76920 OV/UV read failed",        None,   []),
    0x42: ("BQ76920 PROTECT1 write failed",    None,   []),
    0x43: ("BQ76920 PROTECT2 write failed",    None,   []),
    0x44: ("BQ76920 PROTECT3 write failed",    None,   []),
    0x45: ("BQ76920 test mode: max cell V",    None,   []),
    0x46: ("BQ76920 test mode: min cell V",    None,   []),
    0x47: ("BQ76920 cell mV",                  "<H",   ["mv"]),
}

LOG_BQ_CELL_MV = 0x47
CELL_COUNT = 5

LOG_CHG_FLAGS = 0x7C
LOG_STATUS = 0x90

# (reg_index, bit_mask): flag_name
_CHG_FLAG_BITS = {
    (0, 0x01): "VBUS_PRESENT", (0, 0x02): "VAC1_PRESENT", (0, 0x04): "VAC2_PRESENT",
    (0, 0x08): "POWER_GOOD",   (0, 0x10): "POORSRC",      (0, 0x20): "ADC_DONE",
    (1, 0x01): "ICO_DONE",     (1, 0x02): "ICO_FAIL",     (1, 0x04): "IINDPM",
    (1, 0x08): "VINDPM",       (1, 0x10): "TREG",
    (2, 0x01): "CHG_DONE",     (2, 0x02): "RECHARGE",     (2, 0x04): "PRECHARGE",
    (2, 0x08): "FASTCHARGE",   (2, 0x10): "TOPOFF",       (2, 0x20): "TERMINATION",
    (3, 0x08): "TS_COLD",      (3, 0x04): "TS_COOL",      (3, 0x02): "TS_WARM",
    (3, 0x01): "TS_HOT",
    (4, 0x01): "VBUS_OVP",     (4, 0x02): "IBUS_OCP",     (4, 0x04): "IBAT_OCP",
    (4, 0x08): "VSYS_OVP",     (4, 0x10): "VBAT_OVP",     (4, 0x20): "VBAT_UVP",
    (5, 0x01): "TS_FAULT",     (5, 0x02): "TSHUT",        (5, 0x04): "WATCHDOG",
    (5, 0x08): "SAFETY_TIMER",
}

CHG_CHARGE_STATUS = {
    0: "not charging", 1: "trickle", 2: "pre-charge", 3: "fast charge (CC)",
    4: "taper (CV)", 5: "reserved", 6: "top-off", 7: "done",
}

CHG_VBUS_STATUS = {
    0x0: "no input", 0x1: "USB SDP", 0x2: "USB CDP", 0x3: "USB DCP",
    0x4: "HVDCP", 0x5: "unknown adapter", 0x6: "non-standard adapter",
    0x7: "OTG", 0x8: "bad adapter", 0xB: "direct VBUS", 0xC: "backup",
}


def crc16_ccitt(data):
    """CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection).

    Must match crc16CCITT() in the firmware (util.h) and the Go reader.
    """
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def fmt_version(v):
    """Unpack the one-byte firmware version (major*100 + minor*10 + patch)."""
    return f"v{v // 100}.{(v // 10) % 10}.{v % 10}"


def fmt_payload(fields, values):
    parts = []
    for name, val in zip(fields, values):
        if name.endswith("_c_x10"):
            label = name.replace("_c_x10", "")
            parts.append(f"{label}={val / 10:.1f}°C")
        elif name.endswith("_pct_x10"):
            label = name.replace("_pct_x10", "")
            parts.append(f"{label}={val / 10:.1f}%")
        elif name == "state_flags":
            parts.append(f"healthy={'Y' if val & 0x01 else 'N'}  "
                         f"chg={'Y' if val & 0x02 else 'N'}  "
                         f"discharge={'Y' if val & 0x04 else 'N'}  "
                         f"bal={'Y' if val & 0x08 else 'N'}  "
                         f"heat={'Y' if val & 0x10 else 'N'}")
        elif name == "seconds":
            parts.append(f"t={val}s")
        elif name.endswith("_mv"):
            parts.append(f"{name}={val}mV")
        elif name.endswith("_ma"):
            label = name.replace("_ma", "")
            parts.append(f"{label}={val}mA")
        elif name == "chg_status":
            parts.append(f"chg={CHG_CHARGE_STATUS.get(val, f'0x{val:02X}')}")
        elif name == "vbus_status":
            parts.append(f"vbus={CHG_VBUS_STATUS.get(val, f'0x{val:02X}')}")
        elif name in ("fault0", "fault1", "reg_data", "reg", "err_code", "id", "value"):
            parts.append(f"{name}=0x{val:02X}")
        elif name == "manuf_id":
            parts.append(f"manuf_id=0x{val:04X}")
        elif name in ("written", "read_back"):
            parts.append(f"{name}=0x{val:04X}")
        elif name.startswith("r2") and len(name) == 3:
            pass  # CHG flags raw bytes — decoded separately in run()
        else:
            parts.append(f"{name}={val}")
    return ("  " + "  ".join(parts)) if parts else ""


CSV_HEADER = [
    "wall_time", "battery_id", "fw_version", "seconds",
    "temp_th_c", "temp_bq76920_c", "temp_bq25798_c", "humidity_pct",
    "cell1_mv", "cell2_mv", "cell3_mv",
    "vbus_mv", "ibus_ma", "vbat_mv", "ibat_ma", "ibat_cc_ma",
    "chg_a", "dsg_a", "chg_status", "vbus_type",
    "s0_hex", "s1_hex", "s2_hex", "s3_hex", "s4_hex",
    "sys_stat_hex", "cellbal_hex", "ctrl1_hex", "ctrl2_hex",
    "bq_faults", "chg_on", "dsg_on", "heater_on",
]


def run(port, baud, csv_path=None, gpio_pin=None):
    if csv_path is None:
        csv_path = datetime.datetime.now().strftime("battery_%Y%m%d_%H%M%S.csv")
    if gpio_pin is not None:
        print(f"Opening GPIO{gpio_pin} at {baud} baud (bit-bang RX) …")
    else:
        print(f"Opening {port} at {baud} baud …")
    print(f"CSV output → {csv_path}\n")
    with open(csv_path, "w", newline="") as csv_file:
        csv_writer = csv.writer(csv_file)
        csv_writer.writerow(CSV_HEADER)
        if gpio_pin is not None:
            ser_ctx = GPIOSerial(gpio_pin, baud)
        elif serial is None:
            raise RuntimeError(
                "pyserial not installed. Install it (pip3 install pyserial) "
                "or use --gpio PIN for bit-bang UART on a GPIO pin.")
        else:
            ser_ctx = serial.Serial(port, baud, timeout=2)
        with ser_ctx as ser:
            print("Listening. Press Ctrl-C to stop.\n")
            cell_idx = 0

            while True:
                raw = ser.read(1)
                if not raw:
                    continue

                code = raw[0]
                ts = time.strftime("%Y-%m-%d %H:%M:%S")

                if code not in CODES:
                    print(f"[{ts}] 0x{code:02X}  (unknown)")
                    cell_idx = 0
                    continue

                label, fmt, fields = CODES[code]

                values = ()
                if fmt is not None:
                    size = struct.calcsize(fmt)
                    payload = ser.read(size)
                    if len(payload) < size:
                        print(f"[{ts}] 0x{code:02X}  short read (got {len(payload)}/{size} bytes)")
                        cell_idx = 0
                        continue
                    values = struct.unpack(fmt, payload)

                # Special case: CHG flags — decode each set bit by name
                if code == LOG_CHG_FLAGS:
                    cell_idx = 0
                    set_flags = [name for (ri, mask), name in _CHG_FLAG_BITS.items()
                                 if values[ri] & mask]
                    flag_str = ("  " + " ".join(set_flags)) if set_flags else "  (none)"
                    print(f"[{ts}] CHG flags{flag_str}")
                    continue

                # Special case: status snapshot — print on multiple lines
                if code == LOG_STATUS:
                    cell_idx = 0
                    # The firmware follows the payload with a CRC-16 (little-endian). Consume it
                    # even on a mismatch, otherwise the two bytes get parsed as log codes.
                    crc_raw = ser.read(2)
                    if len(crc_raw) < 2:
                        print(f"[{ts}] STATUS  short read on CRC "
                              f"(got {len(crc_raw)}/2 bytes)")
                        continue
                    got_crc = int.from_bytes(crc_raw, "little")
                    want_crc = crc16_ccitt(payload)
                    if got_crc != want_crc:
                        print(f"[{ts}] STATUS  CRC mismatch "
                              f"(got 0x{got_crc:04X}, expected 0x{want_crc:04X}) — dropped")
                        continue

                    (fw_version, battery_id, secs, t_th, t_bal, t_chg, hum,
                     c1, c2, c3, vbus, ibus, vbat, ibat, ibat_cc,
                     chg_stat, bq_stat, heater_on) = values
                    chg_a = ibat / 1000.0 if ibat > 0 else 0.0
                    dsg_a = abs(ibat) / 1000.0 if ibat < 0 else 0.0

                    # BQ25798 STATUS_0..4 (REG1B..1F)
                    s0, s1, s2, s3, s4 = chg_stat
                    chg_status_str = CHG_CHARGE_STATUS.get((s1 >> 5) & 0x07, f"0x{(s1>>5)&0x07:X}")
                    vbus_type_str  = CHG_VBUS_STATUS.get((s1 >> 1) & 0x0F, f"0x{(s1>>1)&0x0F:X}")

                    # BQ76920 SYS_STAT, CELLBAL1, SYS_CTRL1, SYS_CTRL2
                    sys_stat, cellbal, ctrl1, ctrl2 = bq_stat
                    bq_flags = []
                    if sys_stat & 0x08: bq_flags.append("UV")
                    if sys_stat & 0x04: bq_flags.append("OV")
                    if sys_stat & 0x02: bq_flags.append("SCD")
                    if sys_stat & 0x01: bq_flags.append("OCD")
                    bal_cells = [i for i in range(5) if cellbal & (1 << i)]

                    print(f"[{ts}] STATUS  id={battery_id} fw={fmt_version(fw_version)} t={secs}s  "
                          f"temp: th={t_th/10:.1f}°C bal={t_bal/10:.1f}°C chg={t_chg/10:.1f}°C  "
                          f"hum={hum}%")
                    print(f"         cells: {c1}mV {c2}mV {c3}mV  "
                          f"vbus={vbus}mV({vbus_type_str}) ibus={ibus}mA  "
                          f"vbat={vbat}mV chg={chg_a:.2f}A dsg={dsg_a:.2f}A  "
                          f"bat_cc={ibat_cc/1000:.2f}A  chg_stat={chg_status_str}")
                    print(f"         bq25798: "
                          f"s0=0x{s0:02X} s1=0x{s1:02X} s2=0x{s2:02X} s3=0x{s3:02X} s4=0x{s4:02X}  "
                          f"bq76920: stat=0x{sys_stat:02X}({' '.join(bq_flags) or 'OK'}) "
                          f"bal={bal_cells} ctrl2=0x{ctrl2:02X}(chg={'Y' if ctrl2&0x01 else 'N'} "
                          f"dsg={'Y' if ctrl2&0x02 else 'N'})  heater={'ON' if heater_on else 'off'}")
                    csv_writer.writerow([
                        ts, battery_id, fmt_version(fw_version), secs,
                        f"{t_th/10:.1f}", f"{t_bal/10:.1f}", f"{t_chg/10:.1f}", hum,
                        c1, c2, c3,
                        vbus, ibus, vbat, ibat, ibat_cc,
                        f"{chg_a:.3f}", f"{dsg_a:.3f}", chg_status_str, vbus_type_str,
                        f"0x{s0:02X}", f"0x{s1:02X}", f"0x{s2:02X}", f"0x{s3:02X}", f"0x{s4:02X}",
                        f"0x{sys_stat:02X}", f"0x{cellbal:02X}", f"0x{ctrl1:02X}", f"0x{ctrl2:02X}",
                        " ".join(bq_flags) or "OK",
                        "Y" if ctrl2 & 0x01 else "N", "Y" if ctrl2 & 0x02 else "N",
                        "Y" if heater_on else "N",
                    ])
                    csv_file.flush()
                    continue

                # Special case: cell mV messages arrive in a run of CELL_COUNT
                if code == LOG_BQ_CELL_MV:
                    print(f"[{ts}]   cell[{cell_idx}] = {values[0]} mV")
                    cell_idx = (cell_idx + 1) % CELL_COUNT
                else:
                    cell_idx = 0
                    print(f"[{ts}] {label}{fmt_payload(fields, values)}")


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description="ATtiny1616 battery manager log decoder")
    parser.add_argument("port", nargs="?", default="/dev/ttyUSB0",
                        help="serial device (default: /dev/ttyUSB0)")
    parser.add_argument("baud", nargs="?", type=int, default=9600,
                        help="baud rate (default: 9600)")
    parser.add_argument("csv", nargs="?", default=None,
                        help="CSV output file (default: battery_YYYYMMDD_HHMMSS.csv)")
    parser.add_argument("--gpio", type=int, default=None, metavar="PIN",
                        help="use GPIO PIN for bit-bang UART RX instead of a serial port")
    parser.add_argument("--baud", type=int, dest="baud_flag", default=None, metavar="BAUD",
                        help="baud rate when using --gpio (overrides positional baud)")
    args = parser.parse_args()

    _baud = args.baud_flag if args.baud_flag is not None else args.baud
    # _serial_error = serial.SerialException if serial is not None else ()
    try:
        run(args.port, _baud, args.csv, gpio_pin=args.gpio)
    except KeyboardInterrupt:
        print("\nStopped.")
    # except _serial_error as e:
    #     print(f"Serial error: {e}", file=sys.stderr)
    #     sys.exit(1)
    except RuntimeError as e:
        print(str(e), file=sys.stderr)
        sys.exit(1)
