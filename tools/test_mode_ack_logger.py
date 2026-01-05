#!/usr/bin/env python3
"""Collect TEST_MODE_ACK and battery monitor logs over UART and persist them to CSV."""

from __future__ import annotations

import argparse
import csv
import datetime as dt
import re
import sys
from pathlib import Path
from typing import Dict, Optional

try:
    import serial  # type: ignore
except ImportError as exc:  # pragma: no cover - module availability depends on environment
    print("pyserial is required to run this script: pip install pyserial", file=sys.stderr)
    raise

ACK_PREFIX = "TEST_MODE_ACK"
BATTERY_PREFIX = "battery_monitor:"

BATTERY_REGEX = re.compile(
    r"VBUS\s+(?P<vbus>\d+)\s+mV,\s+VBAT\s+(?P<vbat>\d+)\s+mV,\s+"
    r"VSYS\s+(?P<vsys>\d+)\s+mV,\s+IBUS\s+(?P<ibus>\d+)\s+mA,\s+IBAT\s+(?P<ibat>-?\d+)\s+mA"
)

FIELD_ORDER = [
    "host_timestamp_iso",
    "record_type",
    "raw_line",
    "device_send_ts_ms",
    "device_rx_ts_ms",
    "latency_ms",
    "process_delay_ms",
    "pkt_id",
    "pkt_id_hex",
    "src",
    "src_hex",
    "dst",
    "dst_hex",
    "base_type",
    "base_type_hex",
    "pkt_type",
    "pkt_type_hex",
    "flags",
    "flags_hex",
    "hop_limit",
    "payload_len",
    "rssi_dbm",
    "snr_db",
    "signal_rssi_dbm",
    "battery_vbus_mv",
    "battery_vbat_mv",
    "battery_vsys_mv",
    "battery_ibus_ma",
    "battery_ibat_ma",
]

REQUIRED_KEYS = {
    "pkt_id",
    "src",
    "dst",
    "base_type",
    "pkt_type",
    "flags",
    "hop_limit",
    "payload_len",
    "rssi_dbm",
    "snr_db",
    "signal_rssi_dbm",
    "send_ts_ms",
    "rx_ts_ms",
    "latency_ms",
    "process_delay_ms",
}


def _parse_numeric(value: str) -> int | float | str:
    value = value.strip()
    if value.lower().startswith("0x"):
        return int(value, 16)
    try:
        return int(value)
    except ValueError:
        try:
            return float(value)
        except ValueError:
            return value


def parse_ack_line(line: str) -> Optional[Dict[str, int | float | str]]:
    if ACK_PREFIX not in line:
        return None

    tokens = line.strip().split()
    kv: Dict[str, str] = {}
    for token in tokens:
        if "=" not in token:
            continue
        key, value = token.split("=", 1)
        kv[key] = value.rstrip(",")

    if not REQUIRED_KEYS.issubset(kv):
        return None

    parsed = {key: _parse_numeric(kv[key]) for key in REQUIRED_KEYS}

    record: Dict[str, int | float | str] = {
        "record_type": "ACK",
        "pkt_id": int(parsed["pkt_id"]),
        "src": int(parsed["src"]),
        "dst": int(parsed["dst"]),
        "base_type": int(parsed["base_type"]),
        "pkt_type": int(parsed["pkt_type"]),
        "flags": int(parsed["flags"]),
        "hop_limit": int(parsed["hop_limit"]),
        "payload_len": int(parsed["payload_len"]),
        "rssi_dbm": int(parsed["rssi_dbm"]),
        "snr_db": int(parsed["snr_db"]),
        "signal_rssi_dbm": int(parsed["signal_rssi_dbm"]),
        "device_send_ts_ms": int(parsed["send_ts_ms"]),
        "device_rx_ts_ms": int(parsed["rx_ts_ms"]),
        "latency_ms": int(parsed["latency_ms"]),
        "process_delay_ms": int(parsed["process_delay_ms"]),
        "raw_line": line.strip(),
    }

    record["pkt_id_hex"] = f"0x{record['pkt_id']:04X}"
    record["src_hex"] = f"0x{record['src']:04X}"
    record["dst_hex"] = f"0x{record['dst']:04X}"
    record["pkt_type_hex"] = f"0x{record['pkt_type']:02X}"
    record["base_type_hex"] = f"0x{record['base_type']:02X}"
    record["flags_hex"] = f"0x{record['flags']:02X}"

    return record


def parse_battery_line(line: str) -> Optional[Dict[str, int | float | str]]:
    if BATTERY_PREFIX not in line:
        return None

    match = BATTERY_REGEX.search(line)
    if not match:
        return None

    record: Dict[str, int | float | str] = {
        "record_type": "BATTERY",
        "battery_vbus_mv": int(match.group("vbus")),
        "battery_vbat_mv": int(match.group("vbat")),
        "battery_vsys_mv": int(match.group("vsys")),
        "battery_ibus_ma": int(match.group("ibus")),
        "battery_ibat_ma": int(match.group("ibat")),
        "raw_line": line.strip(),
    }

    return record


def run_logger(port: str, baudrate: int, output: Path, append: bool) -> int:
    mode = "a" if append and output.exists() else "w"
    try:
        ser = serial.Serial(port=port, baudrate=baudrate, timeout=1)
    except serial.SerialException as exc:
        print(f"Failed to open {port}: {exc}", file=sys.stderr)
        return 1

    try:
        with ser, output.open(mode, newline="", encoding="utf-8") as csv_file:
            writer = csv.DictWriter(csv_file, fieldnames=FIELD_ORDER, extrasaction="ignore")
            if mode == "w":
                writer.writeheader()

            print(f"Listening on {port} at {baudrate} baud. Press Ctrl+C to stop.")

            while True:
                try:
                    raw = ser.readline()
                    if not raw:
                        continue
                    line = raw.decode("utf-8", errors="ignore").strip()
                    if not line:
                        continue

                    record = parse_ack_line(line)
                    if record is None:
                        record = parse_battery_line(line)
                    if record is None:
                        continue

                    record["host_timestamp_iso"] = dt.datetime.utcnow().isoformat()

                    writer.writerow({field: record.get(field, "") for field in FIELD_ORDER})
                    csv_file.flush()

                    if record["record_type"] == "ACK":
                        print(
                            f"Logged ACK pkt_id=0x{record['pkt_id']:04X} latency={record['latency_ms']} ms rssi={record['rssi_dbm']} dBm"
                        )
                    else:
                        print(
                            "Logged BATTERY VBUS={vbus}mV VBAT={vbat}mV VSYS={vsys}mV IBUS={ibus}mA IBAT={ibat}mA".format(
                                vbus=record["battery_vbus_mv"],
                                vbat=record["battery_vbat_mv"],
                                vsys=record["battery_vsys_mv"],
                                ibus=record["battery_ibus_ma"],
                                ibat=record["battery_ibat_ma"],
                            )
                        )
                except KeyboardInterrupt:
                    print("\nStopping logger.")
                    return 0
    except OSError as exc:
        print(f"Failed to write CSV {output}: {exc}", file=sys.stderr)
        return 1


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Capture TEST_MODE_ACK and battery monitor telemetry over UART and store to CSV."
    )
    parser.add_argument("--port", required=True, help="Serial port (e.g. COM3 or /dev/ttyUSB0)")
    parser.add_argument("--baudrate", type=int, default=115200, help="UART baud rate (default: 115200)")
    parser.add_argument("--output", type=Path, required=True, help="Destination CSV file")
    parser.add_argument("--append", action="store_true", help="Append to the CSV instead of overwriting")

    args = parser.parse_args()
    return run_logger(args.port, args.baudrate, args.output, args.append)


if __name__ == "__main__":  # pragma: no cover
    sys.exit(main())
