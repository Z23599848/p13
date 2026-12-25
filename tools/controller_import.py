"""Optional local PX4/ArduPilot log bridge. Use only with trusted regular files."""
import argparse
import csv
import math
from pathlib import Path

HEADER = ("source", "elapsed_us", "fix", "altitude_m", "speed_m_s")
MAX_BYTES = 32 * 1024 * 1024
MAX_RECORDS = 6000


def px4(path):
    from pyulog import ULog

    topics = ("vehicle_gps_position", "sensor_gps")
    log = ULog(str(path), message_name_filter_list=list(topics))
    if log.file_corruption or log.has_data_appended:
        raise ValueError("Incomplete or appended ULog")
    primary = {d.name: d.data for d in log.data_list if d.multi_id == 0}
    data = next((primary[t] for t in topics if t in primary), None)
    if data is None:
        raise ValueError("No primary GPS topic")
    for i, stamp in enumerate(data["timestamp"]):
        altitude = (float(data["altitude_msl_m"][i]) if "altitude_msl_m" in data
                    else int(data["alt"][i]) / 1000)
        yield (int(stamp), int(data["fix_type"][i]), altitude,
               float(data["vel_m_s"][i]), data["vel_ned_valid"][i] == 1)


def ardupilot(path):
    from pymavlink import DFReader

    # File reader only. No mavlink_connection, serial or UDP endpoints.
    reader = DFReader.DFReader_binary(str(path))
    for message in iter(reader.recv_msg, None):
        if message.get_type() == "GPS" and getattr(message, "I", 0) == 0:
            yield (int(message.TimeUS), int(message.Status), float(message.Alt),
                   float(message.Spd), True)


def extract(path):
    path = Path(path)
    if path.is_symlink() or not path.is_file() or not 0 < path.stat().st_size <= MAX_BYTES:
        raise ValueError("Expected a regular file up to 32 MiB")
    with path.open("rb") as f:
        signature = f.read(7)
    if signature == b"ULog\x01\x12\x35":
        name, samples = "PX4", px4(path)
    elif signature.startswith(b"\xa3\x95\x80"):
        name, samples = "ArduPilot", ardupilot(path)
    else:
        raise ValueError("Expected ULog or DataFlash")
    rows, previous, start = [], -1, None
    for stamp, fix, altitude, speed, valid in samples:
        if not 0 <= stamp <= 2**53-1 or stamp < previous or not 0 <= fix <= 255:
            raise ValueError("Unsupported GPS metadata")
        previous = stamp
        if fix < 3 or not valid or not math.isfinite(altitude) or not math.isfinite(speed) or speed < 0:
            continue
        if start is None:
            start = stamp
        if len(rows) >= MAX_RECORDS:
            raise ValueError("More than 6,000 usable GPS samples")
        rows.append((name, stamp-start, fix, altitude, speed))
    if not rows:
        raise ValueError("No usable GPS samples")
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    if args.output.suffix.lower() != ".csv":
        parser.error("Choose a new CSV output path")
    try:
        rows = extract(args.recording)
        with args.output.open("x", newline="", encoding="utf-8") as output:
            writer = csv.writer(output)
            writer.writerow(HEADER)
            writer.writerows(rows)
    except (OSError, ValueError, KeyError, IndexError, EOFError, AttributeError) as error:
        parser.error(f"Cannot convert recording or create new file ({type(error).__name__})")
    print(f"Exported {len(rows)} usable samples. Check the original for gaps or truncation.")


if __name__ == "__main__":
    main()
