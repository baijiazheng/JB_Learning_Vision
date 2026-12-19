#!/usr/bin/env python3
"""Independent, read-only receiver for RMIM v1 IMU bench telemetry.
No host commands are sent. This is not the sp_vision_25 receiver.
"""
import argparse
import math
import struct
import time

MAGIC = b"RMIM"
HEADER = MAGIC + bytes((1, 48))
FRAME = struct.Struct("<4sBBII10fH")


def crc16(data):
    crc = 0xffff
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0x8408 if crc & 1 else 0)
    return crc


class PoseParser:
    def __init__(self):
        self.buffer = bytearray()
        self.valid = 0
        self.bad_crc = 0
        self.bad_header = 0
        self.bad_data = 0

    def feed(self, data):
        self.buffer.extend(data)
        result = []
        while True:
            start = self.buffer.find(MAGIC)
            if start < 0:
                # Preserve at most three bytes for a split magic marker.
                if len(self.buffer) > 3:
                    del self.buffer[:-3]
                break
            if start:
                del self.buffer[:start]
            if len(self.buffer) < len(HEADER):
                break
            if self.buffer[:6] != HEADER:
                self.bad_header += 1
                del self.buffer[:1]
                continue
            if len(self.buffer) < FRAME.size:
                break
            raw = bytes(self.buffer[:FRAME.size])
            fields = FRAME.unpack(raw)
            if crc16(raw[:-2]) != fields[-1]:
                self.bad_crc += 1
                del self.buffer[:1]
                continue
            del self.buffer[:FRAME.size]
            seq, tick = fields[3:5]
            floats = fields[5:-1]
            if not all(math.isfinite(x) for x in floats) or not 0.8 <= sum(x*x for x in floats[:4]) <= 1.2:
                self.bad_data += 1
                continue
            self.valid += 1
            result.append((seq, tick, *floats))
        return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("port", nargs="?", default="/dev/ttyACM0")
    p.add_argument("--baud", type=int, default=115200, help="USB CDC line coding metadata")
    args = p.parse_args()
    try:
        import serial
    except ImportError:
        p.error("Install pyserial first: python3 -m pip install pyserial")
    parser = PoseParser()
    last_t = time.monotonic()
    last_n = 0
    latest = None
    try:
        with serial.Serial(args.port, args.baud, timeout=0.1) as ser:
            print(f"Reading RMIM v1 from {args.port}; no commands sent. Ctrl+C to stop.")
            while True:
                packets = parser.feed(ser.read(4096))
                if packets:
                    latest = packets[-1]
                now = time.monotonic()
                if now - last_t >= 1.0:
                    hz = (parser.valid - last_n) / (now - last_t)
                    status = f"{hz:.1f} Hz valid={parser.valid} crc_bad={parser.bad_crc} header_bad={parser.bad_header} data_bad={parser.bad_data}"
                    if latest is not None and parser.valid != last_n:
                        seq, ms, qw, qx, qy, qz, yaw, pit, rol, gx, gy, gz = latest
                        print(f"{status} seq={seq} mcu_ms={ms} q=({qw:.5f},{qx:.5f},{qy:.5f},{qz:.5f}) "
                              f"ypr_rad=({yaw:.4f},{pit:.4f},{rol:.4f}) gyro_rad_s=({gx:.4f},{gy:.4f},{gz:.4f})", flush=True)
                    else:
                        print(f"{status} NO NEW SAMPLE", flush=True)
                    last_t, last_n = now, parser.valid
    except KeyboardInterrupt:
        return
    except serial.SerialException as exc:
        raise SystemExit(f"Serial error: {exc}. Check the device/permission, reconnect and run again.")


if __name__ == "__main__":
    main()
