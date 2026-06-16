#!/usr/bin/env python3
"""Serial Flash parameter programmer for STM32G4 FOC firmware.

Sends a parameter block over UART using a simple binary protocol.
Usage:
  python flash_tool.py flash_params.bin --port COM3 --baud 115200
"""
import argparse, struct, sys, time

PROTOCOL_MAGIC = 0xAA55F00C
CMD_ERASE      = 0x01
CMD_WRITE      = 0x02
CMD_VERIFY     = 0x03
RESP_OK        = 0x4F4B

class SerialBoot:
    def __init__(self, port: str, baud: int):
        self.port = port
        self.baud = baud
        try:
            import serial
            self.ser = serial.Serial(port, baud, timeout=2.0)
        except ImportError:
            print("pyserial not installed. Install with: pip install pyserial")
            sys.exit(1)

    def send_cmd(self, cmd: int, data: bytes = b'') -> bool:
        frame = struct.pack('<II', PROTOCOL_MAGIC, cmd) + data
        self.ser.write(frame)
        resp = self.ser.read(4)
        return resp == b'OK\r\n' or resp[:2] == b'OK'

    def program(self, bin_path: str):
        with open(bin_path, 'rb') as f:
            image = f.read()
        print(f"Erasing NVM...")
        if not self.send_cmd(CMD_ERASE):
            print("ERROR: erase failed", file=sys.stderr)
            sys.exit(1)
        print(f"Writing {len(image)} bytes...")
        CHUNK = 256
        for offset in range(0, len(image), CHUNK):
            chunk = image[offset:offset + CHUNK]
            if not self.send_cmd(CMD_WRITE, chunk):
                print(f"ERROR: write failed at offset {offset}", file=sys.stderr)
                sys.exit(1)
        print("Verifying...")
        if not self.send_cmd(CMD_VERIFY):
            print("ERROR: verify failed", file=sys.stderr)
            sys.exit(1)
        print("Flash programming complete!")

def main():
    parser = argparse.ArgumentParser(description="FOC Flash parameter programmer")
    parser.add_argument('bin_file', help='Parameter .bin file')
    parser.add_argument('--port', required=True, help='Serial port')
    parser.add_argument('--baud', type=int, default=115200)
    args = parser.parse_args()
    boot = SerialBoot(args.port, args.baud)
    boot.program(args.bin_file)

if __name__ == '__main__':
    main()
