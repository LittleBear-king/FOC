#!/usr/bin/env python3
"""Generate a Flash parameter binary image from default or custom JSON.

Usage:
  python param_gen.py --default -o flash_params.bin
  python param_gen.py --json custom_params.json -o flash_params.bin
"""
import argparse, json, struct, sys

MAGIC   = 0x464F434B      # "FOCK"
VERSION = 1
HEADER_SIZE = 16
CONFIG_SIZE = 1024         # sizeof(foc_motor_config_t) — placeholder

def crc32(data: bytes) -> int:
    """CRC-32 (Ethernet/PKZIP) — reflected polynomial."""
    crc = 0xFFFFFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0xEDB88320
            else:
                crc >>= 1
    return crc ^ 0xFFFFFFFF

def gen_default_config() -> bytes:
    """Generate a default config binary (zeros for now — real tool would embed defaults)."""
    return b'\x00' * CONFIG_SIZE

def gen_from_json(path: str) -> bytes:
    """Load parameters from JSON and pack into binary."""
    with open(path, 'r') as f:
        params = json.load(f)
    buf = bytearray(CONFIG_SIZE)
    # Example: pack pole_pairs float at offset 24 (depends on actual struct layout)
    # A real implementation would use a struct layout descriptor.
    print(f"Loaded JSON config from {path} with {len(params)} keys (packing TODO)")
    return bytes(buf)

def main():
    parser = argparse.ArgumentParser(description="FOC Flash parameter image generator")
    parser.add_argument('--default', action='store_true', help='Use default config')
    parser.add_argument('--json', type=str, help='JSON config file')
    parser.add_argument('-o', '--output', required=True, help='Output .bin file')
    args = parser.parse_args()

    if args.json:
        config_data = gen_from_json(args.json)
    elif args.default:
        config_data = gen_default_config()
    else:
        print("ERROR: specify --default or --json", file=sys.stderr)
        sys.exit(1)

    crc = crc32(config_data)
    header = struct.pack('<IIII', MAGIC, VERSION, CONFIG_SIZE, crc)
    assert len(header) == HEADER_SIZE

    with open(args.output, 'wb') as f:
        f.write(header)
        f.write(config_data)

    print(f"Wrote {HEADER_SIZE + CONFIG_SIZE} bytes to {args.output}")
    print(f"  magic=0x{MAGIC:08X} version={VERSION} CRC=0x{crc:08X}")

if __name__ == '__main__':
    main()
