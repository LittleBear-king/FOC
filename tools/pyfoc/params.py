"""Offline FPC1 profile pack/inspect. No serial commands or device access."""
from dataclasses import dataclass, asdict
from pathlib import Path
import argparse
import json
import math
import struct
import zlib

_BODY=struct.Struct("<4sHHIIHH6f")
_CRC=struct.Struct("<I")

@dataclass(frozen=True)
class MotorRecord:
    profile_id:int
    revision:int
    pole_pairs:int
    rs:float
    ld:float
    lq:float
    flux:float
    inertia:float
    friction:float

def _check(r):
    for field,limit in (("profile_id",2**32),("revision",2**32),("pole_pairs",2**16)):
        v=getattr(r,field)
        if type(v) is not int or not 0<v<limit:
            raise ValueError(f"invalid {field}")
    for field in ("rs","ld","lq","flux","inertia","friction"):
        v=getattr(r,field)
        if type(v) not in (float,int) or not math.isfinite(v) or v<0 or (field!="friction" and v==0):
            raise ValueError(f"invalid {field}")

def encode(record):
    _check(record)
    try:
        body=_BODY.pack(b"FPC1",1,36,record.profile_id,record.revision,
                        record.pole_pairs,0,record.rs,record.ld,record.lq,
                        record.flux,record.inertia,record.friction)
    except (struct.error,OverflowError) as exc:
        raise ValueError("value does not fit binary32 layout") from exc
    data=body+_CRC.pack(zlib.crc32(body))
    decode(data)  # Detect positive values rounded down to zero by binary32.
    return data

def decode(data):
    if len(data)!=_BODY.size+_CRC.size:
        raise ValueError("invalid FPC1 record length")
    body=data[:-4]
    if zlib.crc32(body)!=_CRC.unpack(data[-4:])[0]:
        raise ValueError("parameter CRC mismatch")
    magic,ver,size,profile,rev,poles,reserved,*values=_BODY.unpack(body)
    if (magic,ver,size,reserved)!=(b"FPC1",1,36,0):
        raise ValueError("unsupported schema or reserved field")
    record=MotorRecord(profile,rev,poles,*values)
    _check(record)
    return record

def main():
    p=argparse.ArgumentParser(description=__doc__)
    sub=p.add_subparsers(dest="command",required=True)
    pack=sub.add_parser("pack");pack.add_argument("source",type=Path);pack.add_argument("output",type=Path)
    inspect=sub.add_parser("inspect");inspect.add_argument("source",type=Path)
    args=p.parse_args()
    try:
        if args.command=="pack":
            record=MotorRecord(**json.loads(args.source.read_text()))
            payload=encode(record)
            with args.output.open("xb") as stream:  # Never clobber an existing calibration file.
                stream.write(payload)
            print(f"Packed {len(payload)} bytes; offline only.")
        else:
            with args.source.open("rb") as stream:
                data=stream.read(_BODY.size+_CRC.size+1)
            print(json.dumps(asdict(decode(data)),indent=2,allow_nan=False))
    except (TypeError,ValueError,OverflowError,OSError) as exc:
        p.exit(1,f"parameter file rejected: {exc}\n")

if __name__=="__main__":
    main()
