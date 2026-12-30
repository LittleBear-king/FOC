"""Python counterpart of C11 protocol. No serial dependency for replay."""
from __future__ import annotations
from dataclasses import dataclass
import binascii
import struct

VERSION = 1
MAX_PAYLOAD = 240
MAX_FRAME = 252
RPC, STREAM, REPLY, EVENT = range(1, 5)
_HEADER = struct.Struct("<BBIH")
_RECORD = struct.Struct("<IIBB6f")

def cobs_encode(raw: bytes) -> bytes:
    out = bytearray(b"\0")
    at, code = 0, 1
    for byte in raw:
        if byte == 0:
            out[at] = code
            at = len(out)
            out.append(0)
            code = 1
        else:
            out.append(byte)
            code += 1
            if code == 255:
                out[at] = code
                at = len(out)
                out.append(0)
                code = 1
    out[at] = code
    return bytes(out)

def cobs_decode(encoded: bytes) -> bytes:
    if not encoded:
        raise ValueError("empty COBS")
    out = bytearray()
    i = 0
    while i < len(encoded):
        code = encoded[i]
        i += 1
        end = i + code - 1
        if not code or end > len(encoded) or 0 in encoded[i:end]:
            raise ValueError("bad COBS")
        out.extend(encoded[i:end])
        i = end
        if code != 255 and i < len(encoded):
            out.append(0)
    return bytes(out)

@dataclass(frozen=True)
class Frame:
    kind: int
    sequence: int
    payload: bytes

    def encode(self) -> bytes:
        if self.kind not in range(1, 5) or len(self.payload) > MAX_PAYLOAD:
            raise ValueError("invalid frame")
        raw = _HEADER.pack(VERSION, self.kind, self.sequence, len(self.payload)) + self.payload
        return cobs_encode(raw + struct.pack("<H", binascii.crc_hqx(raw, 0xffff))) + b"\0"

    @classmethod
    def decode(cls, encoded: bytes) -> Frame:
        raw = cobs_decode(encoded)
        if len(raw) < 10:
            raise ValueError("short frame")
        version, kind, seq, size = _HEADER.unpack_from(raw)
        if version != VERSION or kind not in range(1, 5) or size > MAX_PAYLOAD or len(raw) != size + 10:
            raise ValueError("frame shape/version")
        if struct.unpack_from("<H", raw, len(raw)-2)[0] != binascii.crc_hqx(raw[:-2], 0xffff):
            raise ValueError("CRC mismatch")
        return cls(kind, seq, raw[8:-2])

class StreamDecoder:
    def __init__(self):
        self._buffer = bytearray()
        self._discard = False
        self.bad = self.good = 0

    def feed(self, data: bytes):
        for b in data:
            if b == 0:
                frame = None
                if self._discard:
                    self.bad += 1
                elif self._buffer:
                    try:
                        frame = Frame.decode(self._buffer)
                    except ValueError:
                        self.bad += 1
                    else:
                        self.good += 1
                self._buffer.clear()
                self._discard = False
                if frame is not None:
                    yield frame
            elif not self._discard:
                if len(self._buffer) >= MAX_FRAME-1:
                    self._discard = True
                else:
                    self._buffer.append(b)

def records(frame: Frame):
    if frame.kind != STREAM or not frame.payload:
        raise ValueError("not stream")
    n = frame.payload[0]
    if not 1 <= n <= 6 or len(frame.payload) != 1+n*_RECORD.size:
        raise ValueError("bad stream record count")
    return list(_RECORD.iter_unpack(frame.payload[1:]))
