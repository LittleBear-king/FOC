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

    def finish(self):
        """End of capture/file: an unterminated frame is an explicit error."""
        if self._buffer or self._discard:
            self.bad += 1
            self._buffer.clear()
            self._discard = False

BASE_FIELDS=("tick","faults","state","flags","id","iq","id_ref","iq_ref","theta_primary","theta_shadow")
V2_FIELDS=BASE_FIELDS+("session_id","decimation","sample_seq","telemetry_rejected","command_epoch","command_seq","execution","identity_flags")
_V2_EXTRA=struct.Struct("<IIIIBB")
_V2_HEADER=struct.Struct("<BII")
_HEALTH=struct.Struct("<IIIBII")

def decode_stream(frame: Frame):
    if frame.kind != STREAM or not frame.payload:
        raise ValueError("not stream")
    tag=frame.payload[0]
    if not tag&0x80:
        if not 1<=tag<=6 or len(frame.payload)!=1+tag*_RECORD.size:
            raise ValueError("bad v1 stream record count")
        return 1,list(_RECORD.iter_unpack(frame.payload[1:]))
    n=tag&0x7f
    width=_RECORD.size+_V2_EXTRA.size
    if not 1<=n<=4 or len(frame.payload)!=_V2_HEADER.size+n*width:
        raise ValueError("bad v2 stream record count")
    _,session,decimation=_V2_HEADER.unpack_from(frame.payload)
    if not session or not decimation:raise ValueError("bad v2 identity")
    rows=[]
    for k in range(n):
        at=_V2_HEADER.size+k*width
        base=_RECORD.unpack_from(frame.payload,at)
        extra=_V2_EXTRA.unpack_from(frame.payload,at+_RECORD.size)
        if extra[-2]>4 or extra[-1]&~3:raise ValueError("bad v2 execution/identity flags")
        rows.append(base+(session,decimation)+extra)
    return 2,rows

def records(frame:Frame):
    """Compatibility helper for historical ten-column callers."""
    _,rows=decode_stream(frame)
    return [r[:len(BASE_FIELDS)] for r in rows]

def decode_health(payload):
    if len(payload)!=_HEALTH.size:raise ValueError("bad health size")
    session,decimation,rejected,have,last_seq,last_tick=_HEALTH.unpack(payload)
    if not session or not decimation or have>1:raise ValueError("bad health identity")
    return dict(session_id=session,decimation=decimation,telemetry_rejected=rejected,
                last_sample_seq=last_seq if have else None,last_tick=last_tick if have else None)

class TelemetryAudit:
    """Track frame loss separately from v2 producer sample loss.
    Counter baselines are local to the observed session and capture window."""
    def __init__(self):
        self.schema=None;self.session=None;self.decimation=None;self.frame=None;self.sample=None;self.rejected=None
        self.count=self.frame_gaps=self.sample_gaps=self.missing_samples=self.reject_delta=self.session_changes=self.counter_ambiguities=0
        self.initial_rejected=None

    @property
    def header(self):return V2_FIELDS if self.schema==2 else BASE_FIELDS

    @property
    def loss(self):
        return bool(self.frame_gaps or self.sample_gaps or self.reject_delta or self.session_changes or self.counter_ambiguities)

    def consume(self,frame):
        version,rows=decode_stream(frame)
        if self.schema is not None and self.schema!=version:raise ValueError("schema changed within capture")
        self.schema=version
        if version==2:
            session,decimation=rows[0][10:12]
            if self.session!=session:
                if self.session is not None:self.session_changes+=1
                self.session=session;self.decimation=decimation;self.frame=self.sample=self.rejected=None
            elif self.decimation!=decimation:
                raise ValueError("decimation changed within session")
        if self.frame is not None and (frame.sequence-self.frame)&0xffffffff!=1:self.frame_gaps+=1
        self.frame=frame.sequence
        if version==2:
            for row in rows:
                seq,rejected=row[12:14]
                if self.sample is not None:
                    delta=(seq-self.sample)&0xffffffff
                    if delta!=1:
                        self.sample_gaps+=1
                        if 1<delta<0x80000000:self.missing_samples+=delta-1
                        else:self.counter_ambiguities+=1
                    delta=(rejected-self.rejected)&0xffffffff
                    if delta<0x80000000:self.reject_delta+=delta
                    else:self.counter_ambiguities+=1
                elif self.initial_rejected is None:self.initial_rejected=rejected
                self.sample=seq;self.rejected=rejected
        self.count+=len(rows)
        return rows

    def summary(self):
        return dict(records=self.count,schema=self.schema,frame_gaps=self.frame_gaps,
                    sample_gap_events=self.sample_gaps if self.schema==2 else None,
                    missing_samples=self.missing_samples if self.schema==2 else None,
                    producer_reject_delta=self.reject_delta if self.schema==2 else None,
                    initial_rejected=self.initial_rejected,session_changes=self.session_changes,
                    counter_ambiguities=self.counter_ambiguities,
                    tail_health_verified=False,loss=self.loss)
