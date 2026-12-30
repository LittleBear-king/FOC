"""Read-only UART diagnostics and offline log export; no motor enable endpoint."""
import argparse
import csv
import json
import sys
import time
from .wire import Frame, StreamDecoder, RPC, REPLY, STREAM, TelemetryAudit, decode_health
from .output import SafeText

def capture(port, baud, seconds, dest):
    import serial
    dec=StreamDecoder();audit=TelemetryAudit();header_written=False
    with SafeText(dest) as output,serial.Serial(port,baud,timeout=.1) as uart:
        wr=csv.writer(output.stream)
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            for frame in dec.feed(uart.read(4096)):
                if frame.kind!=STREAM:continue
                try:rows=audit.consume(frame)
                except ValueError:dec.bad+=1;continue
                if not header_written:wr.writerow(audit.header);header_written=True
                wr.writerows(rows)
        dec.finish()
        if not header_written:wr.writerow(audit.header)
        partial=not audit.count or bool(dec.bad) or audit.loss
        target=output.publish(partial)
    print(json.dumps(dict(audit.summary(),bad_frames=dec.bad,output=str(target),partial=partial,
                          source="UART capture; not hardware safety evidence")))
    if partial:raise SystemExit(2)

def probe(port, baud):
    import serial
    dec=StreamDecoder()
    with serial.Serial(port,baud,timeout=.1) as uart:
        def call(op, argument=b""):
            seq=call.seq;call.seq+=1
            uart.write(Frame(RPC,seq,bytes([op])+argument).encode())
            end=time.monotonic()+2
            while time.monotonic()<end:
                for f in dec.feed(uart.read(4096)):
                    if f.kind==REPLY and f.sequence==seq:
                        if len(f.payload)<2 or f.payload[:2]!=bytes([op,0]):
                            raise RuntimeError("RPC rejected")
                        return f.payload[2:]
            raise TimeoutError("RPC timeout: check baud and firmware")
        call.seq=1
        version=call(1);schema=call(2)
        if version not in (b"\x01\x01",b"\x01\x02") or len(schema)!=3 or schema[0]!=version[1] or schema[2]!=(52 if schema[0]==2 else 34):
            raise RuntimeError("incompatible schema")
        descriptors=[]
        for i in range(schema[1]):
            d=call(3,bytes([i]))
            if len(d)<5 or len(d)!=5+d[3]+d[4]:raise RuntimeError("bad descriptor")
            descriptors.append({"id":d[0],"type":d[1],"writable":bool(d[2]),"name":d[5:5+d[3]].decode(),"unit":d[5+d[3]:].decode()})
        health=decode_health(call(5)) if schema[0]==2 else None
        print(json.dumps({"schema":list(schema),"variables":descriptors,"health":health},ensure_ascii=False,indent=2))

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--port",required=True);p.add_argument("--baud",type=int,default=2000000)
    sub=p.add_subparsers(dest="command",required=True);sub.add_parser("probe")
    c=sub.add_parser("capture");c.add_argument("--seconds",type=float,default=5);c.add_argument("dest")
    a=p.parse_args()
    if a.baud<=0 or (a.command=="capture" and not 0<a.seconds<=3600):p.error("invalid baud or duration")
    try:
        if a.command=="probe":probe(a.port,a.baud)
        else:capture(a.port,a.baud,a.seconds,a.dest)
    except (OSError,ValueError,RuntimeError,TimeoutError) as exc:p.exit(2,f"operation rejected: {exc}\n")
if __name__=="__main__":main()
