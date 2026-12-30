"""Read-only UART diagnostics and offline log export; no motor enable endpoint."""
import argparse
import csv
import json
import sys
import time
from .wire import Frame, StreamDecoder, RPC, REPLY, STREAM, records

def capture(port, baud, seconds, dest):
    import serial
    dec = StreamDecoder()
    n = gaps = 0
    last_seq = None
    with serial.Serial(port, baud, timeout=.1) as uart, open(dest, "w", newline="") as out:
        wr = csv.writer(out)
        wr.writerow(["tick","faults","state","flags","id","iq","id_ref","iq_ref","theta_primary","theta_shadow"])
        end = time.monotonic()+seconds
        while time.monotonic()<end:
            for f in dec.feed(uart.read(4096)):
                if f.kind != STREAM:
                    continue
                if last_seq is not None and f.sequence!=(last_seq+1)&0xffffffff:
                    gaps += 1
                last_seq=f.sequence
                rows=records(f);wr.writerows(rows);n+=len(rows)
    print(json.dumps({"records":n,"bad_frames":dec.bad,"sequence_discontinuities":gaps,"source":"UART capture; not hardware safety evidence"}))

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
        if version!=b"\x01\x01" or len(schema)!=3 or schema[0]!=1:
            raise RuntimeError("incompatible schema")
        descriptors=[]
        for i in range(schema[1]):
            d=call(3,bytes([i]))
            if len(d)<5 or len(d)!=5+d[3]+d[4]:raise RuntimeError("bad descriptor")
            descriptors.append({"id":d[0],"type":d[1],"writable":bool(d[2]),"name":d[5:5+d[3]].decode(),"unit":d[5+d[3]:].decode()})
        print(json.dumps({"schema":list(schema),"variables":descriptors},ensure_ascii=False,indent=2))

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--port",required=True);p.add_argument("--baud",type=int,default=2000000)
    sub=p.add_subparsers(dest="command",required=True);sub.add_parser("probe")
    c=sub.add_parser("capture");c.add_argument("--seconds",type=float,default=5);c.add_argument("dest")
    a=p.parse_args()
    if a.baud<=0 or (a.command=="capture" and not 0<a.seconds<=3600):p.error("invalid baud or duration")
    if a.command=="probe":probe(a.port,a.baud)
    else:capture(a.port,a.baud,a.seconds,a.dest)
if __name__=="__main__":main()
