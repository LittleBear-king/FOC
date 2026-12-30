"""Decode C service binary SIL or recorded UART file to a no-clobber CSV."""
import argparse
import csv
import json
from pathlib import Path
from .wire import StreamDecoder, STREAM, BASE_FIELDS, TelemetryAudit
from .output import SafeText

HEADER=list(BASE_FIELDS)
def convert_report(src,dst):
    decoder=StreamDecoder();audit=TelemetryAudit();header_written=False
    with open(src,"rb") as f,SafeText(dst) as output:
        w=csv.writer(output.stream)
        while chunk:=f.read(4096):
            for frame in decoder.feed(chunk):
                if frame.kind!=STREAM:continue
                try:values=audit.consume(frame)
                except ValueError:decoder.bad+=1;continue
                if not header_written:w.writerow(audit.header);header_written=True
                w.writerows(values)
        decoder.finish()
        if not header_written:w.writerow(audit.header)
        incomplete=not audit.count or bool(decoder.bad) or audit.loss
        target=output.publish(incomplete)
    return dict(audit.summary(),bad_frames=decoder.bad,partial=incomplete,output=str(target))

def convert(src,dst):
    result=convert_report(src,dst)
    return result["records"],result["bad_frames"],result["frame_gaps"]

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument("input",type=Path);p.add_argument("output",type=Path)
    a=p.parse_args()
    try:r=convert_report(a.input,a.output)
    except OSError as e:p.exit(2,f"export rejected: {e}\n")
    print(json.dumps(r))
    if r["partial"]:raise SystemExit(2)
if __name__=="__main__":main()
