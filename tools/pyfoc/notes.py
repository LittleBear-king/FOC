"""Convert a user-supplied note CSV into an immutable C note table.

No songs bundled, no copyrighted material downloaded. Host validation is not
motor thermal/electrical qualification. Caps must be selected from board tests.
"""
import argparse
import csv
import math
from pathlib import Path
from .output import SafeText

def convert(source, rate, current_cap, max_frequency, attack_ticks, max_total_ticks):
    if not 1000<=rate<=100000 or not math.isfinite(current_cap) or current_cap<=0 or not math.isfinite(max_frequency) or not 0<max_frequency<=rate/10 or not 1<=attack_ticks<2**31 or not 1<=max_total_ticks<2**32:
        raise ValueError("invalid explicit limits")
    notes=[];total=0
    with open(source,newline="",encoding="utf-8-sig") as f:
        reader=csv.DictReader(f)
        if reader.fieldnames!=["frequency_hz","duration_ms","peak_current_a"]:
            raise ValueError("require frequency_hz,duration_ms,peak_current_a")
        for row in reader:
            if len(notes)>=256:raise ValueError("too many notes")
            frequency,duration,amp=(float(row[k]) for k in reader.fieldnames)
            if not all(map(math.isfinite,(frequency,duration,amp))) or not 0<=frequency<=max_frequency or not 0<=amp<=current_cap or duration<=0 or (frequency==0 and amp!=0):
                raise ValueError("note violates limits")
            ticks=round(duration*rate/1000)
            if ticks<2*attack_ticks+1 or ticks>max_total_ticks-total:raise ValueError("note duration/total limit")
            total+=ticks;notes.append((frequency,amp,ticks))
    if not notes:raise ValueError("empty sequence")
    def literal(x):
        t=format(x,".9g")
        return t+("f" if "." in t or "e" in t.lower() else ".0f")
    return '#ifndef USER_FOC_NOTES_H\n#define USER_FOC_NOTES_H\n#include "foc/music.h"\nstatic const foc_note user_notes[] = {\n'+''.join(f"    {{{literal(f)}, {literal(a)}, {t}u}},\n" for f,a,t in notes)+'};\n#define USER_NOTE_COUNT (sizeof user_notes / sizeof user_notes[0])\n#endif\n'

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument("csv",type=Path);p.add_argument("output",type=Path)
    p.add_argument("--rate",type=int,required=True);p.add_argument("--peak-a",type=float,required=True);p.add_argument("--max-hz",type=float,required=True)
    p.add_argument("--attack-ticks",type=int,required=True);p.add_argument("--max-total-ticks",type=int,required=True);a=p.parse_args()
    try:code=convert(a.csv,a.rate,a.peak_a,a.max_hz,a.attack_ticks,a.max_total_ticks)
    except (ValueError,OSError) as e:p.error(str(e))
    try:
        with SafeText(a.output) as output:
            output.stream.write(code);output.publish()
    except OSError as e:p.error(str(e))
if __name__=="__main__":main()
