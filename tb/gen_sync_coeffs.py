"""Generate $readmemh ROM images from the FROZEN reference zc_sync.py.
Writes into CWD (tb run dir). NOT a reference/ edit; regenerable artifact (A13).
For synthesis, run once and add the .mem files to the Vivado project.
"""
import os, sys, math, cmath
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "reference"))
from wmas_ref import zc_sync as zs
def rha(x): return int(math.floor(x+0.5)) if x>=0 else int(math.ceil(x-0.5))
def q11(x): return max(-2048,min(2047,rha(x*2048)))
def q15(x): return max(-32768,min(32767,rha(x*32768)))
def hx(v,w): return format(v & ((1<<w)-1), '0%dx'%((w+3)//4))
def write_all(d):
    for u,fn in ((7,"dl_coeff_u7.mem"),(13,"dl_coeff_u13.mem")):
        ref=zs.dl_sync_time_symbol(u)[20:]; mx=max(abs(x) for x in ref)
        with open(os.path.join(d,fn),"w") as f:
            for k in range(256):
                c=ref[255-k].conjugate()/mx
                f.write(hx(q11(c.real),12)+hx(q11(c.imag),12)+"\n")
    with open(os.path.join(d,"ul_phasor.mem"),"w") as f:
        for q in range(256):
            f.write(hx(q15(math.cos(-2*math.pi*q/256)),16)+
                    hx(q15(math.sin(-2*math.pi*q/256)),16)+"\n")
    P=zs.zc90_sequence(7)[:30]
    with open(os.path.join(d,"ul_pilot.mem"),"w") as f:
        for z in P: f.write(hx(q11(z.real),12)+hx(q11(z.imag),12)+"\n")
if __name__=="__main__":
    write_all(os.getcwd()); print("wrote dl_coeff_u7/u13.mem, ul_phasor.mem, ul_pilot.mem")
