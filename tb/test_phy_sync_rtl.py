"""M2 self-checking TB for dl_sync_corr / ul_sync_est (E §3, M2-PHY-1).
Imports the frozen reference zc_sync.py directly; fixed-point mirrors are
ASSUMPTION-level (A1..A12), NOT frozen reference behavior.
cocotb 2.x: start_soon(Clock), int(sig.value), positional Timer units,
drive after FallingEdge, no wr() in ReadOnly.
"""
import os, sys, math, cmath, random
from pathlib import Path
import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, FallingEdge, Timer

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT / "reference"))
sys.path.insert(0, str(HERE))
from wmas_ref import zc_sync as zs           # frozen reference (direct import)
import gen_sync_coeffs as gen                 # helper (writes .mem into CWD)

gen.write_all(os.getcwd())                    # A13: generate coeff ROMs for $readmemh

CPS = 10
# ---------- fixed-point helpers (mirror of RTL; ASSUMPTION A1..A12) ----------
def rha(x): return int(math.floor(x+0.5)) if x>=0 else int(math.ceil(x-0.5))
def rha_shift(v,s):
    h=1<<(s-1); return (v+h)>>s if v>=0 else -((-v+h)>>s)
def q11(x): return max(-2048,min(2047,rha(x*2048)))
def q15(x): return max(-32768,min(32767,rha(x*32768)))
def sat24(v): return max(-(1<<23),min((1<<23)-1,v))
def cmul(a,b): return (a[0]*b[0]-a[1]*b[1], a[0]*b[1]+a[1]*b[0])
def conj(a): return (a[0],-a[1])

def dl_coeffs(u):
    ref=zs.dl_sync_time_symbol(u)[20:]; mx=max(abs(x) for x in ref)
    return [(q11(ref[255-k].conjugate().real/mx),
             q11(ref[255-k].conjugate().imag/mx)) for k in range(256)]

def dl_quant(rx): return [(q11(z.real),q11(z.imag)) for z in rx]

def dl_mirror(codes, cc):
    a=[c[0] for c in codes]; b=[c[1] for c in codes]
    kr=[c[0] for c in cc]; kq=[c[1] for c in cc]
    n=len(a)
    re=[]; im=[]; m2=[]; E=[]
    p=[a[i]*a[i]+b[i]*b[i] for i in range(n)]
    cs=[0]
    for v in p: cs.append(cs[-1]+v)
    for e in range(n):
        sr=si=0
        for k in range(min(256, e+1)):
            ai, bi = a[e-k], b[e-k]
            cr, ci = kr[k], kq[k]
            sr += ai*cr - bi*ci
            si += ai*ci + bi*cr
        re.append(sr); im.append(si)
        m2.append((sr>>16)**2 + (si>>16)**2)
        E.append(cs[e+1] - cs[max(0, e-255)])
    return re,im,m2,E

def dl_mk_rx(u,pre,cfo=0.0,snr_db=None,seed=1,amp=0.5,post=200):
    sym=zs.dl_sync_time_symbol(u); mx=max(abs(x) for x in sym[20:]); g=amp/mx
    s=[x*g for x in sym]
    if cfo: s=[s[i]*cmath.exp(2j*math.pi*cfo*i/256) for i in range(len(s))]
    if snr_db is not None:
        ps=sum(abs(x)**2 for x in s)/len(s); sig=math.sqrt(ps/2/10**(snr_db/10))
        rng=random.Random(seed)
        s=[s[i]+complex(rng.gauss(0,sig),rng.gauss(0,sig)) for i in range(len(s))]
    return [0j]*pre+s+[0j]*post, pre+20

# ---------- UL mirror ----------
PH=[(q15(math.cos(-2*math.pi*q/256)),q15(math.sin(-2*math.pi*q/256))) for q in range(256)]
ATAN=[rha(math.atan(2.0**-i)*4096) for i in range(14)]; PI2=rha(math.pi/2*4096)
LOG2L=[rha(math.log2(1+k/32)*4096) for k in range(33)]
def tone_bins(m):
    js=list(range(-15,0))+list(range(1,16)) if m==0 else list(range(-15,15))
    return [6*j+m for j in js]
def ul_symbol(mics=range(6),root=7):
    grid=[0j]*256; P=zs.zc90_sequence(root)
    for m in mics:
        for k,b in enumerate(tone_bins(m)): grid[b%256]=P[k]
    td=[sum(grid[k]*cmath.exp(2j*math.pi*k*n/256) for k in range(256))/256 for n in range(256)]
    return td[-20:]+td
def ul_chan_rx(sym,taps,cfo=0.0,snr_db=None,seed=1,amp=0.25):
    mx=max(abs(x) for x in sym); g=amp/mx; s=[x*g for x in sym]; y=[0j]*len(s)
    for d,h in taps:
        for n in range(len(s)):
            if n-d>=0: y[n]+=h*s[n-d]
    if cfo: y=[y[n]*cmath.exp(2j*math.pi*cfo*n/256) for n in range(len(y))]
    if snr_db is not None:
        ps=sum(abs(x)**2 for x in y[20:276])/256; sig=math.sqrt(ps/2/10**(snr_db/10))
        rng=random.Random(seed)
        y=[y[n]+complex(rng.gauss(0,sig),rng.gauss(0,sig)) for n in range(len(y))]
    return y,g
def cordic_vec(x,y):
    z=0
    if x<0:
        if y>=0: x,y,z=y,-x,PI2
        else: x,y,z=-y,x,-PI2
    for i in range(14):
        if y>=0: x,y,z=x+(y>>i),y-(x>>i),z+ATAN[i]
        else:    x,y,z=x-(y>>i),y+(x>>i),z-ATAN[i]
    return x,z
def log2q12(x):
    e=x.bit_length()-1; xs=x<<(31-e); k=(xs>>26)&31; f=(xs>>18)&255
    return (e<<12)+LOG2L[k]+(((LOG2L[k+1]-LOG2L[k])*f)>>8)
def ul_mirror(rx,m,root=7):
    codes=[(q11(z.real),q11(z.imag)) for z in rx]
    P=zs.zc90_sequence(root); pc=[(q11(z.real),q11(z.imag)) for z in P]
    bins=tone_bins(m); X=[]
    for b in bins:
        acc=(0,0)
        for n in range(256):
            p=cmul(codes[20+n],PH[(b*n)&255]); acc=(acc[0]+p[0],acc[1]+p[1])
        X.append(acc)
    H=[]
    for k in range(30):
        xt=(X[k][0]>>12,X[k][1]>>12); hf=cmul(xt,conj(pc[k]))
        H.append((sat24(hf[0]>>3),sat24(hf[1]>>3)))
    Pr=Pi=0
    for k in range(29):
        if m==0 and k==14: continue
        p=cmul(H[k+1],conj(H[k])); Pr+=p[0]; Pi+=p[1]
    _,angP=cordic_vec(Pr>>24,Pi>>24)
    tau=rha_shift(-(angP*6954),16)
    dhat=max(0,min(8,rha(tau/64))); N=20-dhat
    C=(0,0)
    for n in range(dhat,20):
        p=cmul(conj(codes[n]),codes[256+n]); C=(C[0]+p[0],C[1]+p[1])
    A=sum(a*a+b*b for a,b in codes[dhat:20]); B=sum(a*a+b*b for a,b in codes[256+dhat:276])
    Pall=sum(a*a+b*b for a,b in codes[20:276])
    magC,angC=cordic_vec(C[0],C[1]); absC=(magC*19898)>>15
    cfo=rha_shift(angC*5215,12)
    D=max(1,A+B-2*absC); num=max(1,2*N*Pall-256*D); den=256*D
    snr=max(-32768,min(32767,rha_shift((log2q12(num)-log2q12(den))*3082,14)))
    ta=max(0,min(7,rha(tau/64)))
    return dict(tau=tau,ta=ta,cfo=cfo,snr=snr,H=H,bins=bins)

# ---------- cocotb drive helpers ----------
def sig(d,n): return getattr(d,n)
def rd(d,n): return int(sig(d,n).value)
def wr(d,n,v): sig(d,n).value=int(v)
def s24(v): return v-(1<<24) if v>=(1<<23) else v
def s16(v): return v-(1<<16) if v>=(1<<15) else v

async def reset(d):
    for n in ("dl_sample_en","dl_root_sel","dl_s_i","dl_s_q","dl_search_restart",
              "dl_thresh_mag2","dl_rel_shift","dl_nominal_start",
              "ul_sample_en","ul_sym_start","ul_s_i","ul_s_q","ul_mic_sel","ul_tone_idx"):
        wr(d,n,0)
    wr(d,"rst_n",0)
    for _ in range(3): await RisingEdge(sig(d,"clk"))
    await FallingEdge(sig(d,"clk")); wr(d,"rst_n",1)

async def dl_stream(d, codes, root):
    """Drive one sample per CPS cycles; return peak."""
    clk=sig(d,"clk")
    await FallingEdge(clk)
    wr(d,"dl_root_sel",root); wr(d,"dl_search_restart",1)
    await FallingEdge(clk); wr(d,"dl_search_restart",0)
    for e,(a,b) in enumerate(codes):
        for c in range(CPS):
            await FallingEdge(clk)
            if c==0:
                wr(d,"dl_s_i",a); wr(d,"dl_s_q",b); wr(d,"dl_sample_en",1)
            else:
                wr(d,"dl_sample_en",0)
            await RisingEdge(clk)
    for _ in range(40):
        await FallingEdge(clk); wr(d,"dl_sample_en",0); await RisingEdge(clk)
    await FallingEdge(clk)
    return rd(d,"dl_peak_idx"), rd(d,"dl_peak_mag2"), rd(d,"dl_peak_valid")

# ============================ DL TESTS ============================
@cocotb.test()
async def dl_zero_and_shifted(d):
    """M2-PHY-1: zero-offset & shifted ZC-184, both roots, bit-exact peak."""
    cocotb.start_soon(Clock(sig(d,"clk"),10,"ns").start()); await reset(d)
    wr(d,"dl_rel_shift",7)
    for u in (7,13):
        cc=dl_coeffs(u)
        _,_,m2,_=dl_mirror(dl_quant(dl_mk_rx(u,100)[0]),cc)
        wr(d,"dl_thresh_mag2",int(0.25*max(m2)))
        for pre in (100,137):
            rx,start=dl_mk_rx(u,pre); codes=dl_quant(rx)
            pk,pkm,pv=await dl_stream(d,codes,0 if u==7 else 1)
            re,im,m2,E=dl_mirror(codes,cc); e=max(range(len(m2)), key=lambda i: m2[i])
            assert pv==1, f"u={u} pre={pre}: no detection"
            assert pk==start==e-255, f"u={u} pre={pre}: peak {pk} != {start}"
            assert pkm==int(m2[e]), f"u={u}: mag2 {pkm} != {m2[e]}"
            d._log.info("DL u=%d pre=%d peak=%d mag2=%d OK",u,pre,pk,pkm)

@cocotb.test()
async def dl_cfo_and_awgn(d):
    """CFO +/-0.5df loss<=3.90dB; +/-0.25df<1.0dB; AWGN robustness (DCXO region)."""
    cocotb.start_soon(Clock(sig(d,"clk"),10,"ns").start()); await reset(d)
    wr(d,"dl_rel_shift",7)
    for u in (7,13):
        cc=dl_coeffs(u); root=0 if u==7 else 1
        rx0,_=dl_mk_rx(u,100); _,_,m0,_=dl_mirror(dl_quant(rx0),cc); pk0=max(m0)
        wr(d,"dl_thresh_mag2",int(0.25*pk0))
        for cfo in (0.25,-0.25,0.5,-0.5):
            rx,start=dl_mk_rx(u,100,cfo=cfo)
            pk,pkm,pv=await dl_stream(d,dl_quant(rx),root)
            loss=10*math.log10(pk0/pkm)
            assert pv==1 and abs(pk-start)<=1, f"u={u} cfo={cfo}: pk={pk}"
            bound=1.0 if abs(cfo)<=0.25 else 3.90
            assert loss<=bound+0.02, f"u={u} cfo={cfo}: loss {loss:.3f}>{bound}"
        for snr,cfo in ((6,0.25),(6,-0.25),(0,0.0)):
            for seed in (1,2,3):
                rx,start=dl_mk_rx(u,100,cfo=cfo,snr_db=snr,seed=seed)
                pk,pkm,pv=await dl_stream(d,dl_quant(rx),root)
                assert pv==1 and abs(pk-start)<=1, f"u={u} snr={snr} cfo={cfo} s={seed}: {pk}"
        d._log.info("DL u=%d CFO/AWGN OK",u)

@cocotb.test()
async def dl_false_alarm_and_wrong_root(d):
    """Noise-only & wrong-root must NOT detect (CFAR + absolute gate)."""
    cocotb.start_soon(Clock(sig(d,"clk"),10,"ns").start()); await reset(d)
    wr(d,"dl_rel_shift",7)
    cc7=dl_coeffs(7); _,_,m2,_=dl_mirror(dl_quant(dl_mk_rx(7,100)[0]),cc7)
    wr(d,"dl_thresh_mag2",int(0.25*max(m2)))
    for sigma in (0.3,0.5):
        for seed in range(4):
            rng=random.Random(100+seed)
            rx=[complex(rng.gauss(0,sigma),rng.gauss(0,sigma)) for _ in range(4800)]
            for root in (0,1):
                pk,pkm,pv=await dl_stream(d,dl_quant(rx),root)
                assert pv==0, f"false alarm sigma={sigma} seed={seed} root={root}"
    for u_tx,root in ((7,1),(13,0)):
        rx,_=dl_mk_rx(u_tx,100)
        pk,pkm,pv=await dl_stream(d,dl_quant(rx),root)
        assert pv==0, f"wrong-root detect tx={u_tx} root={root}"
    d._log.info("DL false-alarm / wrong-root rejection OK")

# ============================ UL TESTS ============================
async def ul_run(d, rx, m):
    clk=sig(d,"clk"); codes=dl_quant(rx)
    wr(d,"ul_mic_sel",m)
    # align sym_start to a ph0 sample_en
    for _ in range(CPS): await FallingEdge(clk); wr(d,"ul_sample_en",0); await RisingEdge(clk)
    for idx,(a,b) in enumerate(codes):
        for c in range(CPS):
            await FallingEdge(clk)
            if c==0:
                wr(d,"ul_s_i",a); wr(d,"ul_s_q",b); wr(d,"ul_sample_en",1)
                wr(d,"ul_sym_start",1 if idx==0 else 0)
            else:
                wr(d,"ul_sample_en",0); wr(d,"ul_sym_start",0)
            await RisingEdge(clk)
    wr(d,"ul_sample_en",0); wr(d,"ul_sym_start",0)
    for _ in range(400):
        await FallingEdge(clk); await RisingEdge(clk)
        if rd(d,"ul_done"): break
    await FallingEdge(clk)
    assert rd(d,"ul_est_valid")==1
    H=[]
    for k in range(30):
        wr(d,"ul_tone_idx",k); await Timer(1,"ns")
        H.append((s24(rd(d,"ul_h_i")),s24(rd(d,"ul_h_q"))))
    return dict(tau=s16(rd(d,"ul_tau_q106")),ta=rd(d,"ul_ta_samples"),
                cfo=s16(rd(d,"ul_cfo_df_q15")),snr=s16(rd(d,"ul_snr_q88")),H=H)

@cocotb.test()
async def ul_timing_cfo_snr(d):
    """UL comb-6 timing/CFO/SNR accuracy + bit-exact vs fixed-point mirror."""
    cocotb.start_soon(Clock(sig(d,"clk"),10,"ns").start()); await reset(d)
    sym=ul_symbol()
    for dly in (0,3,7):
        for cfo in (0.0,0.05,-0.2):
            rx,g=ul_chan_rx(sym,[(dly,1.0+0j)],cfo=cfo,snr_db=25,seed=3)
            r=await ul_run(d,rx,0); mir=ul_mirror(rx,0)
            assert abs(r['tau']-mir['tau'])<=1, f"tau mismatch {r['tau']} vs {mir['tau']}"
            assert abs(r['tau']/64-dly)<=0.25, f"tau {r['tau']/64} vs {dly}"
            assert r['ta']==dly, f"ta {r['ta']} vs {dly}"
            assert abs(r['cfo']-mir['cfo'])<=1
            assert abs(r['cfo']/32768-cfo)<=0.01, f"cfo {r['cfo']/32768} vs {cfo}"
            if abs(r['snr']-mir['snr'])>1:
                d._log.error("SNR DBG Aen=%d Ben=%d cv_mag=%d D=%d Pall=%d num=%d den=%d diff=%d",
                             int(d.u_ul.Aen.value), int(d.u_ul.Ben.value),
                             int(d.u_ul.cv_mag.value), int(d.u_ul.D.value),
                             int(d.u_ul.Pall.value), int(d.u_ul.num.value),
                             int(d.u_ul.den.value), int(d.u_ul.diff.value))
            assert abs(r['snr']-mir['snr'])<=1
            assert abs(r['snr']/256-25)<=3.0, f"snr {r['snr']/256}"
            assert r['H']==mir['H'], "H bit-exact mismatch"
    d._log.info("UL timing/CFO/SNR + H bit-exact OK")

@cocotb.test()
async def ul_tworay_nmse(d):
    """UL two-ray NMSE < -20 dB under DCXO pre-lock (cfo<=0.001 df), all 6 mics."""
    cocotb.start_soon(Clock(sig(d,"clk"),10,"ns").start()); await reset(d)
    sym=ul_symbol(); taps=[(0,1.0+0j),(5,0.4-0.2j),(18,0.15+0.1j)]
    for m in range(6):
        rx,g=ul_chan_rx(sym,taps,cfo=0.001,snr_db=30,seed=5)
        r=await ul_run(d,rx,m)
        bins=tone_bins(m)
        ht=[g*sum(h*cmath.exp(-2j*math.pi*b*dd/256) for dd,h in taps) for b in bins]
        num=sum(abs(h[0]/2**22+1j*h[1]/2**22-t)**2 for h,t in zip(r['H'],ht))
        den=sum(abs(t)**2 for t in ht)
        nmse=10*math.log10(max(num/den,1e-15))
        assert nmse<-20.0, f"m={m} NMSE {nmse:.1f} dB >= -20"
    d._log.info("UL two-ray NMSE < -20 dB (DCXO pre-lock) OK")
