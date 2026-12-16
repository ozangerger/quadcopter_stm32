#!/usr/bin/env python3
"""Stage 1 audit of the roll and pitch plant model (system-identification skill).

    scripts/audit_roll_pitch.py

1. Sensitivity: how the margins of the roll/pitch loop move when K or T_d change, and when the
   motor delay is split into a lag and a shorter delay (scripts/loop_roll_pitch.py model).
2. What the 250 Hz SD logs contain: airborne time, stick activity per axis, collective, battery.
3. What the existing logs can identify: instrumental-variables fit of d(rate)/dt = K u(t - T_d) per
   axis over all usable flights (the stick setpoint is the instrument), the residual against T_d,
   a bootstrap over flights, and the fit by collective and battery group.

The fit is crude (no damping, no lag, 250 Hz data, band 0.3 to 10 Hz). It says what the logs can
and cannot tell; it is not the model of docs/loops/roll_pitch.md. Needs numpy and scipy.
"""
import glob
import re
import sys
from pathlib import Path

import numpy as np
from scipy.signal import butter, sosfiltfilt

sys.path.insert(0, str(Path(__file__).resolve().parent))
import loop_roll_pitch as lr
import loopkit as lk
import tune_attitude as ta

ROOT = Path(__file__).resolve().parent.parent


def sensitivity_and_inventory():
    # ---------- 1 sensitivity ----------
    print("== sensitivity of the roll/pitch margins (nominal K 0.27, Td 48 ms)")
    def row(lbl,L):
        m=lk.margins(L,3)
        print("%-34s PM %5.1f  GMup %5.1f  GMdn %5.1f  Ms %.2f"%(lbl,min(p for p,_ in m['cross']),m['up'],m['down'],m['ms']))
    for k in (0.7,1.0,1.3,1.6,2.0): row("K x%.1f"%k, lr.loops(k,ta.TD)[0])
    for td in (0.024,0.036,0.048,0.060,0.072,0.096): row("Td %d ms"%(td*1000), lr.loops(1.0,td)[0])
    row("pitch fit K 0.28, Td 36 ms", lr.loops(0.28/0.27,0.036)[0])
    # lag + delay split with the same low-frequency phase (tau + Td_pure = 48 ms)
    S=lr.S
    def with_lag(tau,td):
        gp=lr.KU*np.exp(-S*td)/(S*(1+S*tau))
        pi=lr.KP+lr.KI/S
        return gp*(pi*(lr.AP*lr.HN/S+lr.HN*lr.HL)+lr.KD*S*lr.HD*lr.HN*lr.HL)
    for tau,td in ((0.030,0.018),(0.020,0.028),(0.040,0.008)):
        row("lag %d ms + delay %d ms"%(tau*1000,td*1000), with_lag(tau,td))

    # ---------- 2 inventory of the logs ----------
    print("\n== what the 250 Hz logs contain")
    rows=[]
    for p in sorted(glob.glob(str(ROOT / 'logs' / 'flight_*.csv'))):
        try:
            t=Path(p).read_text().splitlines()
        except Exception: continue
        hdr=[l for l in t if l.startswith('F,ms')]
        if not hdr: continue
        h=hdr[0].split(',')[1:]
        if 'gx_dps' not in h: continue
        d=np.array([l.split(',')[1:] for l in t if l.startswith('F,') and not l.startswith('F,ms')],float)
        c={k:d[:,i] for i,k in enumerate(h)}
        if c['ms'][1]-c['ms'][0]!=4: continue
        air=np.flatnonzero(c['thr_us']>1420)
        if len(air)<10*250: continue
        a=slice(air[0]+375,air[-1]-250)
        n=int(re.search(r'flight_(\d+)',p).group(1))
        bp=butter(2,[0.3,5],'bandpass',fs=250,output='sos')
        sr,spp=np.std(sosfiltfilt(bp,c['sp_roll'][a])),np.std(sosfiltfilt(bp,c['sp_pitch'][a]))
        rows.append((n,(air[-1]-air[0])/250,sr,spp,np.median(c['thr_us'][a]),np.percentile(c['thr_us'][a],5),np.percentile(c['thr_us'][a],95),np.median(c['vbat'][a])))
    print("flight  air_s  roll_stick_rms pitch_stick_rms(deg, 0.3-5Hz)  thr med [p5..p95]  vbat")
    for r in rows: print("%5d %6.0f %8.2f %8.2f %12.0f [%d..%d] %6.2f"%r)



def existing_data_fit():
    LP=butter(4,12,fs=250,output='sos'); BP=butter(2,[0.3,10],'bandpass',fs=250,output='sos')
    LAGS=[int(x*250) for x in (-0.2,-0.1,0,0.1,0.2,0.3)]
    def load(p):
        t=Path(p).read_text().splitlines()
        hdr=[l for l in t if l[:2] in('F,','I,') and ',ms,' in l[:6]+',']
        hdr=[l for l in t if l.split(',')[1:2]==['ms']][0].split(',')[1:]
        d=np.array([l.split(',')[1:] for l in t if l[:2] in('F,','I,') and l.split(',')[1]!='ms' and not l.endswith(' end')],float)
        c={k:d[:,i] for i,k in enumerate(hdr)}
        if 'gx_dps' not in c or c['ms'][1]-c['ms'][0]!=4: return None
        air=np.flatnonzero(c['thr_us']>1420)
        if len(air)<10*250: return None
        a=slice(air[0]+375,air[-1]-250)
        out=dict(thr=np.median(c['thr_us'][a]),vbat=np.median(c['vbat'][a]))
        for ax,(u,w,sp) in {'roll':((-c['m1']-c['m2']+c['m3']+c['m4'])/4,c['gx_dps'],c['sp_roll']),'pitch':((c['m1']-c['m2']-c['m3']+c['m4'])/4,c['gy_dps'],c['sp_pitch'])}.items():
            acc=np.gradient(sosfiltfilt(LP,np.radians(w[a])),1/250)
            out[ax]=dict(ub=sosfiltfilt(BP,u[a]),ab=sosfiltfilt(BP,acc),zb=sosfiltfilt(BP,sp[a]))
        return out
    def fit(fl,ax,td):
        nd=int(round(td*250)); R=[];Y=[]
        for f in fl:
            s=f[ax]; ud=np.roll(s['ub'],nd)
            for lag in LAGS:
                z=np.roll(s['zb'],lag); R.append((z*ud).sum()); Y.append((z*s['ab']).sum())
        R=np.array(R);Y=np.array(Y); k=(R@Y)/(R@R)
        return k, float(np.sum((Y-k*R)**2)/np.sum(Y**2))
    TDS=np.arange(-0.016,0.1201,0.008)
    def best(fl,ax):
        res=[(fit(fl,ax,td)[1],td) for td in TDS]; r,td=min(res); return td,fit(fl,ax,td)[0],r,res
    data={}
    for p in sorted(glob.glob(str(ROOT / 'logs' / 'flight_*.csv'))):
        n=re.search(r'flight_(\d+)',p).group(1)
        try: f=load(p)
        except Exception as e: continue
        if f and f['vbat']>10: data[p]=f
    print("usable flights:",len(data))
    rng=np.random.default_rng(1)
    for ax in ('roll','pitch'):
        fl=list(data.values())
        td,k,r,res=best(fl,ax)
        print("\n%s all flights: Td_best %.0f ms, K %.3f /us (x1000=%.0f), residual %.3f"%(ax,td*1000,k,k*1000,r))
        print("  residual vs Td:", " ".join("%d:%.2f"%(round(t*1000),x) for x,t in res[::2]))
        bs=[]
        for _ in range(100):
            idx=rng.integers(0,len(fl),len(fl)); b=best([fl[i] for i in idx],ax); bs.append((b[0],b[1]))
        bs=np.array(bs); print("  bootstrap over flights: Td 5-95%%: %.0f..%.0f ms, K 5-95%%: %.3f..%.3f"%(np.percentile(bs[:,0],5)*1000,np.percentile(bs[:,0],95)*1000,np.percentile(bs[:,1],5),np.percentile(bs[:,1],95)))
        # operating point groups
        thr=np.array([f['thr'] for f in fl]); v=np.array([f['vbat'] for f in fl])
        for name,mask in (("collective < median",thr<np.median(thr)),("collective >= median",thr>=np.median(thr)),("battery < median",v<np.median(v)),("battery >= median",v>=np.median(v))):
            g=[f for f,m in zip(fl,mask) if m]; tdg,kg,rg,_=best(g,ax)
            print("  %-22s n=%2d: Td %3.0f ms  K %.3f  residual %.3f   (thr %.0f, vbat %.2f)"%(name,len(g),tdg*1000,kg,rg,np.mean(thr[mask]),np.mean(v[mask])))



if __name__ == "__main__":
    sensitivity_and_inventory()
    print()
    existing_data_fit()
