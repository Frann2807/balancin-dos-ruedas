import numpy as np, sys
d=np.genfromtxt(sys.argv[1],delimiter=',',names=True)
t=d['t_s']; n=len(t); Ts=0.005
r=t>=t[-1]-8
def spec(y):
    y=y[r]-np.mean(y[r]); w=np.hanning(len(y)); Y=np.fft.rfft(y*w); f=np.fft.rfftfreq(len(y),Ts); return f,Y
deg=180/np.pi
sig={'th':d['th_rad']*deg,'thd':d['thd_rad_s'],'gy':d['gy_raw']/32.8,'pL':d['pL'],'pR':d['pR'],'uL':d['uL'],'uR':d['uR'],'xd':d['xd_m_s'],'thK':d['thK_rad']*deg,'az':d['az_raw'],'ax':d['ax_raw'],'b':d['b_rad_s']}
f,Yth=spec(sig['th'])
band=(f>4)&(f<40)
i=np.argmax(np.abs(Yth)*band); f0=f[i]; print('pico th 4-40 Hz: %.2f Hz'%f0)
# amplitude via narrow band (+-1.5 Hz) RMS*sqrt2
for k,v in sig.items():
    ff,Y=spec(v); m=(ff>f0-2)&(ff<f0+2)
    P=np.abs(Y)**2; tot=P[(ff>0.2)].sum()
    # amplitude from bandpassed reconstruction
    Yb=np.zeros_like(Y); Yb[m]=Y[m]; yb=np.fft.irfft(Yb,len(v[r]))/np.hanning(len(v[r])).mean()
    ph=np.angle(Y[i])-np.angle(Yth[i])
    print('%4s amp@f0 %8.3f  frac banda %.2f  fase rel th %7.1f deg  std %8.3f'%(k,np.sqrt(2)*yb.std(),P[m].sum()/tot,np.degrees((ph+np.pi)%(2*np.pi)-np.pi),v[r].std()))
# peaks list for th, uL, gy
for k in ['th','uL','gy','pL','pR']:
    ff,Y=spec(sig[k]); A=np.abs(Y); idx=np.argsort(A*(ff>1))[::-1][:6]
    print(k,'picos',[round(ff[j],2) for j in idx])
