import numpy as np, sys
d=np.genfromtxt(sys.argv[1],delimiter=',',names=True)
t=d['t_s']; Ts=0.005; r=t>=t[-1]-8
K=np.array([-13.5293,-11.6908,-18.0968,-1.26778])*1.669631
S=np.vstack([d['x_m'],d['xd_m_s'],d['th_rad'],d['thd_rad_s']]).T
v=d['v_cmd']
def Z(y,f0):
    y=y[r]-y[r].mean(); w=np.hanning(len(y)); Y=np.fft.rfft(y*w); f=np.fft.rfftfreq(len(y),Ts); i=np.argmin(abs(f-f0)); 
    # sum over +-1.5 Hz complex projection via demodulation
    tt=t[r]; return 2*np.sum((y)*np.exp(-2j*np.pi*f0*tt)*w)/w.sum()
f0=23.0
# check v_cmd = -K s
vc=-(S@K); print('v_cmd vs -K s: max dif %.3f V; std v %.2f'%(np.max(abs(vc[r]-v[r])),v[r].std()))
zv=Z(v,f0); print('v_cmd @23Hz: amp %.2f V fase %.0f'%(abs(zv),np.degrees(np.angle(zv))))
for i,n in enumerate(['x','xd','th','thd']):
    zi=-K[i]*Z(S[:,i],f0); print('  termino %3s: amp %.2f V  fase %5.0f  proyeccion sobre v %.2f V'%(n,abs(zi),np.degrees(np.angle(zi)),np.real(zi*np.conj(zv))/abs(zv)))
# alpha from counts and theta from gyro integration
q=2*np.pi/(28*20); alpha=-((d['pL']+d['pR'])/2)*q
gy=-(d['gy_raw']/32.8-1.20805)*np.pi/180
zg=Z(gy,f0); zth=Z(d['th_rad'],f0); za=Z(alpha,f0)
w=2*np.pi*f0
print('theta obs amp %.3f deg; theta por giro %.3f deg fase rel %.0f; alpha (rel cuerpo) amp %.3f deg fase rel th_obs %.0f'%(np.degrees(abs(zth)),np.degrees(abs(zg)/w),np.degrees(np.angle(zg/(1j*w)/zth)),np.degrees(abs(za)),np.degrees(np.angle(za/zth))))
wheel=za+zg/(1j*w)  # x/r_w = alpha+theta
print('rueda (alpha+theta_giro) amp %.3f deg fase rel th_obs %.0f -> x %.2f mm'%(np.degrees(abs(wheel)),np.degrees(np.angle(wheel/zth)),abs(wheel)*0.01651*1e3))
print('x obs amp %.2f mm, xd obs amp %.3f m/s'%(abs(Z(d['x_m'],f0))*1e3,abs(Z(d['xd_m_s'],f0))))
ax=d['ax_raw']/8192; az=d['az_raw']/8192
print('acel ax amp %.3f g, az amp %.3f g'%(abs(Z(ax,f0)),abs(Z(az,f0))))
g=9.81; h=0.0566; rw=0.01651
zth_g=zg/(1j*w); zx=rw*(za+zth_g)
pred=(-w**2*zx + h*(-w**2)*zth_g - g*zth_g)/g
zaz=Z(az,f0)
print('az medido %.3f g fase %.0f | rigido predicho %.3f g fase %.0f | solo h*thdd %.3f, solo xdd %.3f'%(abs(zaz),np.degrees(np.angle(zaz)),abs(pred),np.degrees(np.angle(pred)),abs(h*w**2*zth_g/g),abs(w**2*zx/g)))
# with theta from observer
zx2=rw*(za+zth); pred2=(-w**2*zx2 - h*w**2*zth - g*zth)/g
print('  con theta del observador: %.3f g fase %.0f'%(abs(pred2),np.degrees(np.angle(pred2))))
# per motor alpha L,R
for n in ['pL','pR']:
    zz=Z(-d[n]*q,f0); print('  alpha %s amp %.3f deg fase rel th_obs %.0f'%(n,np.degrees(abs(zz)),np.degrees(np.angle(zz/zth))))
