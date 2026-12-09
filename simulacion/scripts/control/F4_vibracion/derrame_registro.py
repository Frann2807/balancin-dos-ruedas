"""Metrica de derrame: aceleracion tangencial en la altura de la IMU (a_z del cuerpo)
y angulo aparente de la gravedad atan(a_z/a_x), que es lo que inclina la superficie de
un liquido respecto del recipiente. Regimen: ultimos 8 s. Uso: python derrame_registro.py archivos..."""
import sys, numpy as np
for f in sys.argv[1:]:
    d = np.genfromtxt(f, delimiter=',', names=True); t = d['t_s']; r = t >= t[-1] - 8
    ax = d['ax_raw'][r]/8192; az = d['az_raw'][r]/8192
    ang = np.degrees(np.arctan2(az, ax)); ang -= ang.mean()
    azc = (az - az.mean())*9.81
    y = azc*np.hanning(len(azc)); Y = np.abs(np.fft.rfft(y))**2; fr = np.fft.rfftfreq(len(y), 0.005)
    alta = Y[fr > 4].sum()/Y[fr > 0.1].sum()
    Z = np.fft.rfft(azc); Zb = Z.copy(); Zb[fr > 4] = 0; baja = np.fft.irfft(Zb, len(azc))
    Za = Z.copy(); Za[fr <= 4] = 0; altaS = np.fft.irfft(Za, len(azc))
    g = 9.81
    print('%-20s a_z total: desvio %.2f m/s2 (energia > 4 Hz %.2f) | banda < 4 Hz: desvio %.3f m/s2, pico %.2f m/s2 = %.1f deg de gravedad aparente | banda > 4 Hz: desvio %.2f m/s2'
          % (f.split('/')[-1].replace('.csv',''), azc.std(), alta, baja.std(), abs(baja).max(), np.degrees(np.arctan(abs(baja).max()/g)), altaS.std()))
