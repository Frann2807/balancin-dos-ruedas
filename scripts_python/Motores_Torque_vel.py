import matplotlib.pyplot as plt

# Datos
cargas_g = [15,20, 25, 30, 35, 40, 45]  # gramos
velocidades = [600,1100, 1400, 1700, 1900, 2100, 2400]  # pulsos/seg

# Conversion: torque = F * r
# F = m * g
# Para todos los casos se multiplica por el radio de 14 mm
g = 9.81
radio = 0.014  # m

torques = []
for m in cargas_g:
    torques.append((m / 1000) * g * radio)

# Graficar
plt.figure()
plt.plot(velocidades, torques, marker="o", linestyle="-")
plt.xlabel("Velocidad (pulsos/seg)")
plt.ylabel("Torque (N·m)")
plt.title("Torque vs Velocidad")
plt.grid(True)
plt.show()
