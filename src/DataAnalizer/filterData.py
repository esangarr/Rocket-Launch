import os
import shutil
import pandas as pd
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

DIRECTORIO_BASE = os.path.dirname(os.path.abspath(__file__))
ARCHIVO_ENTRADA = os.path.join(DIRECTORIO_BASE, "datos_crudos.txt")
CARPETA_SALIDA = os.path.join(DIRECTORIO_BASE, "lanzamientos_detectados")

# --- PARÁMETROS DE DETECCIÓN ---
UMBRAL_ACELERACION = 3.5      # Cambio mínimo en m/s² para detectar lanzamiento
SEGUNDOS_ANTES = 1.0          # Tiempo antes del despegue
SEGUNDOS_DESPUES = 2.5        # Tiempo después del despegue
TIEMPO_MIN_ENTRE_VUELOS = 2.5 # Segundos mínimos entre lanzamientos

# 0. Limpiar carpeta de resultados anteriores
if os.path.exists(CARPETA_SALIDA):
    shutil.rmtree(CARPETA_SALIDA)
os.makedirs(CARPETA_SALIDA, exist_ok=True)

# 1. Leer archivo de datos crudos
filas = []
with open(ARCHIVO_ENTRADA, "r", encoding="utf-8", errors="ignore") as f:
    for linea in f:
        if "->" in linea:
            linea = linea.split("->")[1]
        partes = linea.strip().split(",")
        if len(partes) == 7:
            try:
                filas.append([float(x) for x in partes])
            except ValueError:
                continue

if not filas:
    print("No se encontraron datos válidos.")
    exit()

df = pd.DataFrame(filas, columns=["tiempo_ms", "ax", "ay", "az", "gx", "gy", "gz"])

# Reconstruir tiempo continuo en segundos y paso dt
dt_ms = df["tiempo_ms"].diff().fillna(20)
dt_ms = np.where((dt_ms < 0) | (dt_ms > 1000), 20, dt_ms)
df["dt"] = dt_ms / 1000.0
df["tiempo_s"] = np.cumsum(df["dt"])
df["tiempo_s"] -= df["tiempo_s"].iloc[0]

# 2. Compensar gravedad (-9.81 -> 0.00 en reposo) usando Filtro Complementario
ax_neta = np.zeros(len(df))
ay_neta = np.zeros(len(df))
az_neta = np.zeros(len(df))

roll = 0.0
pitch = 0.0

for i in range(len(df)):
    ax_raw = df.loc[i, "ax"]
    ay_raw = df.loc[i, "ay"]
    az_raw = df.loc[i, "az"]
    dt = df.loc[i, "dt"]

    # Detectar si esta muestra proviene de grabación con gravedad negativa (-9.81 en reposo)
    mag = np.sqrt(ax_raw**2 + ay_raw**2 + az_raw**2)
    
    if az_raw < -5.0 or np.abs(mag - 9.81) < 3.5:
        # Invertimos signo de az_raw para trabajar con fuerza normal hacia arriba (+9.81)
        az_up = -az_raw
        
        gx_rad = np.radians(df.loc[i, "gx"])
        gy_rad = np.radians(df.loc[i, "gy"])

        roll += gx_rad * dt
        pitch += gy_rad * dt

        # Corregir deriva de inclinación solo cuando está casi en reposo
        mag_up = np.sqrt(ax_raw**2 + ay_raw**2 + az_up**2)
        if np.abs(mag_up - 9.81) < 1.5:
            roll_acc = np.arctan2(ay_raw, az_up)
            pitch_acc = np.arctan2(-ax_raw, np.sqrt(ay_raw**2 + az_up**2))
            roll = 0.98 * roll + 0.02 * roll_acc
            pitch = 0.98 * pitch + 0.02 * pitch_acc

        # Proyección de gravedad en ejes inclinados
        grav_x = -9.81 * np.sin(pitch)
        grav_y =  9.81 * np.sin(roll) * np.cos(pitch)
        grav_z =  9.81 * np.cos(roll) * np.cos(pitch)

        # Aceleración neta: 0 en reposo, + al subir, - al caer
        ax_neta[i] = ax_raw - grav_x
        ay_neta[i] = ay_raw - grav_y
        az_neta[i] = az_up - grav_z
    else:
        # Si ya venía grabado como aceleración neta (cercano a 0 en reposo)
        roll, pitch = 0.0, 0.0
        ax_neta[i] = ax_raw
        ay_neta[i] = ay_raw
        az_neta[i] = az_raw

# Ajuste fino de sesgo residual en reposo (centra exactamente en 0.00 m/s²)
ax_neta -= np.median(ax_neta)
ay_neta -= np.median(ay_neta)
az_neta -= np.median(az_neta)

df["ax"] = np.round(ax_neta, 3)
df["ay"] = np.round(ay_neta, 3)
df["az"] = np.round(az_neta, 3)
df["accel_total"] = np.round(np.sqrt(df["ax"]**2 + df["ay"]**2 + df["az"]**2), 3)

# 3. Detectar lanzamientos reales
indices_eventos = []
ultimo_tiempo_evento = -999

for idx, row in df.iterrows():
    if row["accel_total"] > UMBRAL_ACELERACION:
        if (row["tiempo_s"] - ultimo_tiempo_evento) >= TIEMPO_MIN_ENTRE_VUELOS:
            indices_eventos.append(idx)
            ultimo_tiempo_evento = row["tiempo_s"]

print(f"\nSe detectaron {len(indices_eventos)} lanzamientos reales.\n")

# Gráfica general
fig, ax = plt.subplots(figsize=(12, 4))
ax.plot(df["tiempo_s"], df["az"], label="Az Neta (Vertical)", color="steelblue")
ax.axhline(0, color="gray", linestyle="--", linewidth=0.9, label="Reposo (0 m/s²)")
for n, idx in enumerate(indices_eventos, 1):
    t_ev = df.loc[idx, "tiempo_s"]
    ax.axvline(t_ev, color="red", linestyle="--", alpha=0.7)
    ax.text(t_ev, df["az"].max(), f" L{n}", color="red", fontweight="bold")
ax.set_title("Aceleración Vertical Neta (0 = Reposo | + Ascenso | - Descenso)")
ax.set_xlabel("Tiempo total (s)")
ax.set_ylabel("Az Neta (m/s²)")
ax.legend(loc="upper right")
ax.grid(True, linestyle=":", alpha=0.6)
fig.tight_layout()
fig.savefig(os.path.join(CARPETA_SALIDA, "0_resumen_general.png"), dpi=120)
plt.close(fig)

# 4. Guardar CSV y graficar cada lanzamiento individual
for i, idx in enumerate(indices_eventos, start=1):
    t_centro = df.loc[idx, "tiempo_s"]
    t_inicio = max(0, t_centro - SEGUNDOS_ANTES)
    t_fin = t_centro + SEGUNDOS_DESPUES

    vuelo = df[(df["tiempo_s"] >= t_inicio) & (df["tiempo_s"] <= t_fin)].copy()
    vuelo["tiempo_vuelo_s"] = np.round(vuelo["tiempo_s"] - t_centro, 3)

    nombre_csv = os.path.join(CARPETA_SALIDA, f"lanzamiento_{i}.csv")
    vuelo[["tiempo_vuelo_s", "ax", "ay", "az", "accel_total", "gx", "gy", "gz"]].to_csv(nombre_csv, index=False)

    print(f"Lanzamiento #{i}: t = {t_centro:.2f}s | Ascenso máx (+Az) = {vuelo['az'].max():.2f} m/s² | Descenso máx (-Az) = {vuelo['az'].min():.2f} m/s²")

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
    fig.suptitle(f"Lanzamiento #{i} — Aceleración Neta (t = 0s es el despegue)", fontsize=13, fontweight="bold")

    ax1.plot(vuelo["tiempo_vuelo_s"], vuelo["ax"], label="Ax (Lateral)", alpha=0.8)
    ax1.plot(vuelo["tiempo_vuelo_s"], vuelo["ay"], label="Ay (Lateral)", alpha=0.8)
    ax1.plot(vuelo["tiempo_vuelo_s"], vuelo["az"], label="Az (+ Ascenso / - Descenso)", linewidth=2, color="red")
    ax1.axhline(0, color="gray", linestyle="--", linewidth=0.9, label="Reposo (0 m/s²)")
    ax1.axvline(0, color="black", linestyle=":", linewidth=1.0, label="Despegue")
    ax1.set_ylabel("Aceleración Neta (m/s²)")
    ax1.grid(True, linestyle=":", alpha=0.6)
    ax1.legend(loc="upper right")

    ax2.plot(vuelo["tiempo_vuelo_s"], vuelo["gx"], label="Gx", alpha=0.85)
    ax2.plot(vuelo["tiempo_vuelo_s"], vuelo["gy"], label="Gy", alpha=0.85)
    ax2.plot(vuelo["tiempo_vuelo_s"], vuelo["gz"], label="Gz", alpha=0.85)
    ax2.axvline(0, color="black", linestyle=":", linewidth=1.0)
    ax2.set_xlabel("Tiempo relativo al lanzamiento (segundos)")
    ax2.set_ylabel("Velocidad Angular (°/s)")
    ax2.grid(True, linestyle=":", alpha=0.6)
    ax2.legend(loc="upper right")

    fig.tight_layout()
    fig.savefig(os.path.join(CARPETA_SALIDA, f"grafica_lanzamiento_{i}.png"), dpi=120)
    plt.close(fig)

print(f"\n¡Listo! Revisa la carpeta '{CARPETA_SALIDA}'.")