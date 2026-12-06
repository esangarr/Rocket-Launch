import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
import os

ARCHIVO_ENTRADA = "datos_crudos.txt"
CARPETA_SALIDA = "lanzamientos_detectados"

# --- PARÁMETROS DE DETECCIÓN (AJÚSTALOS SI HACE FALTA) ---
UMBRAL_ACELERACION = 3.5   # Qué tan fuerte debe ser el jalón respecto al reposo (en m/s²)
SEGUNDOS_ANTES = 1.0       # Cuánto tiempo guardar antes del despegue
SEGUNDOS_DESPUES = 2.5     # Cuánto tiempo guardar después del despegue
TIEMPO_MIN_ENTRE_VUELOS = 2.0 # Segundos mínimos entre un lanzamiento y otro para no duplicar

os.makedirs(CARPETA_SALIDA, exist_ok=True)

# 1. Leer todo el archivo continuo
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

# Si hubo reinicios del ESP32, reconstruimos un tiempo continuo para no perder muestras
dt = df["tiempo_ms"].diff().fillna(20)
dt = np.where((dt < 0) | (dt > 1000), 20, dt)
df["tiempo_s"] = np.cumsum(dt) / 1000.0
df["tiempo_s"] -= df["tiempo_s"].iloc[0]

# Calculamos qué tanto se aleja la aceleración del estado en reposo (gravedad = 9.81)
df["accel_total"] = np.sqrt(df["ax"]**2 + df["ay"]**2 + df["az"]**2)
df["dinamica"] = np.abs(df["accel_total"] - 9.81) + (np.sqrt(df["ax"]**2 + df["ay"]**2) * 0.5)

# 2. Detectar automáticamente los momentos de lanzamiento
indices_eventos = []
ultimo_tiempo_evento = -999

for idx, row in df.iterrows():
    if row["dinamica"] > UMBRAL_ACELERACION:
        if (row["tiempo_s"] - ultimo_tiempo_evento) >= TIEMPO_MIN_ENTRE_VUELOS:
            indices_eventos.append(idx)
            ultimo_tiempo_evento = row["tiempo_s"]

print(f"\nSe detectaron {len(indices_eventos)} lanzamientos en la grabación.\n")

# Primero generamos una gráfica general para que veas dónde detectó cada lanzamiento
plt.figure(figsize=(12, 4))
plt.plot(df["tiempo_s"], df["az"], label="Az (Vertical)", color="steelblue")
for n, idx in enumerate(indices_eventos, 1):
    t_ev = df.loc[idx, "tiempo_s"]
    plt.axvline(t_ev, color="red", linestyle="--", alpha=0.7)
    plt.text(t_ev, df["az"].max(), f" L{n}", color="red", fontweight="bold")
plt.title("Línea de tiempo completa y lanzamientos detectados")
plt.xlabel("Tiempo total (s)")
plt.ylabel("Az (m/s²)")
plt.grid(True, linestyle=":", alpha=0.6)
plt.tight_layout()
plt.savefig(os.path.join(CARPETA_SALIDA, "0_resumen_general.png"), dpi=150)

# 3. Recortar, guardar CSV y graficar cada lanzamiento por separado
for i, idx in enumerate(indices_eventos, start=1):
    t_centro = df.loc[idx, "tiempo_s"]
    t_inicio = max(0, t_centro - SEGUNDOS_ANTES)
    t_fin = t_centro + SEGUNDOS_DESPUES

    vuelo = df[(df["tiempo_s"] >= t_inicio) & (df["tiempo_s"] <= t_fin)].copy()
    vuelo["tiempo_vuelo_s"] = vuelo["tiempo_s"] - t_centro  # 0.00 s = instante exacto del lanzamiento

    # Guardar CSV individual
    nombre_csv = os.path.join(CARPETA_SALIDA, f"lanzamiento_{i}.csv")
    vuelo[["tiempo_vuelo_s", "ax", "ay", "az", "accel_total", "gx", "gy", "gz"]].to_csv(nombre_csv, index=False)

    print(f"Lanzamiento #{i}: t = {t_centro:.2f}s | Az máx = {vuelo['az'].max():.2f} m/s² | Az mín = {vuelo['az'].min():.2f} m/s² -> Guardado en {nombre_csv}")

    # Gráfica individual del lanzamiento
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
    fig.suptitle(f"Lanzamiento #{i} (t = 0s es el despegue)", fontsize=13, fontweight="bold")

    ax1.plot(vuelo["tiempo_vuelo_s"], vuelo["ax"], label="Ax (Lateral)", alpha=0.8)
    ax1.plot(vuelo["tiempo_vuelo_s"], vuelo["ay"], label="Ay (Lateral)", alpha=0.8)
    ax1.plot(vuelo["tiempo_vuelo_s"], vuelo["az"], label="Az (Vertical)", linewidth=2, color="red")
    ax1.axvline(0, color="black", linestyle="--", linewidth=0.9, label="Detección")
    ax1.axhline(-9.81, color="gray", linestyle=":", linewidth=0.9)
    ax1.set_ylabel("Aceleración (m/s²)")
    ax1.grid(True, linestyle=":", alpha=0.6)
    ax1.legend(loc="upper right")

    ax2.plot(vuelo["tiempo_vuelo_s"], vuelo["gx"], label="Gx", alpha=0.85)
    ax2.plot(vuelo["tiempo_vuelo_s"], vuelo["gy"], label="Gy", alpha=0.85)
    ax2.plot(vuelo["tiempo_vuelo_s"], vuelo["gz"], label="Gz", alpha=0.85)
    ax2.axvline(0, color="black", linestyle="--", linewidth=0.9)
    ax2.set_xlabel("Tiempo relativo al lanzamiento (segundos)")
    ax2.set_ylabel("Velocidad Angular (°/s)")
    ax2.grid(True, linestyle=":", alpha=0.6)
    ax2.legend(loc="upper right")

    plt.tight_layout()
    plt.savefig(os.path.join(CARPETA_SALIDA, f"grafica_lanzamiento_{i}.png"), dpi=150)
    plt.close(fig) # Cierra cada figura tras guardarla para no saturar tu pantalla si son muchos

print(f"\n¡Listo! Revisa la carpeta '{CARPETA_SALIDA}' para ver todas las gráficas y CSVs.")