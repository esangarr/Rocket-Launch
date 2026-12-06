# 🚀 Rocket-Launch — Nose Cone IMU Telemetry & Post-Flight Analysis

A complete onboard telemetry and post-flight data analysis system built for experimental rocketry. Powered by an **ESP32-C3 SuperMini** and an **MPU6050 6-axis IMU** housed inside the rocket's nose cone, the firmware logs calibrated, gravity-compensated linear acceleration and angular velocity to internal Flash (`LittleFS`) at **50 Hz**, while a dedicated **Python** pipeline (`filterData.py`) cleans raw serial dumps, isolates individual launch events, exports structured `.csv` datasets, and generates flight dynamics plots.

---

## 📋 Table of Contents
1. [System Architecture & Theory of Operation](#-system-architecture--theory-of-operation)
2. [Hardware & Wiring Diagram](#-hardware--wiring-diagram)
3. [Repository Structure](#-repository-structure)
4. [Firmware User Manual (ESP32-C3)](#-firmware-user-manual-esp32-c3)
5. [Post-Flight Analysis Manual (Python)](#-post-flight-analysis-manual-python)
6. [Telemetry Data Schema](#-telemetry-data-schema)
7. [Troubleshooting & Calibration Notes](#-troubleshooting--calibration-notes)

---

## 🧠 System Architecture & Theory of Operation

Because the IMU is mounted at a physical angle inside the nose cone and raw accelerometers always measure Earth's gravitational pull ($9.81\text{ m/s}^2$), raw sensor outputs cannot be used directly to measure rocket thrust or flight trajectory. This system solves both problems in two stages:

### 1. 3D Coordinate Frame Alignment & Scale Calibration
* **Gyroscope Bias Removal:** Subtracts static hardware zero-rate offsets (`GYRO_BIAS_X/Y/Z`) before integration.
* **Rotation Matrix ($R$):** Transforms raw sensor axes $(a_x, a_y, a_z)$ into the rocket's body frame, aligning $+Z$ strictly along the longitudinal axis toward the nose cone tip and scaling magnitude via `ESCALA_ACCEL`.

### 2. Gravity Compensation (Complementary Filter)
To output **net linear acceleration** ($0.00\text{ m/s}^2$ at rest, positive during powered ascent, negative during descent/free-fall):
* **Orientation Tracking:** Integrates calibrated pitch and roll rates ($\omega_x, \omega_y$) at $dt = 0.02\text{ s}$ ($50\text{ Hz}$) to track the rocket's tilt angle in flight.
* **Smart Drift Correction:** Fuses accelerometer tilt angles ($2\%$ weight) *only* when total acceleration magnitude is within $1.5\text{ m/s}^2$ of $1g$ ($9.81\text{ m/s}^2$), preventing motor thrust from corrupting attitude estimation during liftoff.
* **Gravity Subtraction:** Projects the gravity vector onto the tilted rocket frame and subtracts it from the rotated accelerometer readings.

### 3. Buffered Flash Logging (`LittleFS`)
* Samples are buffered in RAM and flushed to `/imu.csv` every **50 samples (1 second)** to minimize Flash wear and prevent sample drops during high-G motor burns.

---

## 🔌 Hardware & Wiring Diagram

* **Microcontroller:** ESP32-C3 SuperMini
* **IMU Sensor:** InvenSense MPU6050 ($\pm 16g$ accelerometer range, $\pm 2000^\circ/\text{s}$ gyroscope range, $21\text{ Hz}$ DLPF)
* **Protocol:** I2C (`Wire`)

| MPU6050 Pin | ESP32-C3 SuperMini Pin | Description |
| :--- | :--- | :--- |
| **VCC** | `3.3V` | Regulated 3.3V Power |
| **GND** | `GND` | Common Ground |
| **SDA** | `GPIO 8` | I2C Serial Data |
| **SCL** | `GPIO 9` | I2C Serial Clock |

---

## 📂 Repository Structure

```text
Rocket-Launch/
├── src/
│   ├── IMU_lectures/
│   │   └── IMU_lectures.ino         # ESP32-C3 Arduino firmware (LittleFS + Complementary Filter)
│   └── DataAnalizer/
│       ├── filterData.py            # Automated log cleaner, launch detector, CSV & plot generator
│       ├── datos_crudos.txt         # Raw serial capture input file
│       └── lanzamientos_detectados/ # Auto-generated folder with per-launch CSVs and PNG plots
├── LICENSE
└── README.md
```

---

## 🛰️ Firmware User Manual (ESP32-C3)

### Step 1: Flashing the Firmware
1. Open **Arduino IDE** and install the **ESP32** board support package.
2. Install the required libraries from the Library Manager:
   * `Adafruit MPU6050`
   * `Adafruit Unified Sensor`
3. Open `src/IMU_lectures/IMU_lectures.ino`.
4. Select **Board:** `ESP32C3 Dev Module` and set **USB CDC On Boot:** `Enabled` (if using the native USB port).
5. Connect the ESP32-C3 and click **Upload**.

### Step 2: Serial Control Commands (`115200 baud`)
Place the rocket upright on the launch pad before starting a recording so the complementary filter initializes at $0^\circ$ pitch and roll:

| Command | Action | Description |
| :--- | :--- | :--- |
| **`G`** | **Grabar (Record)** | Resets initial attitude angles, creates/appends `/imu.csv`, and logs 50 Hz telemetry. Prints a `.` every second when flushing to Flash. |
| **`P`** | **Parar (Stop)** | Flushes remaining buffered samples to Flash, stops logging, and displays remaining `LittleFS` memory. |
| **`L`** | **Leer (Read CSV)** | Stops any active recording and prints the entire `/imu.csv` file over Serial between `INICIO CSV` and `FIN CSV` markers. |
| **`B`** | **Borrar (Erase)** | Permanently deletes `/imu.csv` from internal Flash to free up storage space. |

---

## 📊 Post-Flight Analysis Manual (Python)

### Step 1: Install Dependencies
Ensure Python 3.9+ is installed, then install the required scientific and plotting packages:

```bash
pip install pandas numpy matplotlib pyserial
```

### Step 2: Export Raw Telemetry from the ESP32-C3
Because the Arduino IDE 2.x Serial Monitor only renders visible lines when dragging with the mouse, use one of these two methods to extract the complete flight log:
* **Method A (Quick Copy):** Click inside the Arduino Serial Monitor output window after sending `L`, press **`Ctrl + A`** followed by **`Ctrl + C`**, and paste the entire output into `src/DataAnalizer/datos_crudos.txt`.
* **Method B (Direct Serial Capture):** Close the Serial Monitor and capture the port directly using a serial terminal (e.g., PuTTY session logging) or `pyserial` into `src/DataAnalizer/datos_crudos.txt`.

### Step 3: Run the Automated Flight Analyzer
Execute `filterData.py` from any directory:

```bash
python src/DataAnalizer/filterData.py
```

#### What `filterData.py` Does Automatically:
1. **Sanitizes Serial Logs:** Strips Arduino timestamps (`HH:MM:SS.mmm -> `), menu text, incomplete lines, and duplicate headers.
2. **Reconstructs Continuous Time:** Handles ESP32 reboots or recording pauses by rebuilding a continuous relative timeline (`tiempo_s`).
3. **Retroactive Gravity & Bias Compensation:** Automatically detects whether a log was recorded with raw gravity (`-9.81 m/s²`) or net acceleration, applies a 3D complementary filter + median zero-offset correction, and normalizes rest state to **`0.00 m/s²`** (`+` ascent, `-` descent).
4. **Detects & Splits Multiple Launches:** Scans for dynamic acceleration spikes exceeding `UMBRAL_ACELERACION` (`3.5 m/s²`), slicing a window (`1.0 s` before to `2.5 s` after liftoff) for every individual launch.
5. **Exports Clean CSVs & Plots:** Clears old outputs and saves fresh files inside `src/DataAnalizer/lanzamientos_detectados/`:
   * `0_resumen_general.png` — Full session timeline marking every detected launch (`L1`, `L2`, ...).
   * `lanzamiento_N.csv` — Time-aligned telemetry table for launch `N` ($t = 0.00\text{ s}$ at liftoff).
   * `grafica_lanzamiento_N.png` — Dual-panel plot of 3-axis net acceleration ($\text{m/s}^2$) and angular velocity ($^\circ/\text{s}$).

---

## 📈 Telemetry Data Schema

Each exported `lanzamiento_N.csv` file contains the following columns:

| Column | Unit | Description |
| :--- | :--- | :--- |
| `tiempo_vuelo_s` | $\text{s}$ | Relative flight time ($0.000\text{ s}$ = detected liftoff trigger) |
| `ax` | $\text{m/s}^2$ | Net lateral acceleration along rocket X-axis |
| `ay` | $\text{m/s}^2$ | Net lateral acceleration along rocket Y-axis |
| `az` | $\text{m/s}^2$ | Net longitudinal acceleration ($0$ = rest, $+$ = ascent, $-$ = descent) |
| `accel_total` | $\text{m/s}^2$ | Total 3D net acceleration magnitude $\sqrt{a_x^2 + a_y^2 + a_z^2}$ |
| `gx` | $^\circ/\text{s}$ | Roll/Pitch angular rate around rocket X-axis |
| `gy` | $^\circ/\text{s}$ | Roll/Pitch angular rate around rocket Y-axis |
| `gz` | $^\circ/\text{s}$ | Axial spin / roll rate around rocket Z-axis |

---

## 🛠️ Troubleshooting & Calibration Notes

* **False Launch Detections or Missed Launches:** Adjust `UMBRAL_ACELERACION` at the top of `src/DataAnalizer/filterData.py` (increase to `5.0–6.0` to ignore pre-launch handling; decrease to `2.0–2.5` for low-thrust test launches).
* **Custom Sensor Mounting:** If the MPU6050 is remounted in a different physical orientation inside the nose cone, recalculate the $3 \times 3$ rotation matrix `R` in `IMU_lectures.ino` so that static upright gravity aligns strictly with the Z-axis.