#include <Wire.h>
#include <LittleFS.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

Adafruit_MPU6050 mpu;

bool grabando = true;
String bufferDatos = "";
int contadorMuestras = 0;
unsigned long ultimoTiempo = 0;

const int INTERVALO_MS = 20;   // 50 Hz (dt = 0.02 segundos)
const float DT = 0.02;
const int TAMANO_BLOQUE = 50;  // Guarda cada 1 segundo

// --- CONSTANTES DE CALIBRACIÓN DE TU COHETE ---
const float GYRO_BIAS_X = -0.059;
const float GYRO_BIAS_Y =  0.010;
const float GYRO_BIAS_Z = -0.006;

const float ESCALA_ACCEL = 0.9436; 
// Matriz con Z positivo hacia arriba (+9.81 en reposo antes de restar gravedad)
const float R[3][3] = {
  { 0.3968, -0.9179,  0.0000 },
  { 0.3335,  0.1442,  0.9317 },
  { 0.8559,  0.3700, -0.3628 }
};

// Variables de orientación (ángulos en radianes)
float roll = 0.0;
float pitch = 0.0;

void setup() {
  Serial.begin(115200);
  delay(2000);

  Wire.begin(8, 9);

  if (!mpu.begin()) {
    Serial.println("ERROR: No se detecta el IMU. Revisa SDA(8) y SCL(9).");
    while (1) delay(10);
  }
  
  mpu.setAccelerometerRange(MPU6050_RANGE_16_G);
  mpu.setGyroRange(MPU6050_RANGE_2000_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

  if (!LittleFS.begin(true)) {
    Serial.println("ERROR: No se pudo montar LittleFS.");
    return;
  }

  mostrarMenu();
}

void loop() {
  if (Serial.available()) {
    char cmd = toupper(Serial.read());
    if (cmd == 'G') iniciarGrabacion();
    else if (cmd == 'P') detenerGrabacion();
    else if (cmd == 'L') leerDatos();
    else if (cmd == 'B') borrarDatos();
  }

  if (grabando && (millis() - ultimoTiempo >= INTERVALO_MS)) {
    ultimoTiempo = millis();

    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);

    // 1. Rotar aceleración al marco del cohete (aún incluye gravedad)
    float ax_c = (R[0][0]*a.acceleration.x + R[0][1]*a.acceleration.y + R[0][2]*a.acceleration.z) * ESCALA_ACCEL;
    float ay_c = (R[1][0]*a.acceleration.x + R[1][1]*a.acceleration.y + R[1][2]*a.acceleration.z) * ESCALA_ACCEL;
    float az_c = (R[2][0]*a.acceleration.x + R[2][1]*a.acceleration.y + R[2][2]*a.acceleration.z) * ESCALA_ACCEL;

    // 2. Rotar giroscopio al marco del cohete (en rad/s para integrar ángulos)
    float gx_raw = g.gyro.x - GYRO_BIAS_X;
    float gy_raw = g.gyro.y - GYRO_BIAS_Y;
    float gz_raw = g.gyro.z - GYRO_BIAS_Z;

    float gx_rad = R[0][0]*gx_raw + R[0][1]*gy_raw + R[0][2]*gz_raw;
    float gy_rad = R[1][0]*gx_raw + R[1][1]*gy_raw + R[1][2]*gz_raw;
    float gz_rad = R[2][0]*gx_raw + R[2][1]*gy_raw + R[2][2]*gz_raw;

    // 3. Actualizar inclinación del cohete (Filtro Complementario)
    roll  += gx_rad * DT;
    pitch += gy_rad * DT;

    // Solo corregimos con el acelerómetro cuando el cohete está casi quieto (aceleración cercana a 9.81)
    // Así el empuje del motor no engaña al cálculo de inclinación
    float mag_accel = sqrt(ax_c*ax_c + ay_c*ay_c + az_c*az_c);
    if (abs(mag_accel - 9.81) < 1.5) {
      float roll_acc  = atan2(ay_c, az_c);
      float pitch_acc = atan2(-ax_c, sqrt(ay_c*ay_c + az_c*az_c));
      roll  = 0.98 * roll  + 0.02 * roll_acc;
      pitch = 0.98 * pitch + 0.02 * pitch_acc;
    }

    // 4. Calcular vector de gravedad proyectado en los ejes inclinados del cohete
    float grav_x = -9.81 * sin(pitch);
    float grav_y =  9.81 * sin(roll) * cos(pitch);
    float grav_z =  9.81 * cos(roll) * cos(pitch);

    // 5. Restar gravedad -> ACELERACIÓN LINEAL NETA
    float ax_neta = ax_c - grav_x;
    float ay_neta = ay_c - grav_y;
    float az_neta = az_c - grav_z;

    // Guardar en CSV (aceleración neta en m/s² y giroscopio en grados/s)
    bufferDatos += String(ultimoTiempo) + "," +
                   String(ax_neta, 3) + "," +
                   String(ay_neta, 3) + "," +
                   String(az_neta, 3) + "," +
                   String(gx_rad * RAD_TO_DEG, 3) + "," +
                   String(gy_rad * RAD_TO_DEG, 3) + "," +
                   String(gz_rad * RAD_TO_DEG, 3) + "\n";
    
    contadorMuestras++;

    if (contadorMuestras >= TAMANO_BLOQUE) {
      volcarBufferAFlash();
    }
  }
}

void iniciarGrabacion() {
  // Reiniciamos ángulos asumiendo que el cohete está recto en la rampa al darle 'G'
  roll = 0.0;
  pitch = 0.0;

  if (!LittleFS.exists("/imu.csv")) {
    File f = LittleFS.open("/imu.csv", "w");
    f.println("tiempo_ms,ax_neta,ay_neta,az_neta,gx_dps,gy_dps,gz_dps");
    f.close();
  }
  bufferDatos = "";
  contadorMuestras = 0;
  grabando = true;
  Serial.println("\n>>> GRABANDO ACELERACION NETA (0 en reposo)... (Envia 'P' para parar)");
}

void detenerGrabacion() {
  if (grabando) {
    grabando = false;
    if (contadorMuestras > 0) volcarBufferAFlash();
    Serial.println("\n>>> GRABACION DETENIDA.");
    mostrarEspacio();
  }
}

void volcarBufferAFlash() {
  File archivo = LittleFS.open("/imu.csv", "a");
  if (archivo) {
    archivo.print(bufferDatos);
    archivo.close();
    Serial.print(".");
  }
  bufferDatos = "";
  contadorMuestras = 0;
}

void leerDatos() {
  grabando = false;
  if (!LittleFS.exists("/imu.csv")) {
    Serial.println("\nNo hay datos guardados todavia.");
    return;
  }
  Serial.println("\n================ INICIO CSV ================");
  File archivo = LittleFS.open("/imu.csv", "r");
  while (archivo.available()) {
    Serial.write(archivo.read());
  }
  archivo.close();
  Serial.println("================= FIN CSV ==================\n");
}

void borrarDatos() {
  grabando = false;
  if (LittleFS.remove("/imu.csv")) Serial.println("\n>>> Archivo borrado.");
  else Serial.println("\nNo habia archivo.");
  mostrarEspacio();
}

void mostrarEspacio() {
  Serial.printf("Memoria usada: %u KB de %u KB\n", LittleFS.usedBytes() / 1024, LittleFS.totalBytes() / 1024);
}

void mostrarMenu() {
  Serial.println("\n--- DATA LOGGER IMU NETO (ESP32-C3) ---");
  Serial.println("[G] Grabar (Pon el cohete recto antes de enviar G)");
  Serial.println("[P] Parar grabacion");
  Serial.println("[L] Leer datos guardados");
  Serial.println("[B] Borrar memoria");
  mostrarEspacio();
}