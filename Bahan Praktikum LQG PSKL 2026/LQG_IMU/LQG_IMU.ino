/* ============================================================
   PROGRAM 6: LQG DISKRIT (KALMAN FILTER + LQR) TWBR
              HANYA SENSOR MPU6050 (TANPA MOTOR)
   State  : X = [theta_p; theta_p_dot]   (derajat, derajat/s)
   Output : Y = [theta_p (accelerometer); theta_p_dot (gyro)]
   Model  : subsistem theta, baris & kolom ke-3 dan ke-4
            dari matriks F dan G diskrit (PROGRAM 5 MATLAB)
   Kalman : xh(k) = Fc*xh(k-1) + Gc*u(k-1) + K*y(k)
   LQR    : u(k)  = -k*xh(k)

   By: Himawan W; Ghozy R; M.Akhmal H.
   Praktikum Sistem Kontrol Lanjut Gasal 2026
   Laboratorium Instrumentasi dan Kontrol
   Departemen Teknik Elektro dan Informatika
   Sekolah Vokasi Universitas Gadjah Mada
   ============================================================ */

#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

// ================= UBAH DI BAGIAN INI UNTUK IMPLEMENTASI =================
const float fs = 100;
const float Ts = 1 / fs;

// Model diskrit F dan G ambil baris state theta dan theta_dot saja dari MATLAB
// Karena program ini hanya memodelkan kendali LQR dengan input sensor MPU6050 saja
float F[2][2] = {{1.0092, 0.0100}, {1.8443, 1.0092}};
float G[2]    = {-0.0028, -0.5517};

// Tuning Gain Kalman (ordo 2x2); ambil bagian yang sebaris dengan state theta dan theta_dot saja
// Variasikan nilai Qn dan Rn di Matlab
float K[2][2] = {{0.1646, 0.1354}, {0.1354, 0.6204}};

// Tuning Gain LQR diskrit (ordo 2x1); ambil bagian yang sebaris
// Variasikan nilai bobot matriks Q dan R di Matlab
float k[2]    = {-9.8416, -1.6026};

const float U_MAX = 0.5;              // batas torsi (N.m)

float Fc[2][2];        // Fc = (I - K)*F
float Gc[2];           // Gc = (I - K)*G      (versi derajat)
float kd[2];           // gain LQR             (versi derajat)

// state estimasi (derajat dan derajat/s)
float xh1k, xh2k, xh1k_1, xh2k_1;   // theta, theta_dot

// dari sensor
float angX, angY, angZ, acc1, acc2, acc3;
float s1x, s2x;                      // s1x = theta (deg), s2x = theta_dot (deg/s)
float gyroOffsetX = 0, gyroOffsetY = 0;

// kontrol
float u = 0;           // torsi hasil LQR (hanya dihitung & ditampilkan di serial)
float u_motor = 0;     // torsi yang benar-benar masuk ke roda (tanpa motor = 0)
unsigned long tPrev;

Adafruit_MPU6050 mpu;

void initIMU();
void update_control();

void setup() {
  Serial.begin(115200);
  Wire.begin();

  if (!mpu.begin()) {
    while (1) delay(10);
  }
  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_44_HZ);

  initIMU();
  tPrev = micros();
}

void loop() {
  // jalankan tepat setiap Ts
  if (micros() - tPrev < Ts * 1e6) return;
  tPrev = micros();

  // ---- BACA SENSOR IMU (konversi sudut sama dengan program Jans) ----
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  acc1 = sqrt(a.acceleration.z * a.acceleration.z + a.acceleration.x * a.acceleration.x);
  acc2 = sqrt(a.acceleration.z * a.acceleration.z + a.acceleration.y * a.acceleration.y);
  acc3 = sqrt(a.acceleration.x * a.acceleration.x + a.acceleration.y * a.acceleration.y);
  angX = 57.29 * atan2(a.acceleration.y, acc1); // PITCH derajat
  angY = 57.29 * atan2(a.acceleration.x, acc2); // ROLL derajat
  angZ = 57.29 * atan2(a.acceleration.z, acc3); // YAW terhadap 90 derajat

  // ---- SESUAIKAN SUMBU ----
  // Jika sumbu keseimbangan = angX (default pitch MPU6050):
  s1x = angX;                                  // theta (deg)
  s2x = 57.29 * (g.gyro.x - gyroOffsetX);      // theta_dot (deg/s)

  // Jika sumbu keseimbangan = angY (default roll MPU6050), UNCOMMENT 2 baris di bawah dan COMMENT 2 baris di atas:
  // s1x = angY;                               // theta (deg)
  // s2x = -57.29 * (g.gyro.y - gyroOffsetY);  // minus: arah angY berlawanan dengan gyro Y

  // dishuffle state
  xh1k_1 = xh1k;
  xh2k_1 = xh2k;

  // ESTIMASI KALMAN: xh(k) = Fc*xh(k-1) + Gc*u_motor + K*y(k)
  xh1k = Fc[0][0] * xh1k_1 + Fc[0][1] * xh2k_1 + Gc[0] * u_motor + K[0][0] * s1x + K[0][1] * s2x;
  xh2k = Fc[1][0] * xh1k_1 + Fc[1][1] * xh2k_1 + Gc[1] * u_motor + K[1][0] * s1x + K[1][1] * s2x;

  update_control();

  // ---- TAMPILKAN (Serial Monitor & Serial Plotter) ----
  Serial.print("theta_acc:");     Serial.print(s1x);   Serial.print(',');  // theta dari accelerometer
  Serial.print("theta_kalman:");  Serial.print(xh1k);  Serial.print(',');  // state 1: theta estimasi
  Serial.print("theta_dot:");     Serial.print(xh2k);  Serial.print(',');  // state 2: theta_dot estimasi
  Serial.print("u (feedback kendali):");            Serial.println(u);     // sinyal feedback control (Nm)
}

void initIMU() {
  xh1k = 0.0;  xh2k = 0.0;
  xh1k_1 = 0.0; xh2k_1 = 0.0;

  // kalibrasi offset gyro X dan Y (sensor harus diam), satuan rad/s
  for (int i = 0; i < 500; i++) {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);
    gyroOffsetX += g.gyro.x;
    gyroOffsetY += g.gyro.y;
    delay(2);
  }
  gyroOffsetX /= 500;
  gyroOffsetY /= 500;

  // ---- KONVERSI MODEL & GAIN KE SATUAN DERAJAT ----
  // F dan K tidak berubah (state & sensor sama-sama dikali 57.29)
  // G : rad per N.m  -> derajat per N.m  (dikali 57.29)
  // k : N.m per rad  -> N.m per derajat  (dibagi 57.29)
  float Gd[2];
  Gd[0] = G[0] * 57.29;
  Gd[1] = G[1] * 57.29;
  kd[0] = k[0] / 57.29;
  kd[1] = k[1] / 57.29;

  // Fc = (I - K)*F  dan  Gc = (I - K)*Gd   (H = matriks identitas)
  float IK[2][2] = {{1 - K[0][0], -K[0][1]}, {-K[1][0], 1 - K[1][1]}};
  for (int i = 0; i < 2; i++) {
    Gc[i] = IK[i][0] * Gd[0] + IK[i][1] * Gd[1];
    for (int j = 0; j < 2; j++) {
      Fc[i][j] = IK[i][0] * F[0][j] + IK[i][1] * F[1][j];
    }
  }
}

void update_control() {
  // LQR: u = -k*x (state dalam derajat), set point theta = 0 dan theta_dot = 0
  u = -(kd[0] * xh1k + kd[1] * xh2k);
  u = constrain(u, -U_MAX, U_MAX);
}