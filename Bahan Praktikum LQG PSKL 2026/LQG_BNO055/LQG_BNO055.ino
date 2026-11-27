
/* ============================================================
   PROGRAM 6: LQG DISKRIT (KALMAN FILTER + LQR) TWBR
              BNO055 ACCGYRO MODE (TANPA MOTOR)

   State  : X = [theta_p; theta_p_dot]
            (derajat, derajat/s)

   Output : Y = [theta_p (accelerometer);
                 theta_p_dot (gyroscope)]

   Sensor : BNO055 - OPERATION_MODE_ACCGYRO
            Internal sensor fusion disabled

   Model  : Subsistem theta dari PROGRAM 5 MATLAB

   Kalman : xh(k) = Fc*xh(k-1) + Gc*u(k-1) + K*y(k)
   LQR    : u(k)  = -k*xh(k)

   ============================================================ */

#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <utility/imumaths.h>

// ================= PARAMETER IMPLEMENTASI =================

const float fs = 100.0;
const float Ts = 1.0 / fs;

// Model diskrit F dan G dari PROGRAM 5
float F[2][2] = {
  {1.0119, 0.0100},
  {2.3947, 1.0119}
};

float G[2] = {
  -0.0697,
  -13.960
};

// Gain Kalman dari PROGRAM 5
float K[2][2] = {
  {0.1514, 0.1316},
  {0.1316, 0.6764}
};

// Gain LQR dari PROGRAM 5
float k[2] = {
  -0.5521,
  -0.0837
};

const float U_MAX = 0.5;  // batas torsi (N.m)

// Matriks hasil perhitungan
float Fc[2][2];
float Gc[2];
float kd[2];

// ================= STATE ESTIMASI =================

float xh1k = 0.0;
float xh2k = 0.0;

float xh1k_1 = 0.0;
float xh2k_1 = 0.0;

// ================= DATA SENSOR =================

float angX, angY, angZ;
float acc1, acc2, acc3;

float s1x, s2x;

// ================= KALIBRASI GYRO =================

float gyroOffsetX = 0.0;
float gyroOffsetY = 0.0;

// ================= KONTROL =================

float u = 0.0;
float u_motor = 0.0;

unsigned long tPrev;

// ================= BNO055 =================

// Alamat 0x28 (ADR ke GND)
// Jika ADR ke 3.3V, gunakan 0x29
Adafruit_BNO055 bno = Adafruit_BNO055(55, 0x28, &Wire);

// ================= FUNCTION =================

void initIMU();
void update_control();

void setup() {

  Serial.begin(115200);
  Wire.begin();

  // Inisialisasi BNO055 tanpa sensor fusion internal
  if (!bno.begin(OPERATION_MODE_ACCGYRO)) {
    Serial.println("Failed to initialize BNO055!");
    while (1) {
      delay(10);
    }
  }

  Serial.println("BNO055 ACCGYRO Initialized!");

  bno.setExtCrystalUse(true);

  initIMU();

  tPrev = micros();
}

void loop() {

  // Sampling 100 Hz
  if (micros() - tPrev < Ts * 1e6) return;

  tPrev += (unsigned long)(Ts * 1e6);

  // ================= BACA SENSOR BNO055 =================

  imu::Vector<3> a =
    bno.getVector(Adafruit_BNO055::VECTOR_ACCELEROMETER);

  imu::Vector<3> g =
    bno.getVector(Adafruit_BNO055::VECTOR_GYROSCOPE);

  // Perhitungan sudut dari accelerometer
  acc1 = sqrt(a.z() * a.z() + a.x() * a.x());
  acc2 = sqrt(a.z() * a.z() + a.y() * a.y());
  acc3 = sqrt(a.x() * a.x() + a.y() * a.y());

  angX = 57.29 * atan2(a.y(), acc1);
  angY = 57.29 * atan2(a.x(), acc2);
  angZ = 57.29 * atan2(a.z(), acc3);

  // ================= PENYESUAIAN SUMBU =================

  // Sumbu keseimbangan = angX (PITCH)
  s1x = angX + 4.0;
  s2x = 57.29 * (g.x() - gyroOffsetX);

  // Jika menggunakan angY (ROLL), gunakan:
  // s1x = angY;
  // s2x = -57.29 * (g.y() - gyroOffsetY);

  // ================= KALMAN FILTER =================

  xh1k_1 = xh1k;
  xh2k_1 = xh2k;

  xh1k =
    Fc[0][0] * xh1k_1 +
    Fc[0][1] * xh2k_1 +
    Gc[0] * u_motor +
    K[0][0] * s1x +
    K[0][1] * s2x;

  xh2k =
    Fc[1][0] * xh1k_1 +
    Fc[1][1] * xh2k_1 +
    Gc[1] * u_motor +
    K[1][0] * s1x +
    K[1][1] * s2x;

  // ================= LQR =================

  update_control();

  // ================= SERIAL MONITOR =================

  Serial.print("theta_acc:");
  Serial.print(s1x);

  Serial.print(",theta_kalman:");
  Serial.print(xh1k);

  Serial.print(",theta_dot:");
  Serial.print(xh2k);

  Serial.print(",u:");
  Serial.println(u);
}

// ============================================================
// INITIALISASI IMU DAN PERHITUNGAN MATRIKS
// ============================================================

void initIMU() {

  xh1k = 0.0;
  xh2k = 0.0;

  xh1k_1 = 0.0;
  xh2k_1 = 0.0;

  // Kalibrasi offset gyro (sensor harus diam)
  // Satuan pembacaan BNO055: rad/s

  gyroOffsetX = 0.0;
  gyroOffsetY = 0.0;

  for (int i = 0; i < 500; i++) {

    imu::Vector<3> g =
      bno.getVector(Adafruit_BNO055::VECTOR_GYROSCOPE);

    gyroOffsetX += g.x();
    gyroOffsetY += g.y();

    delay(2);
  }

  gyroOffsetX /= 500.0;
  gyroOffsetY /= 500.0;

  // ================= KONVERSI SATUAN =================

  float Gd[2];

  Gd[0] = G[0] * 57.29;
  Gd[1] = G[1] * 57.29;

  kd[0] = k[0] / 57.29;
  kd[1] = k[1] / 57.29;

  // ================= Fc = (I-K)*F =================

  float IK[2][2] = {
    {1.0 - K[0][0], -K[0][1]},
    {-K[1][0], 1.0 - K[1][1]}
  };

  for (int i = 0; i < 2; i++) {

    Gc[i] =
      IK[i][0] * Gd[0] +
      IK[i][1] * Gd[1];

    for (int j = 0; j < 2; j++) {

      Fc[i][j] =
        IK[i][0] * F[0][j] +
        IK[i][1] * F[1][j];
    }
  }
}

// ============================================================
// LQR CONTROL
// ============================================================

void update_control() {

  u = -(kd[0] * xh1k + kd[1] * xh2k);

  u = constrain(u, -U_MAX, U_MAX);
}
