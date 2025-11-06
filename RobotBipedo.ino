#include <Servo.h>
#include <Wire.h>

// --- MPU6050 ---
const int MPU = 0x68;
float AccX, AccY, AccZ;
float accAngleX, accAngleY;
float angleX = 0, angleY = 0;
float elapsedTime, currentTime, previousTime;

// --- Servos ---
Servo caderaIzq, rodillaIzq, pieIzq;
Servo caderaDer, rodillaDer, pieDer;

// --- Pines ---
#define PIN_CADERA_IZQ 5
#define PIN_RODILLA_IZQ 6
#define PIN_PIE_IZQ 7
#define PIN_PIE_DER 8
#define PIN_RODILLA_DER 9
#define PIN_CADERA_DER 10

// --- Posiciones base ---
int caderaIzqBase = 90;
int rodillaIzqBase = 110;
int pieIzqBase = 40;
int caderaDerBase = 100;
int rodillaDerBase = 90;
int pieDerBase = 125;

// --- Control PID simple (solo P) ---
const float KP = 0.8;
const float limiteAngulo = 15.0;

// --- Variables de compensación ---
float offsetX = 0, offsetY = 0;
int compCadera = 0, compRodilla = 0;

bool robotEstable = true;
unsigned long ultimoMovimiento = 0;
const int tiempoEspera = 100;

void setup() {
  Serial.begin(115200);
  Wire.begin();

  // Activar MPU6050
  Wire.beginTransmission(MPU);
  Wire.write(0x6B);
  Wire.write(0);
  Wire.endTransmission(true);

  delay(100);
  calibrarMPU();

  // Adjuntar servos
  caderaIzq.attach(PIN_CADERA_IZQ);
  rodillaIzq.attach(PIN_RODILLA_IZQ);
  pieIzq.attach(PIN_PIE_IZQ);
  caderaDer.attach(PIN_CADERA_DER);
  rodillaDer.attach(PIN_RODILLA_DER);
  pieDer.attach(PIN_PIE_DER);

  posicionReposo();
  delay(2000);

  Serial.println("Robot listo y estabilizado.");
  previousTime = millis();
}

void loop() {
  leerMPU();
  verificarEstabilidad();

  if (robotEstable && millis() - ultimoMovimiento > tiempoEspera) {
    cicloMarchaEstabilizado();
    ultimoMovimiento = millis();
  } else if (!robotEstable) {
    corregirEstabilidad();
  }

  delay(10);
}

// --- LECTURA MPU6050 ---
void leerMPU() {
  Wire.beginTransmission(MPU);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU, 6, true);

  AccX = (Wire.read() << 8 | Wire.read()) / 4096.0;
  AccY = (Wire.read() << 8 | Wire.read()) / 4096.0;
  AccZ = (Wire.read() << 8 | Wire.read()) / 4096.0;

  accAngleX = (atan(AccY / sqrt(AccX * AccX + AccZ * AccZ)) * 180 / PI) - offsetX;
  accAngleY = (atan(-AccX / sqrt(AccY * AccY + AccZ * AccZ)) * 180 / PI) - offsetY;

  // Filtro complementario
  currentTime = millis();
  elapsedTime = (currentTime - previousTime) / 1000.0;
  previousTime = currentTime;

  angleX = 0.94 * angleX + 0.06 * accAngleX;
  angleY = 0.94 * angleY + 0.06 * accAngleY;
}

// --- CALIBRACIÓN ---
void calibrarMPU() {
  float sumX = 0, sumY = 0;
  for (int i = 0; i < 200; i++) {
    Wire.beginTransmission(MPU);
    Wire.write(0x3B);
    Wire.endTransmission(false);
    Wire.requestFrom(MPU, 6, true);

    AccX = (Wire.read() << 8 | Wire.read()) / 4096.0;
    AccY = (Wire.read() << 8 | Wire.read()) / 4096.0;
    AccZ = (Wire.read() << 8 | Wire.read()) / 4096.0;

    sumX += atan(AccY / sqrt(AccX * AccX + AccZ * AccZ)) * 180 / PI;
    sumY += atan(-AccX / sqrt(AccY * AccY + AccZ * AccZ)) * 180 / PI;
    delay(3);
  }
  offsetX = sumX / 200;
  offsetY = sumY / 200;

  Serial.print("Calibrado -> Offset X: ");
  Serial.print(offsetX);
  Serial.print(" | Y: ");
  Serial.println(offsetY);
}

// --- ESTABILIDAD ---
void verificarEstabilidad() {
  if (abs(angleX) > limiteAngulo || abs(angleY) > limiteAngulo) {
    robotEstable = false;
    Serial.println("⚠️ Inestable");
  } else robotEstable = true;
}

void corregirEstabilidad() {
  compCadera = constrain(angleY * KP, -15, 15);
  compRodilla = constrain(angleX * KP * 0.5, -10, 10);

  caderaIzq.write(caderaIzqBase + compCadera);
  caderaDer.write(caderaDerBase - compCadera);
  rodillaIzq.write(rodillaIzqBase - compRodilla);
  rodillaDer.write(rodillaDerBase + compRodilla);
}

// --- MARCHA CON ESTABILIZACIÓN ACTIVA ---
void cicloMarchaEstabilizado() {
  // Ajustes dinámicos basados en inclinación
  int ajustePaso = map(abs(angleY), 0, 10, 16, 10);  // paso más largo si está estable
  int velocidadPaso = map(abs(angleY), 0, 10, 6, 10); // velocidad adaptativa

  // === PASO IZQUIERDO ===
  moverSuave(pieIzq, pieIzqBase, pieIzqBase + 14, velocidadPaso);   // levanta el pie
  moverSuave(caderaIzq, caderaIzqBase, caderaIzqBase + ajustePaso, velocidadPaso);  // mueve la pierna hacia adelante
  moverSuave(rodillaIzq, rodillaIzqBase, rodillaIzqBase - 10, velocidadPaso);       // flexiona la rodilla

  // La pierna derecha compensa
  moverSuave(caderaDer, caderaDerBase, caderaDerBase - 5, velocidadPaso + 2);
  moverSuave(rodillaDer, rodillaDerBase, rodillaDerBase + 5, velocidadPaso + 2);
  moverSuave(pieIzq, pieIzqBase + 14, pieIzqBase, velocidadPaso);  // baja el pie
  delay(150);

  // === PASO DERECHO ===
  moverSuave(pieDer, pieDerBase, pieDerBase + 14, velocidadPaso);   // levanta el pie
  moverSuave(caderaDer, caderaDerBase, caderaDerBase + ajustePaso, velocidadPaso);  // mueve hacia adelante
  moverSuave(rodillaDer, rodillaDerBase, rodillaDerBase + 10, velocidadPaso);       // flexiona la rodilla

  // La pierna izquierda compensa
  moverSuave(caderaIzq, caderaIzqBase, caderaIzqBase - 5, velocidadPaso + 2);
  moverSuave(rodillaIzq, rodillaIzqBase, rodillaIzqBase - 5, velocidadPaso + 2);
  moverSuave(pieDer, pieDerBase + 14, pieDerBase, velocidadPaso);  // baja el pie
  delay(150);

  // === Reposo con balance suave ===
  caderaIzq.write(caderaIzqBase);
  caderaDer.write(caderaDerBase);
  rodillaIzq.write(rodillaIzqBase);
  rodillaDer.write(rodillaDerBase);
  delay(100);
}


// --- FUNCIONES AUXILIARES ---
void posicionReposo() {
  caderaIzq.write(caderaIzqBase);
  rodillaIzq.write(rodillaIzqBase);
  pieIzq.write(pieIzqBase);
  caderaDer.write(caderaDerBase);
  rodillaDer.write(rodillaDerBase);
  pieDer.write(pieDerBase);
}

void moverSuave(Servo &servo, int inicio, int fin, int velocidad) {
  int paso = (inicio < fin) ? 1 : -1;
  for (int pos = inicio; pos != fin; pos += paso) {
    servo.write(pos);
    delay(velocidad);

    leerMPU();
    corregirEstabilidad();
  }
  servo.write(fin);
}
