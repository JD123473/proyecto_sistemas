#include <AccelStepper.h>

// --- Pines ---
#define BTN_HAB    2    // habilitar (F2)
#define FC_X       3    // final de carrera X
#define FC_Z       4    // final de carrera Z
#define BTN_ESTOP  5    // paro (F1)
#define BTN_RUN    6    // ejecutar (R)
#define STEP_X     8
#define DIR_X      9
#define STEP_Z     10
#define DIR_Z      11

// Si un motor gira al reves, cambia false por true
const bool INVERTIR_X = false;
const bool INVERTIR_Z = false;

const float VEL_MAX = 600;                   // pasos/s (techo del motor)
const float ACEL = 1500;                      // pasos/s^2
const unsigned long WATCHDOG_MS = 500;      // sin ordenes = frenar

AccelStepper motorX(AccelStepper::DRIVER, STEP_X, DIR_X);
AccelStepper motorZ(AccelStepper::DRIVER, STEP_Z, DIR_Z);

struct Entrada { uint8_t pin; bool estable; bool crudo; unsigned long t; };
enum { I_HAB, I_FCX, I_FCZ, I_ESTOP, I_RUN, N_ENT };
Entrada ent[N_ENT] = {
  {BTN_HAB, false, false, 0},
  {FC_X,    false, false, 0},
  {FC_Z,    false, false, 0},
  {BTN_ESTOP, false, false, 0},
  {BTN_RUN, false, false, 0}
};

bool activo = false;                // false = ignorar objetivos T
unsigned long tUltimoCmd = 0;
unsigned long tEnvio = 0;
byte firmaPrev = 255;
char buf[24];
byte n = 0;

void leerEntradas() {               // antirrebote de 10 ms
  for (int i = 0; i < N_ENT; i++) {
    bool r = (digitalRead(ent[i].pin) == LOW);
    if (r != ent[i].crudo) { ent[i].crudo = r; ent[i].t = millis(); }
    if (millis() - ent[i].t >= 10) ent[i].estable = r;
  }
}

void frenar() {
  activo = false;
  motorX.stop();
  motorZ.stop();
}

// Ordenes desde Python:
//   T<x>,<z>  mover a la posicion absoluta (pasos)
//   S<x>,<z>  fijar la posicion actual sin mover (sincronizar) y activar
//   P         parar
void procesarLinea() {
  buf[n] = 0;
  char c = buf[0];
  if (c == 'P') { frenar(); tUltimoCmd = millis(); return; }
  if (c == 'T' || c == 'S') {
    char *coma = strchr(buf, ',');
    if (!coma) return;
    long x = atol(buf + 1);
    long z = atol(coma + 1);
    tUltimoCmd = millis();
    if (c == 'S') {
      motorX.setCurrentPosition(x);
      motorZ.setCurrentPosition(z);
      activo = true;
    } else if (activo) {
      motorX.moveTo(x);
      motorZ.moveTo(z);
    }
  }
}

void leerSerie() {                  // lectura sin bloqueo
  while (Serial.available() > 0) {
    char ch = Serial.read();
    if (ch == '\n') {
      if (n > 0) procesarLinea();
      n = 0;
    } else if (ch != '\r' && n < sizeof(buf) - 1) {
      buf[n++] = ch;
    }
  }
}

void enviarEstado() {
  byte firma = 0;
  for (int i = 0; i < N_ENT; i++) firma |= (ent[i].estable ? 1 : 0) << i;

  // al cambiar, y cada 100 ms
  if (firma != firmaPrev || millis() - tEnvio >= 100) {
    Serial.println(ent[I_HAB].estable   ? "H1" : "H0");
    Serial.println(ent[I_ESTOP].estable ? "E1" : "E0");
    Serial.println(ent[I_RUN].estable   ? "R1" : "R0");
    Serial.print("L");
    Serial.println((ent[I_FCX].estable ? 10 : 0) + (ent[I_FCZ].estable ? 1 : 0));
    firmaPrev = firma;
    tEnvio = millis();
  }
}

void setup() {
  for (int i = 0; i < N_ENT; i++) pinMode(ent[i].pin, INPUT_PULLUP);

  motorX.setPinsInverted(INVERTIR_X, false, false);
  motorZ.setPinsInverted(INVERTIR_Z, false, false);
  motorX.setMinPulseWidth(3);
  motorZ.setMinPulseWidth(3);
  motorX.setMaxSpeed(VEL_MAX);
  motorZ.setMaxSpeed(VEL_MAX);
  motorX.setAcceleration(ACEL);
  motorZ.setAcceleration(ACEL);

  Serial.begin(115200);
}

void loop() {
  leerSerie();
  leerEntradas();
  motorX.run();
  motorZ.run();
  enviarEstado();

  if (activo && millis() - tUltimoCmd > WATCHDOG_MS) frenar();
}
