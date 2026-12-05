/*
  mount3d.ino - Referenz-Firmware fuer die Zwei-Motor-Lidar-Halterung (Schwenken + Kippen)

  *** UNGETESTETE VORLAGE ***  Kompiliert fuer Arduino Uno/Nano gedacht, aber noch nie auf echter
  Hardware gelaufen. Vor dem ersten Einsatz: Pulsbreiten/Grenzen unten an die eigenen Servos anpassen,
  Halterung ohne Lidar testen, Servos mit EIGENEM 5-6-V-Netzteil versorgen (nicht ueber den USB-5-V-Pin!),
  Masse von Netzteil und Arduino verbinden.

  Hardware (Entscheidung: Hobby-Servos, am einfachsten):
    Gelenk 1 (aussen, Achse z = Schwenken/pan):  Servo an Pin 9
    Gelenk 2 (innen,  Achse x = Kippen/tilt):    Servo an Pin 10
    Nur ein Kippservo (Sweep roll180 reicht fuer die ganze Kugel): J_MIN[0] = J_MAX[0] = 0 setzen.
  Hobby-Servos melden ihre Stellung nicht zurueck. Die Firmware faehrt deshalb selbst eine Bahn mit
  Geschwindigkeits-/Beschleunigungsgrenze (VMAX/AMAX deutlich UNTER der Servo-Geschwindigkeit), schreibt
  sie an die Servos und meldet die befohlene Stellung. Der Servo laeuft ihr mit etwa LAG_MS hinterher;
  der Host verschiebt die Zeitstempel um diesen Wert (aus der V-Zeile, ueberschreibbar mit --motor-lag).
  Schrittmotoren (AccelStepper + TMC2209, Endschalter fuer die Nullstellung) waeren genauer und koennen
  mit Schleifring endlos drehen (S SPIN) - dann update()/servoWrite() ersetzen, Protokoll bleibt gleich.

  Protokoll: siehe Kopf von fleet/motors.py (115200 Baud, ASCII-Zeilen, optionale Pruefsumme "*HH").
    V?  P?  R <hz>  M <j1> <j2>  S TILT <pan> <tmin> <tmax> <period>
    S RASTER <pmin> <pmax> <tmin> <tmax> <tperiod> <pperiod>  S SPIN <pan> <period>  X  H
  Antworten: OK <b> / ERR <b> <text>; Positionsstrom P <t_ms> <j1> <j2> <I|M|S>; Meldungen "# ...".
*/
#include <Servo.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

// ---------------- Konfiguration ----------------
const uint8_t PIN_SERVO[2] = {9, 10};
// Pulsbreite (us) bei Gelenkwinkel 0 und us je Grad (negativ = Drehrichtung umkehren).
// Typischer 180-Grad-Servo: 500..2500 us = 0..180 Grad (manche nur 1000..2000 us = ~90 Grad!).
const float US0[2]        = {1500.0, 500.0};               // pan: Mitte = 0; tilt: Servo-Ende = 0 = waagrecht
const float US_PER_DEG[2] = {2000.0 / 180.0, 2000.0 / 180.0};
const float J_MIN[2] = {-90.0, 0.0};                       // Grad, mechanische Grenzen der Gelenke
const float J_MAX[2] = { 90.0, 180.0};
const float VMAX[2]  = {180.0, 180.0};                     // Grad/s  (MG996R schafft ~ 400 Grad/s)
const float AMAX[2]  = {720.0, 720.0};                     // Grad/s^2
const uint16_t LAG_MS = 40;                                // geschaetzter Nachlauf Servo hinter Befehl
const unsigned long BAUD = 115200;
const float KP = 20.0;                                     // 1/s, wie fleet/motors.py
const unsigned long TICK_US = 2000;                        // Regeltakt 500 Hz
const uint8_t PROTO = 1;

// ---------------- Zustand ----------------
Servo servo[2];
float pos[2] = {0, 0}, vel[2] = {0, 0}, target[2] = {0, 0};
unsigned long posMs = 0;                 // millis() der zuletzt berechneten Stellung
enum Mode { HOLD, SWEEP };
Mode mode = HOLD;
enum SweepType { SW_TILT, SW_RASTER, SW_SPIN };
SweepType swType = SW_TILT;
float sp[6];                             // Sweep-Parameter
float phT = 0, phP = 0, spinAngle = 0;   // Phasen 0..1 (Dreiecke) bzw. Winkel (spin)
unsigned long lastTick = 0, lastP = 0;
uint16_t rateHz = 0;
char buf[64];
uint8_t blen = 0;
bool overflow = false;

// ---------------- Ausgabe ----------------
void sendLine(const char *body) {
  uint8_t x = 0;
  for (const char *p = body; *p; p++) x ^= (uint8_t)*p;
  const char hex[] = "0123456789ABCDEF";
  Serial.print(body);
  Serial.print('*');
  Serial.print(hex[x >> 4]);
  Serial.print(hex[x & 15]);
  Serial.print('\n');
}

void appendFloat(char *dst, float v) {   // haengt " <v>" mit 2 Nachkommastellen an
  char tmp[16];
  dtostrf(v, 1, 2, tmp);
  strcat(dst, " ");
  strcat(dst, tmp);
}

char stateChar() {
  if (mode == SWEEP) return 'S';
  if (fabs(target[0] - pos[0]) > 0.05 || fabs(target[1] - pos[1]) > 0.05 || fabs(vel[0]) + fabs(vel[1]) > 0.5) return 'M';
  return 'I';
}

void sendP() {
  char line[64], tmp[12];
  ultoa(posMs, tmp, 10);
  strcpy(line, "P ");
  strcat(line, tmp);
  appendFloat(line, pos[0]);
  appendFloat(line, pos[1]);
  char st[3] = {' ', stateChar(), 0};
  strcat(line, st);
  sendLine(line);
}

void sendV() {
  char line[96], tmp[8];
  strcpy(line, "V mount3d ");
  itoa(PROTO, tmp, 10); strcat(line, tmp);
  strcat(line, " servo ");
  itoa(LAG_MS, tmp, 10); strcat(line, tmp);
  appendFloat(line, J_MIN[0]); appendFloat(line, J_MAX[0]);
  appendFloat(line, J_MIN[1]); appendFloat(line, J_MAX[1]);
  appendFloat(line, VMAX[0]); appendFloat(line, VMAX[1]);
  appendFloat(line, AMAX[0]); appendFloat(line, AMAX[1]);
  sendLine(line);
}

void sendOk(char c) { char l[5] = {'O', 'K', ' ', c, 0}; sendLine(l); }

void sendErr(char c, const char *text) {
  char l[48] = "ERR ";
  uint8_t n = strlen(l);
  l[n] = c; l[n + 1] = ' '; l[n + 2] = 0;
  strncat(l, text, sizeof(l) - strlen(l) - 1);
  sendLine(l);
}

// ---------------- Bewegung ----------------
float clampJ(uint8_t i, float v) {
  if (v < J_MIN[i] || v > J_MAX[i]) {
    Serial.print("# geklemmt\n");
    return v < J_MIN[i] ? J_MIN[i] : J_MAX[i];
  }
  return v;
}

float tri(float ph, float lo, float hi) {     // ph in [0,1): lo -> hi -> lo
  return lo + (hi - lo) * (ph < 0.5 ? 2.0 * ph : 2.0 - 2.0 * ph);
}

float triVel(float ph, float lo, float hi, float period) {
  float v = 2.0 * (hi - lo) / period;
  return ph < 0.5 ? v : -v;
}

void sweepTarget(float dt, float tgt[2], float vff[2]) {
  if (swType == SW_TILT) {                    // sp: pan tmin tmax period
    phT += dt / sp[3]; if (phT >= 1.0) phT -= 1.0;
    tgt[0] = sp[0]; vff[0] = 0;
    tgt[1] = tri(phT, sp[1], sp[2]); vff[1] = triVel(phT, sp[1], sp[2], sp[3]);
  } else if (swType == SW_RASTER) {           // sp: pmin pmax tmin tmax tperiod pperiod
    phT += dt / sp[4]; if (phT >= 1.0) phT -= 1.0;
    phP += dt / sp[5]; if (phP >= 1.0) phP -= 1.0;
    tgt[0] = tri(phP, sp[0], sp[1]); vff[0] = triVel(phP, sp[0], sp[1], sp[5]);
    tgt[1] = tri(phT, sp[2], sp[3]); vff[1] = triVel(phT, sp[2], sp[3], sp[4]);
  } else {                                    // SW_SPIN, sp: pan period (nur Schrittmotor)
    spinAngle += 360.0 * dt / sp[1];
    tgt[0] = sp[0]; vff[0] = 0;
    tgt[1] = spinAngle; vff[1] = 360.0 / sp[1];
  }
}

void sweepBounds(float lo[2], float hi[2]) {
  if (swType == SW_TILT) {
    lo[0] = hi[0] = sp[0];
    lo[1] = min(sp[1], sp[2]); hi[1] = max(sp[1], sp[2]);
  } else if (swType == SW_RASTER) {
    lo[0] = min(sp[0], sp[1]); hi[0] = max(sp[0], sp[1]);
    lo[1] = min(sp[2], sp[3]); hi[1] = max(sp[2], sp[3]);
  } else {
    lo[0] = hi[0] = sp[0];
    lo[1] = -1e30; hi[1] = 1e30;
  }
}

void axisStep(uint8_t i, float tgt, float vff, float dt) {   // = fleet.motors.axis_step
  float e = tgt - pos[i];
  float c = AMAX[i] / KP;                                    // Bremskurve wie fleet/motors.py
  float corr = sqrt(2.0 * AMAX[i] * fabs(e) + c * c) - c;
  float vdes = vff + (e >= 0 ? corr : -corr);
  vdes = constrain(vdes, -VMAX[i], VMAX[i]);
  float dv = constrain(vdes - vel[i], -AMAX[i] * dt, AMAX[i] * dt);
  vel[i] += dv;
  pos[i] += vel[i] * dt;
  if (pos[i] < J_MIN[i]) { pos[i] = J_MIN[i]; vel[i] = 0; }
  if (pos[i] > J_MAX[i]) { pos[i] = J_MAX[i]; vel[i] = 0; }
}

void servoWrite() {
  for (uint8_t i = 0; i < 2; i++) servo[i].writeMicroseconds((int)(US0[i] + US_PER_DEG[i] * pos[i] + 0.5));
}

void update(float dt) {
  float tgt[2], vff[2] = {0, 0};
  if (mode == SWEEP) {
    sweepTarget(dt, tgt, vff);
    tgt[0] = constrain(tgt[0], J_MIN[0], J_MAX[0]);
    tgt[1] = constrain(tgt[1], J_MIN[1], J_MAX[1]);
    target[0] = tgt[0]; target[1] = tgt[1];
  } else {
    tgt[0] = target[0]; tgt[1] = target[1];
  }
  axisStep(0, tgt[0], vff[0], dt);
  axisStep(1, tgt[1], vff[1], dt);
  if (mode == SWEEP) {                          // Musterbereich als Anschlag (wie SimMotors): kein
    float lo[2], hi[2];                         // Ueberschwingen an den Umkehrpunkten
    sweepBounds(lo, hi);
    for (uint8_t i = 0; i < 2; i++) {
      if (pos[i] < lo[i]) { pos[i] = lo[i]; vel[i] = 0; }
      if (pos[i] > hi[i]) { pos[i] = hi[i]; vel[i] = 0; }
    }
  }
  posMs = millis();
  servoWrite();
}

// ---------------- Befehle ----------------
bool numbers(uint8_t n, float *out) {   // n Zahlen aus strtok lesen
  for (uint8_t i = 0; i < n; i++) {
    char *s = strtok(NULL, " \t");
    if (!s) return false;
    char *end;
    out[i] = strtod(s, &end);
    if (end == s || *end) return false;
  }
  return strtok(NULL, " \t") == NULL;
}

int hexval(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

void handleLine(char *line) {
  char *star = strrchr(line, '*');
  if (star) {                                   // Pruefsumme pruefen, falls vorhanden
    int h = hexval(star[1]), l = hexval(star[2]);
    uint8_t x = 0;
    for (char *p = line; p < star; p++) x ^= (uint8_t)*p;
    if (h < 0 || l < 0 || star[3] != 0 || x != (uint8_t)(h * 16 + l)) { sendErr('?', "pruefsumme"); return; }
    *star = 0;
  }
  char *cmd = strtok(line, " \t");
  if (!cmd) return;
  float v[6];
  if (!strcmp(cmd, "V?")) { sendV(); return; }
  if (!strcmp(cmd, "P?")) { sendP(); return; }
  switch (cmd[0]) {
    case 'R':
      if (!numbers(1, v) || v[0] < 0 || v[0] > 200) { sendErr('R', "0..200"); return; }
      rateHz = (uint16_t)v[0];
      lastP = millis();
      sendOk('R');
      return;
    case 'M':
      if (!numbers(2, v)) { sendErr('M', "M_j1_j2"); return; }
      target[0] = clampJ(0, v[0]); target[1] = clampJ(1, v[1]);
      mode = HOLD;
      sendOk('M');
      return;
    case 'S': {
      char *sub = strtok(NULL, " \t");
      if (sub && !strcmp(sub, "TILT")) {
        if (!numbers(4, v) || v[3] < 0.2) { sendErr('S', "TILT_pan_tmin_tmax_period"); return; }
        swType = SW_TILT;
        sp[0] = clampJ(0, v[0]); sp[1] = clampJ(1, v[1]); sp[2] = clampJ(1, v[2]); sp[3] = v[3];
      } else if (sub && !strcmp(sub, "RASTER")) {
        if (!numbers(6, v) || v[4] < 0.2 || v[5] < 0.2) { sendErr('S', "RASTER_pmin_pmax_tmin_tmax_tp_pp"); return; }
        swType = SW_RASTER;
        sp[0] = clampJ(0, v[0]); sp[1] = clampJ(0, v[1]); sp[2] = clampJ(1, v[2]); sp[3] = clampJ(1, v[3]);
        sp[4] = v[4]; sp[5] = v[5];
      } else if (sub && !strcmp(sub, "SPIN")) {
        sendErr('S', "spin_nur_mit_schrittmotor");   // Servos koennen nicht endlos drehen
        return;
      } else {
        sendErr('S', "TILT|RASTER|SPIN");
        return;
      }
      phT = phP = 0;
      mode = SWEEP;
      sendOk('S');
      return;
    }
    case 'X':
      target[0] = pos[0]; target[1] = pos[1];
      vel[0] = vel[1] = 0;
      mode = HOLD;
      sendOk('X');
      return;
    case 'H':
      target[0] = clampJ(0, 0); target[1] = clampJ(1, 0);
      mode = HOLD;
      sendOk('H');
      return;
  }
  sendErr('?', "unbekannt");
}

void readSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      buf[blen] = 0;
      if (overflow) sendErr('?', "zu_lang");
      else if (blen) handleLine(buf);
      blen = 0;
      overflow = false;
    } else if (blen < sizeof(buf) - 1) {
      buf[blen++] = c;
    } else {
      overflow = true;
    }
  }
}

// ---------------- Arduino ----------------
void setup() {
  pos[0] = constrain(0, J_MIN[0], J_MAX[0]);
  pos[1] = constrain(0, J_MIN[1], J_MAX[1]);
  target[0] = pos[0]; target[1] = pos[1];
  for (uint8_t i = 0; i < 2; i++) {
    servo[i].writeMicroseconds((int)(US0[i] + US_PER_DEG[i] * pos[i]));   // Startpuls vor attach
    servo[i].attach(PIN_SERVO[i]);
  }
  Serial.begin(BAUD);
  posMs = millis();
  lastTick = micros();
  Serial.print("# mount3d bereit (UNGETESTETE VORLAGE)\n");
  sendV();
}

void loop() {
  readSerial();
  unsigned long now = micros();
  if (now - lastTick >= TICK_US) {
    float dt = (now - lastTick) * 1e-6;
    lastTick = now;
    if (dt > 0.05) dt = 0.05;
    update(dt);
  }
  if (rateHz) {
    unsigned long interval = 1000UL / rateHz, ms = millis();
    if (ms - lastP >= interval) {
      lastP += interval;
      if (ms - lastP > 5 * interval) lastP = ms;   // nach Stau nicht nachholen
      sendP();
    }
  }
}
