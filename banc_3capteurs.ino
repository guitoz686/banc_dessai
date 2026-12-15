#include <Servo.h>
#include <HX711.h>   // Bibliotheque "HX711" de Bogdan Necula (bogde)
#include <EEPROM.h>

// ================= REGLAGES UTILISATEUR =================

// Broche reliee au fil signal de l'ESC
const int ESC_PIN = 9;

// Plage PWM de l'ESC (1000 = arret, 2000 = pleine puissance)
const int MIN_US = 1000;
const int MAX_US = 2000;

// Rampe : toutes les RAMP_INTERVAL_MS ms, on bouge de RAMP_STEP_US us
const unsigned long RAMP_INTERVAL_MS = 20;
const int RAMP_STEP_US = 10;

// ---- Capteurs de force (3 cellules de charge + 3 modules HX711) ----
//  Capteur 1 (index 0) : POUSSEE   -> DT 3, SCK 4
//  Capteur 2 (index 1) : COUPLE A  -> DT 5, SCK 6
//  Capteur 3 (index 2) : COUPLE B  -> DT 7, SCK 8
//  VCC -> 5V, GND -> GND pour les trois modules
const int NB_CELLS = 3;
const int CELL_THRUST   = 0;
const int CELL_TORQUE_A = 1;
const int CELL_TORQUE_B = 2;

const int HX_DOUT_PINS[NB_CELLS] = {3, 5, 7};
const int HX_SCK_PINS[NB_CELLS]  = {4, 6, 8};

// Facteur de calibration par defaut (unites brutes par gramme).
// Ecrase par les valeurs sauvegardees en EEPROM apres la commande "cal".
const float DEFAULT_CAL_FACTOR = 420.0f;

// Bras de levier du couple : distance (en metres) entre l'axe du moteur
// et le point d'appui sur les cellules de couple.
const float ARM_LENGTH_M = 0.100f;

// Mettre -1.0f si le couple sort negatif dans le bon sens de rotation.
const float TORQUE_SIGN = 1.0f;

// Pesanteur terrestre pour convertir grammes-force en Newtons
const float GRAVITY = 9.80665f;

// Intervalle d'affichage automatique (commande "stream on")
const unsigned long STREAM_INTERVAL_MS = 200;

// Filtrage de la mesure (0.0 a 1.0) : petit = tres lisse, grand = reactif
const float FILTER_ALPHA = 0.3f;

// =========================================================

struct CalData {
  uint16_t magic;
  float factor[NB_CELLS];
};

const uint16_t CAL_MAGIC = 0xF0D0;   // different de l'ancienne version (1 capteur)
const int EEPROM_ADDR = 0;

Servo esc;
HX711 scales[NB_CELLS];

bool armed = false;

int targetUs = MIN_US;
int currentUs = MIN_US;

unsigned long lastRampMs = 0;

String inputBuffer;

// ---- Etat des mesures ----
bool  scaleOk[NB_CELLS]    = {false, false, false};
float calFactor[NB_CELLS]  = {DEFAULT_CAL_FACTOR, DEFAULT_CAL_FACTOR, DEFAULT_CAL_FACTOR};
float filteredG[NB_CELLS]  = {0.0f, 0.0f, 0.0f};   // force filtree par cellule (g-force)
bool  forceInit[NB_CELLS]  = {false, false, false};

float maxThrustG = 0.0f;       // poussee max (g-force)
float maxTorqueNm = 0.0f;      // couple max (valeur absolue, N.m)

bool streaming = false;
unsigned long lastStreamMs = 0;

// ================= ESC =================

void setTargetUs(int us) {
  targetUs = constrain(us, MIN_US, MAX_US);
}

void setTargetPercent(float percent) {
  percent = constrain(percent, 0.0f, 100.0f);

  int us = (int)(MIN_US + (percent * (MAX_US - MIN_US) / 100.0f) + 0.5f);
  setTargetUs(us);
}

void writeCurrentUs() {
  esc.writeMicroseconds(currentUs);
}

void disarm() {
  armed = false;
  targetUs = MIN_US;
  currentUs = MIN_US;
  writeCurrentUs();
}

void armEsc() {
  disarm();

  Serial.println(F("Sending minimum throttle for arming..."));
  Serial.println(F("If your ESC requires min throttle at power-up, power the ESC now."));

  // Laisse le temps a l'ESC de voir le minimum.
  delay(3000);

  armed = true;
  writeCurrentUs();

  Serial.println(F("Armed."));
  Serial.println(F("Try: speed 0, speed 5, speed 10, stop, disarm"));
}

// ================= FORCE / COUPLE =================

float gramsToNewtons(float g) {
  return g * GRAVITY / 1000.0f;
}

bool torqueAvailable() {
  return scaleOk[CELL_TORQUE_A] && scaleOk[CELL_TORQUE_B];
}

// Couple (N.m) = force moyenne differentielle des 2 cellules x bras de levier.
// Montage attendu : les 2 cellules sont de part et d'autre du bras, donc
// quand le moteur tourne l'une est comprimee et l'autre est detendue.
// Si vos cellules sont montees pour etre toutes les deux poussees dans le meme sens,
// remplacez (A - B) par (A + B).
float computeTorqueNm() {
  if (!torqueAvailable()) {
    return 0.0f;
  }
  float diffG = (filteredG[CELL_TORQUE_A] - filteredG[CELL_TORQUE_B]) / 2.0f;
  return TORQUE_SIGN * gramsToNewtons(diffG) * ARM_LENGTH_M;
}

void saveCalibration() {
  CalData data;
  data.magic = CAL_MAGIC;
  for (int i = 0; i < NB_CELLS; i++) {
    data.factor[i] = calFactor[i];
  }
  EEPROM.put(EEPROM_ADDR, data);
}

void loadCalibration() {
  CalData data;
  EEPROM.get(EEPROM_ADDR, data);

  bool valid = (data.magic == CAL_MAGIC);
  for (int i = 0; i < NB_CELLS && valid; i++) {
    if (isnan(data.factor[i]) || data.factor[i] == 0.0f) {
      valid = false;
    }
  }

  if (valid) {
    for (int i = 0; i < NB_CELLS; i++) {
      calFactor[i] = data.factor[i];
    }
    Serial.println(F("Calibration chargee depuis l'EEPROM."));
  } else {
    for (int i = 0; i < NB_CELLS; i++) {
      calFactor[i] = DEFAULT_CAL_FACTOR;
    }
    Serial.println(F("Pas de calibration sauvegardee: facteurs par defaut (imprecis)."));
    Serial.println(F("Tapez: cal <n> <poids_en_g>   (n = 1 poussee, 2 couple A, 3 couple B)"));
  }
}

void resetForceMeasure() {
  for (int i = 0; i < NB_CELLS; i++) {
    forceInit[i] = false;
    filteredG[i] = 0.0f;
  }
  maxThrustG = 0.0f;
  maxTorqueNm = 0.0f;
}

// Le moteur doit etre a l'arret pour tarer ou calibrer.
bool motorIsIdle() {
  return currentUs <= MIN_US && targetUs <= MIN_US;
}

void printCellName(int i) {
  if (i == CELL_THRUST) {
    Serial.print(F("poussee"));
  } else if (i == CELL_TORQUE_A) {
    Serial.print(F("couple A"));
  } else {
    Serial.print(F("couple B"));
  }
}

// Tare les trois capteurs (ceux qui sont detectes)
void tareScale() {
  bool any = false;
  for (int i = 0; i < NB_CELLS; i++) {
    if (scaleOk[i]) {
      any = true;
    }
  }
  if (!any) {
    Serial.println(F("Aucun capteur de force detecte."));
    return;
  }
  if (!motorIsIdle()) {
    Serial.println(F("Impossible de tarer: moteur en marche. Tapez stop d'abord."));
    return;
  }

  Serial.println(F("Tare en cours, ne touchez pas au banc..."));
  for (int i = 0; i < NB_CELLS; i++) {
    if (scaleOk[i]) {
      scales[i].tare(10);
    }
  }
  resetForceMeasure();
  Serial.println(F("Tare faite (poussee = 0, couple = 0)."));
}

// Calibration d'une cellule : poser un poids connu (en grammes) dessus, puis "cal <n> <poids>"
void calibrateScale(int idx, float knownG) {
  if (idx < 0 || idx >= NB_CELLS) {
    Serial.println(F("Usage: cal <n> <poids_g>  (n = 1 poussee, 2 couple A, 3 couple B ; ex: cal 1 500)"));
    return;
  }
  if (!scaleOk[idx]) {
    Serial.print(F("Capteur "));
    Serial.print(idx + 1);
    Serial.println(F(" non detecte."));
    return;
  }
  if (!motorIsIdle()) {
    Serial.println(F("Impossible de calibrer: moteur en marche."));
    return;
  }
  if (knownG <= 0.0f) {
    Serial.println(F("Usage: cal <n> <poids_g>  (ex: cal 1 500)"));
    return;
  }

  Serial.print(F("Calibration "));
  printCellName(idx);
  Serial.println(F(" en cours, gardez le poids immobile..."));

  // Valeur brute moyenne moins l'offset de tare
  float raw = scales[idx].get_value(15);
  float newFactor = raw / knownG;

  if (newFactor == 0.0f || isnan(newFactor)) {
    Serial.println(F("Calibration impossible (signal nul). Verifiez le cablage et le poids pose."));
    return;
  }

  calFactor[idx] = newFactor;
  scales[idx].set_scale(newFactor);
  saveCalibration();
  resetForceMeasure();

  Serial.print(F("Calibration OK. Facteur = "));
  Serial.println(newFactor, 4);
  Serial.println(F("Retirez le poids. Si besoin, retapez tare."));
}

// Lecture non bloquante : ne lit que les HX711 qui ont une mesure prete.
void updateForce() {
  for (int i = 0; i < NB_CELLS; i++) {
    if (!scaleOk[i]) {
      continue;
    }
    if (!scales[i].is_ready()) {
      continue;
    }

    float g = scales[i].get_units(1);

    if (!forceInit[i]) {
      filteredG[i] = g;
      forceInit[i] = true;
    } else {
      filteredG[i] += FILTER_ALPHA * (g - filteredG[i]);
    }
  }

  if (filteredG[CELL_THRUST] > maxThrustG) {
    maxThrustG = filteredG[CELL_THRUST];
  }

  float torque = fabs(computeTorqueNm());
  if (torque > maxTorqueNm) {
    maxTorqueNm = torque;
  }
}

void printForce() {
  if (!scaleOk[CELL_THRUST]) {
    Serial.println(F("poussee: capteur non detecte"));
  } else {
    Serial.print(F("poussee="));
    Serial.print(filteredG[CELL_THRUST], 1);
    Serial.print(F(" g ("));
    Serial.print(gramsToNewtons(filteredG[CELL_THRUST]), 3);
    Serial.print(F(" N), max="));
    Serial.print(maxThrustG, 1);
    Serial.print(F(" g ("));
    Serial.print(gramsToNewtons(maxThrustG), 3);
    Serial.println(F(" N)"));
  }

  if (!torqueAvailable()) {
    Serial.println(F("couple: capteur(s) non detecte(s)"));
  } else {
    Serial.print(F("couple="));
    Serial.print(computeTorqueNm(), 4);
    Serial.print(F(" N.m ("));
    Serial.print(computeTorqueNm() * 100.0f, 2);
    Serial.print(F(" N.cm), max="));
    Serial.print(maxTorqueNm, 4);
    Serial.println(F(" N.m"));
  }
}

void streamForce() {
  if (!streaming) {
    return;
  }

  unsigned long now = millis();
  if (now - lastStreamMs < STREAM_INTERVAL_MS) {
    return;
  }
  lastStreamMs = now;

  float pct = (float)(currentUs - MIN_US) * 100.0f / (MAX_US - MIN_US);

  Serial.print(F("t="));
  Serial.print(now);
  Serial.print(F(" ms | "));
  Serial.print(currentUs);
  Serial.print(F(" us | "));
  Serial.print(pct, 1);
  Serial.print(F(" % | poussee "));
  Serial.print(filteredG[CELL_THRUST], 1);
  Serial.print(F(" g | "));
  Serial.print(gramsToNewtons(filteredG[CELL_THRUST]), 3);
  Serial.print(F(" N | couple "));
  Serial.print(computeTorqueNm(), 4);
  Serial.println(F(" N.m"));
}

// ================= AFFICHAGE / COMMANDES =================

void printStatus() {
  Serial.print(F("armed="));
  if (armed) {
    Serial.print(F("yes"));
  } else {
    Serial.print(F("no"));
  }

  Serial.print(F(", current="));
  Serial.print(currentUs);
  Serial.print(F(" us, target="));
  Serial.print(targetUs);
  Serial.print(F(" us, percent="));

  float pct = (float)(targetUs - MIN_US) * 100.0f / (MAX_US - MIN_US);
  Serial.println(pct, 1);

  printForce();
}

void printHelp() {
  Serial.println(F("Commands:"));
  Serial.println(F(" help              show this help"));
  Serial.println(F(" arm               arm ESC at minimum throttle"));
  Serial.println(F(" disarm            set minimum and disable output"));
  Serial.println(F(" stop              set target to minimum"));
  Serial.println(F(" speed 0-100       set speed percent"));
  Serial.println(F(" us 1000-2000      set pulse width directly"));
  Serial.println(F(" status            show current state + thrust + torque"));
  Serial.println(F(" force             show thrust (g, N) and torque (N.m)"));
  Serial.println(F(" tare              zero all 3 sensors (motor stopped)"));
  Serial.println(F(" cal <n> <grams>   calibrate sensor n (1=thrust, 2=torque A, 3=torque B)"));
  Serial.println(F(" stream on|off     continuous display of speed + thrust + torque"));
  Serial.println(F(" resetmax          reset maximum thrust and torque"));
}

void processCommand(String cmd) {
  cmd.trim();

  if (cmd.length() == 0) {
    return;
  }

  String lower = cmd;
  lower.toLowerCase();

  if (lower == "help" || lower == "?") {
    printHelp();
    return;
  }

  if (lower == "arm") {
    armEsc();
    return;
  }

  if (lower == "disarm") {
    disarm();
    Serial.println(F("Disarmed."));
    return;
  }

  if (lower == "stop") {
    setTargetUs(MIN_US);
    Serial.print(F("Stop requested. Target: "));
    Serial.print(targetUs);
    Serial.println(F(" us"));
    return;
  }

  if (lower == "status") {
    printStatus();
    return;
  }

  // ---- Commandes de mesure ----

  if (lower == "force") {
    printForce();
    return;
  }

  if (lower == "tare") {
    tareScale();
    return;
  }

  if (lower == "resetmax") {
    maxThrustG = filteredG[CELL_THRUST];
    maxTorqueNm = fabs(computeTorqueNm());
    Serial.println(F("Maximums remis a zero."));
    return;
  }

  if (lower.startsWith("cal")) {
    String arg = cmd.substring(3);
    arg.trim();

    int sp = arg.indexOf(' ');
    if (sp < 0) {
      Serial.println(F("Usage: cal <n> <poids_g>  (n = 1 poussee, 2 couple A, 3 couple B ; ex: cal 1 500)"));
      return;
    }

    int n = arg.substring(0, sp).toInt();
    String w = arg.substring(sp + 1);
    w.trim();

    calibrateScale(n - 1, w.toFloat());
    return;
  }

  if (lower.startsWith("stream")) {
    if (lower.endsWith("on")) {
      streaming = true;
      Serial.println(F("Stream ON."));
    } else if (lower.endsWith("off")) {
      streaming = false;
      Serial.println(F("Stream OFF."));
    } else {
      Serial.println(F("Usage: stream on | stream off"));
    }
    return;
  }

  // ---- Commandes ESC ----

  // Speed command: speed 0 to speed 100
  bool isSpeedCommand = lower.startsWith("speed") || lower.startsWith("s ");

  if (isSpeedCommand) {
    int start = lower.startsWith("speed") ? 5 : 1;

    String arg = cmd.substring(start);
    arg.trim();

    if (arg.length() == 0) {
      Serial.println(F("Usage: speed 0 to 100"));
      return;
    }

    float percent = arg.toFloat();
    setTargetPercent(percent);

    Serial.print(F("Speed target: "));
    Serial.print(percent, 1);
    Serial.print(F("% ("));
    Serial.print(targetUs);
    Serial.println(F(" us)"));

    if (!armed) {
      Serial.println(F("Not armed. Type arm after ESC is connected/secured."));
    }

    return;
  }

  // Direct pulse width command: us 1000 to us 2000
  bool isUsCommand = lower.startsWith("us ") || lower == "us";

  if (isUsCommand) {
    String arg = cmd.substring(2);
    arg.trim();

    if (arg.length() == 0) {
      Serial.println(F("Usage: us 1000 to 2000"));
      return;
    }

    int us = arg.toInt();
    setTargetUs(us);

    Serial.print(F("PWM target: "));
    Serial.print(targetUs);
    Serial.println(F(" us"));

    if (!armed) {
      Serial.println(F("Not armed. Type arm after ESC is connected/secured."));
    }

    return;
  }

  Serial.println(F("Unknown command. Type help."));
}

void readSerial() {
  while (Serial.available() > 0) {
    char c = Serial.read();

    if (c == '\n') {
      processCommand(inputBuffer);
      inputBuffer = "";
    } else if (c != '\r') {
      if (inputBuffer.length() < 80) {
        inputBuffer += c;
      }
    }
  }
}

void updateRamp() {
  if (!armed) {
    return;
  }

  unsigned long now = millis();

  if (now - lastRampMs < RAMP_INTERVAL_MS) {
    return;
  }

  lastRampMs = now;

  if (currentUs == targetUs) {
    return;
  }

  if (currentUs < targetUs) {
    currentUs += RAMP_STEP_US;

    if (currentUs > targetUs) {
      currentUs = targetUs;
    }
  } else {
    currentUs -= RAMP_STEP_US;

    if (currentUs < targetUs) {
      currentUs = targetUs;
    }
  }

  writeCurrentUs();
}

void setup() {
  Serial.begin(115200);

  esc.attach(ESC_PIN, MIN_US, MAX_US);

  disarm();

  Serial.println(F("ESC serial control ready."));
  Serial.println(F("WARNING: remove propellers for testing."));

  // ---- Initialisation des 3 capteurs de force ----
  loadCalibration();

  for (int i = 0; i < NB_CELLS; i++) {
    scales[i].begin(HX_DOUT_PINS[i], HX_SCK_PINS[i]);

    if (scales[i].wait_ready_timeout(1000)) {
      scaleOk[i] = true;
      scales[i].set_scale(calFactor[i]);

      Serial.print(F("Capteur "));
      Serial.print(i + 1);
      Serial.print(F(" ("));
      printCellName(i);
      Serial.println(F(") detecte."));
    } else {
      scaleOk[i] = false;

      Serial.print(F("HX711 "));
      Serial.print(i + 1);
      Serial.print(F(" ("));
      printCellName(i);
      Serial.println(F(") non detecte: verifiez le cablage (DT, SCK, VCC, GND)."));
    }
  }

  Serial.println(F("Tare automatique, ne touchez pas au banc..."));
  for (int i = 0; i < NB_CELLS; i++) {
    if (scaleOk[i]) {
      scales[i].tare(10);
    }
  }
  Serial.println(F("Capteurs prets."));

  printHelp();
}

void loop() {
  readSerial();
  updateRamp();
  updateForce();
  streamForce();
}
