#include "Arduino.h"
#include <Adafruit_NeoPixel.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <EEPROM.h>
#include <LittleFS.h>
#include <math.h>

// =====================================================================
// teensy_main_04
//   - servos 1 et 2 en PWM MATERIEL (plus de bibliotheque Servo)
//   - modes de mouvement 1 (calme) et 2 (nerveux)
//   - limites par servo, en microsecondes, sauvegardees en EEPROM
//   - sequenceur : 2 servos + LED, sauvegarde en flash
//   - mesure batterie LiPo 2S renvoyee sur /bat
// Unite de travail : la MICROSECONDE, comme dans la version d'origine.
// =====================================================================

const int BUFFER_SIZE = 11;
char data[BUFFER_SIZE];
#define DirectionPin  (22u)
#define BaudRate      (1000000ul)
#define ID            (1u)
#define PIN_led        23
#define NUMPIXELS 150

// ====== DS18B20 CONFIG ======
#define ONE_WIRE_BUS_1 4
#define ONE_WIRE_BUS_2 5
#define TEMP_READ_INTERVAL 1000UL
#define TEMP_CONVERSION_DELAY 750UL

OneWire oneWire1(ONE_WIRE_BUS_1);
OneWire oneWire2(ONE_WIRE_BUS_2);
DallasTemperature tempSensor1(&oneWire1);
DallasTemperature tempSensor2(&oneWire2);

unsigned long lastTempRequestTime = 0;
bool tempConversionInProgress = false;

Adafruit_NeoPixel pixels(NUMPIXELS, PIN_led, NEO_GRB + NEO_KHZ800);

unsigned char serial_buffer[2000];


// ====== CONFIG ======
const uint8_t MAX_ARGS = 8;
const uint8_t MAX_CMD_LEN = 24;   // "/reset_limit_mode1" fait 18 caracteres

// ====== BUFFER ======
char lineBuffer[64];
uint8_t bufferIndex = 0;

enum ArgType {
  ARG_INT,
  ARG_FLOAT,
  ARG_STRING
};

// ====== DATA ======
char command[MAX_CMD_LEN];
int   intArgs[MAX_ARGS];
float floatArgs[MAX_ARGS];
char* stringArgs[MAX_ARGS];
uint8_t argCount = 0;
ArgType currentArgType;
bool newMessage = false;


// =====================================================================
// ==================        SERVOS (PWM HW)        ====================
// =====================================================================
// pixels.show() sur 45 LED bloque les interruptions pendant ~1.35 ms.
// Avec la bibliotheque Servo, cela deformait la largeur d'impulsion et
// provoquait des a-coups. En PWM materiel la largeur est produite par le
// peripherique FlexPWM : aucun blocage CPU ne peut plus la perturber.
#define NSERVOS 2
const int SERVO_PIN[NSERVOS] = { 2, 3 };     // FlexPWM4_2_A et 4_2_B

const float SERVO_PWM_HZ  = 50.0f;
const int   SERVO_PWM_RES = 15;              // 32768 pas
const float SERVO_PWM_FS  = 32768.0f;
const float SERVO_US_PERIOD = 1000000.0f / SERVO_PWM_HZ;   // 20000 us

const uint32_t SERVO_PERIOD_MS = 20;         // rafraichissement generateur

// bornes absolues de securite, quelles que soient les limites reglees
const int US_ABS_MIN = 700;
const int US_ABS_MAX = 2300;

float    servoUs[NSERVOS]    = { 1500, 1500 };  // consigne courante
float    lastWritten[NSERVOS] = { 1500, 1500 }; // derniere valeur ecrite
uint32_t lastServoUpdate = 0;


// ====== MODES ======
enum ServoMode : uint8_t {
  MODE_DIRECT  = 0,
  MODE_CALME   = 1,
  MODE_NERVEUX = 2,
  MODE_REPLAY  = 3
};

uint8_t servoMode    = MODE_DIRECT;
uint8_t intensite    = 50;    // 0..100 : vitesse en mode 1, nervosite en mode 2
uint8_t amplitudePct = 100;   // excursion utilisee a l'interieur des limites

// etat du generateur, independant pour chaque servo : sans cela les deux
// axes bougeraient a l'unisson, ce qui trahit immediatement la machine.
float    phA[NSERVOS], phB[NSERVOS], phC[NSERVOS];
float    driftTarget[NSERVOS], driftValue[NSERVOS];
uint32_t nextDriftTime[NSERVOS];
float    calmeJoin[NSERVOS];
bool     calmeJoinInit[NSERVOS];

float    jerkTarget[NSERVOS];
float    tremor[NSERVOS];
uint32_t nextJerkTime[NSERVOS];


// ====== LIMITES + EEPROM ======
int16_t limitMin[NSERVOS] = { 1000, 1000 };
int16_t limitMax[NSERVOS] = { 2000, 2000 };

#define EE_ADDR   0
#define EE_MAGIC  0xB750   // structure etendue
struct ServoSettings {
  uint16_t magic;
  int16_t  mn[NSERVOS];          // limites dures
  int16_t  mx[NSERVOS];
  int16_t  modeMn[2][NSERVOS];   // limites propres aux modes 1 et 2
  int16_t  modeMx[2][NSERVOS];
  float    offset[NSERVOS];      // decalage mecanique de chaque axe
  float    vref;                 // reference analogique mesuree
  uint8_t  cells;                // nombre de cellules de la batterie
};

// Limites propres aux modes automatiques, en plus des limites dures.
// Index 0 = mode 1 (calme), index 1 = mode 2 (nerveux).
int16_t modeMin[2][NSERVOS];
int16_t modeMax[2][NSERVOS];

// Decalage mecanique par axe : permet d'amener le neutre sur 1500 us
// sans demonter le palonnier.
#define OFFSET_STEP   5.0f
#define OFFSET_LIMITE 300.0f
float servoOffset[NSERVOS];


// =====================================================================
// ==================   MESURE BATTERIE LIPO 2S   ======================
// =====================================================================
// Pont diviseur : 28k entre V+ et A0, 10k entre A0 et GND.
// Rapport = 10 / (28 + 10) = 0.2632  ->  8.40 V batterie = 2.21 V sur A0.
#define BAT_PIN            A0
// Pont diviseur : valeurs reelles de CE robot. Donnee materielle, elle ne
// se regle pas par OSC, contrairement au nombre de cellules (/cell).
const float BAT_R_HAUT = 28.0f;
const float BAT_R_BAS  = 10.0f;
const float BAT_DIVIDER  = BAT_R_BAS / (BAT_R_HAUT + BAT_R_BAS);
// Reference analogique : reglable par /vref et sauvegardee en EEPROM.
// Elle absorbe l'ecart de la reference reelle du convertisseur comme les
// tolerances des resistances du pont : ce sont toutes des erreurs
// proportionnelles, une seule constante les corrige.
float batAdcRef = 3.30f;
const float BAT_ADC_MAX  = 4095.0f;
const uint32_t BAT_INTERVAL_MS = 1000;

// Lissage temporel de la jauge : 1.0 = valeur brute a chaque lecture,
// 0.05 = tres amorti (constante de temps d'une vingtaine de secondes).
// A 1.0 la mesure est immediate, mais elle suit aussi les chutes de
// tension passageres provoquees par le servo : la jauge peut sauter de
// plusieurs pourcents pendant un mouvement.
const float BAT_FILTRE = 1.0f;

float    batVoltage   = 0.0f;
bool     batFirstRead = true;
uint32_t lastBatSend  = 0;

// Courbe de decharge d'une cellule LiPo au repos, par paliers de 5 %.
// La relation tension/charge n'est pas lineaire : un simple map() donnerait
// une jauge fausse sur toute la partie centrale du plateau. Les seuils sont
// multiplies par le nombre de cellules, ce qui evite deux tables.
const float BAT_CURVE_CELL[21] = {
  3.27f, 3.61f, 3.69f, 3.71f, 3.73f, 3.75f, 3.77f, 3.79f, 3.80f, 3.82f,
  3.84f, 3.85f, 3.87f, 3.91f, 3.95f, 3.98f, 4.02f, 4.08f, 4.11f, 4.15f, 4.20f
};

// Nombre de cellules : reglable par /cell, sauvegarde en EEPROM, 2 par
// defaut. Seule la courbe en depend ; les resistances du pont restent une
// donnee materielle, reglee ci-dessus.
uint8_t batCells = 2;

float batSeuil(int i) { return BAT_CURVE_CELL[i] * (float)batCells; }


// =====================================================================
// ==========   SEQUENCEUR : ENREGISTREMENT / RELECTURE   ==============
// =====================================================================
// Piste servo : 2 valeurs de 16 bits par trame, en microsecondes brutes.
// Aucune compression, donc aucune perte : 4 octets par trame.
// 15000 trames a 50 Hz = 300 s = 5 minutes = 60 Ko.
#define SEQ_MAX_FRAMES    15000
#define SEQ_RATE_HZ       50
#define SEQ_FILE          "seq1.bin"
#define SEQ_MAGIC         0x53514232UL     // "SQB2"
#define FLASH_FS_SIZE     (512 * 1024)   // 128 blocs de 4 Ko

DMAMEM uint16_t seqServo[SEQ_MAX_FRAMES * NSERVOS];

// Piste LED : evenements horodates en numero de trame.
// type 1 = LED (r, g, b deja mis a l'echelle par la luminosite)
#define SEQ_MAX_EVENTS  3000
#define EV_LED  1

struct SeqEvent {
  uint32_t frame;
  uint8_t  type;
  uint8_t  a, b, c;
};                                  // 8 octets

DMAMEM SeqEvent seqEvents[SEQ_MAX_EVENTS];
uint32_t seqEventCount = 0;
uint32_t evIdx         = 0;

LittleFS_Program seqFS;
bool     fsReady    = false;

uint32_t seqLength  = 0;        // nombre de trames enregistrees
bool     recording  = false;
float    playPos    = 0.0f;
uint16_t playSpeed  = 100;      // vitesse de relecture en %
bool     playLoop   = true;     // true = boucle, false = lecture unique
bool     stopAtEnd  = false;    // demande d'arret a la fin du tour courant
uint32_t seqLoopLen = 0;
uint16_t seqCross   = 0;
const uint16_t SEQ_CROSS_MAX = 25;   // 0.5 s de fondu de bouclage


// =====================================================================
// ======================        SETUP        ==========================
// =====================================================================
void setup() {
  Serial1.begin(115200);

  tempSensor1.begin();
  tempSensor2.begin();
  tempSensor1.setWaitForConversion(false);
  tempSensor2.setWaitForConversion(false);
  tempSensor1.setResolution(12);
  tempSensor2.setResolution(12);

  pixels.begin();

  // --- servos en PWM materiel ---
  analogWriteResolution(SERVO_PWM_RES);
  for (int i = 0; i < NSERVOS; i++) {
    analogWriteFrequency(SERVO_PIN[i], SERVO_PWM_HZ);
  }

  // --- batterie ---
  analogReadResolution(12);
  analogReadAveraging(4);             // moyennage materiel : quelques us,
                                      // supprime le bruit du convertisseur
                                      // sans introduire de retard
  updateBattery(true);

  loadLimits();        // relit vref et le nombre de cellules

  float vPleineCharge = batSeuil(20) * BAT_DIVIDER;
  Serial1.print("[bat] "); Serial1.print(batCells);
  Serial1.print("S, diviseur "); Serial1.print(BAT_DIVIDER, 3);
  Serial1.print(", pleine charge = ");
  Serial1.print(vPleineCharge, 2); Serial1.println(" V sur A0");
  if (vPleineCharge > 3.30f) {
    Serial1.println("[bat] *** ALERTE : depasse 3.3 V, pont diviseur inadapte ***");
  }
  updateBattery(true);   // reamorce la jauge avec le vref relu
  initSequenceStorage();

  randomSeed(micros());

  for (int i = 0; i < NSERVOS; i++) {
    servoUs[i] = centreUs(i);
    writeServo(i, servoUs[i]);
  }

  pinMode(13, OUTPUT);
  digitalWrite(13, HIGH);

  pixels.clear();
  pixels.show();

  lastServoUpdate = millis();
}


// =====================================================================
// ======================         LOOP        ==========================
// =====================================================================
void loop() {
  readSerial1();
  processData();
  handleTemperatureSensors();
  updateServos();
  sendBattery();
}


// ====== DS18B20 : lecture non bloquante, envoi toutes les secondes ======
void handleTemperatureSensors() {
  unsigned long now = millis();

  if (!tempConversionInProgress && (now - lastTempRequestTime >= TEMP_READ_INTERVAL)) {
    tempSensor1.requestTemperatures();
    tempSensor2.requestTemperatures();
    lastTempRequestTime = now;
    tempConversionInProgress = true;
  }

  if (tempConversionInProgress && (now - lastTempRequestTime >= TEMP_CONVERSION_DELAY)) {
    float t1 = tempSensor1.getTempCByIndex(0);
    float t2 = tempSensor2.getTempCByIndex(0);

    Serial1.print("T1 ");
    Serial1.println(t1);
    Serial1.print("T2 ");
    Serial1.println(t2);

    tempConversionInProgress = false;
  }
}


// =====================================================================
// ==============      LIMITES D'ANGLE  +  EEPROM        ===============
// =====================================================================
void loadLimits() {
  ServoSettings s;
  EEPROM.get(EE_ADDR, s);

  bool valide = (s.magic == EE_MAGIC);
  if (valide) {
    for (int i = 0; i < NSERVOS; i++) {
      if (s.mn[i] < US_ABS_MIN || s.mx[i] > US_ABS_MAX || s.mn[i] >= s.mx[i]) valide = false;
    }
  }

  if (!valide) {
    for (int i = 0; i < NSERVOS; i++) {
      limitMin[i] = 1000; limitMax[i] = 2000;
      servoOffset[i] = 0.0f;
      for (int m = 0; m < 2; m++) { modeMin[m][i] = 1000; modeMax[m][i] = 2000; }
    }
    batAdcRef = 3.30f;
    batCells  = 2;
    saveLimits();
    Serial1.println("[EEPROM] limites par defaut 1000/2000 us");
    return;
  }

  for (int i = 0; i < NSERVOS; i++) {
    limitMin[i] = s.mn[i];
    limitMax[i] = s.mx[i];
    servoOffset[i] = s.offset[i];
    if (fabsf(servoOffset[i]) > OFFSET_LIMITE) servoOffset[i] = 0.0f;
    for (int m = 0; m < 2; m++) {
      modeMin[m][i] = s.modeMn[m][i];
      modeMax[m][i] = s.modeMx[m][i];
      if (modeMin[m][i] < US_ABS_MIN || modeMax[m][i] > US_ABS_MAX ||
          modeMin[m][i] >= modeMax[m][i]) {
        modeMin[m][i] = 1000; modeMax[m][i] = 2000;
      }
    }
  }
  batAdcRef = s.vref;
  if (batAdcRef < 2.5f || batAdcRef > 4.0f) batAdcRef = 3.30f;
  batCells = s.cells;
  if (batCells < 1 || batCells > 6) batCells = 2;

  Serial1.print("[EEPROM] limites : ");
  for (int i = 0; i < NSERVOS; i++) {
    Serial1.print(limitMin[i]); Serial1.print("-"); Serial1.print(limitMax[i]);
    Serial1.print(i < NSERVOS - 1 ? " / " : "\n");
  }
}

void saveLimits() {
  ServoSettings cur;
  EEPROM.get(EE_ADDR, cur);

  ServoSettings s;
  s.magic = EE_MAGIC;
  for (int i = 0; i < NSERVOS; i++) {
    s.mn[i] = limitMin[i];
    s.mx[i] = limitMax[i];
    s.offset[i] = servoOffset[i];
    for (int m = 0; m < 2; m++) {
      s.modeMn[m][i] = modeMin[m][i];
      s.modeMx[m][i] = modeMax[m][i];
    }
  }
  s.vref  = batAdcRef;
  s.cells = batCells;

  // n'ecrit que si quelque chose a change, pour preserver la flash
  if (memcmp(&cur, &s, sizeof(s)) == 0) return;

  EEPROM.put(EE_ADDR, s);
  Serial1.println("[EEPROM] reglages sauvegardes");
}

// Limites effectives d'un mode : intersection des limites dures et des
// limites propres au mode. Les limites dures restent prioritaires.
int modeIdx() { return (servoMode == MODE_NERVEUX) ? 1 : 0; }
float modeMinEff(int i) { return max((int)limitMin[i], (int)modeMin[modeIdx()][i]); }
float modeMaxEff(int i) { return min((int)limitMax[i], (int)modeMax[modeIdx()][i]); }

float centreUs(int i)    { return (modeMinEff(i) + modeMaxEff(i)) * 0.5f; }
float demiCourseUs(int i) {
  return ((modeMaxEff(i) - modeMinEff(i)) * 0.5f) * (amplitudePct / 100.0f);
}

int usToDuty(float us) {
  int d = (int)(us * (SERVO_PWM_FS / SERVO_US_PERIOD) + 0.5f);
  return constrain(d, 0, (int)SERVO_PWM_FS - 1);
}

// Point d'ecriture UNIQUE : toutes les limites passent par ici.
void writeServo(int i, float us) {
  if (us < limitMin[i]) us = limitMin[i];
  if (us > limitMax[i]) us = limitMax[i];
  lastWritten[i] = us;

  // L'offset mecanique s'ajoute APRES le bornage : il decale la butee
  // physique sans modifier la plage logique. Reborne ensuite en absolu.
  float usP = constrain(us + servoOffset[i], (float)US_ABS_MIN, (float)US_ABS_MAX);
  analogWrite(SERVO_PIN[i], usToDuty(usP));
}


// =====================================================================
// ==============      GENERATEUR DE MOUVEMENT           ===============
// =====================================================================
float rndf(float a, float b) {
  return a + (b - a) * (random(0, 10001) / 10000.0f);
}

void setServoMode(uint8_t m) {
  if (m == servoMode) return;
  servoMode = m;

  for (int i = 0; i < NSERVOS; i++) {
    servoUs[i]       = lastWritten[i];   // pas de saut au changement de mode
    jerkTarget[i]    = lastWritten[i];
    driftValue[i]    = 0;
    driftTarget[i]   = 0;
    calmeJoin[i]     = 0;
    calmeJoinInit[i] = false;
    phA[i] = rndf(0, TWO_PI);
    phB[i] = rndf(0, TWO_PI);
    phC[i] = rndf(0, TWO_PI);
    nextDriftTime[i] = millis();
    nextJerkTime[i]  = millis();
  }

  Serial1.print("[mode] "); Serial1.println(servoMode);
}

void updateServos() {
  if (servoMode == MODE_DIRECT && !recording) return;

  uint32_t now = millis();
  if (now - lastServoUpdate < SERVO_PERIOD_MS) return;
  float dt = (now - lastServoUpdate) / 1000.0f;
  if (dt > 0.2f) dt = 0.2f;
  lastServoUpdate = now;

  // --- capture : uniquement le pilotage direct ---
  if (recording) {
    uint32_t base = seqLength * NSERVOS;
    for (int i = 0; i < NSERVOS; i++) {
      seqServo[base + i] = (uint16_t)constrain((int)lroundf(servoUs[i]),
                                               US_ABS_MIN, US_ABS_MAX);
    }
    seqLength++;
    if (seqLength >= SEQ_MAX_FRAMES) {
      recording = false;
      Serial1.println("[rec] buffer plein, arret automatique");
      finishRecording();
    }
    return;
  }

  if (servoMode == MODE_REPLAY) {
    updateReplay(dt);
  } else {
    for (int i = 0; i < NSERVOS; i++) {
      if (servoMode == MODE_CALME)   updateCalme(i, dt);
      else                           updateNerveux(i, dt);
    }
  }

  for (int i = 0; i < NSERVOS; i++) writeServo(i, servoUs[i]);
}


// ---------- MODE 1 : calme, fluide, organique ----------
void updateCalme(int i, float dt) {
  float sp   = intensite / 100.0f;
  // Le terme quartique n'agit qu'en haut de course : le milieu reste
  // quasi inchange, mais le maximum passe de 2.0 a 5.0.
  float sp2  = sp * sp;
  float rate = 0.15f + 1.85f * sp + 3.0f * sp2 * sp2;

  // periodes de base 11 s / 6.8 s / 32 s : rapports non harmoniques, donc
  // le motif ne se repete jamais de facon perceptible
  phA[i] += dt * rate * (TWO_PI / 11.0f);
  phB[i] += dt * rate * (TWO_PI / 6.8f);
  phC[i] += dt * rate * (TWO_PI / 32.0f);
  if (phA[i] > TWO_PI) phA[i] -= TWO_PI;
  if (phB[i] > TWO_PI) phB[i] -= TWO_PI;
  if (phC[i] > TWO_PI) phC[i] -= TWO_PI;

  float lfo = 0.55f * sinf(phA[i]) + 0.28f * sinf(phB[i]) + 0.17f * sinf(phC[i]);

  uint32_t now = millis();
  if (now >= nextDriftTime[i]) {
    driftTarget[i]   = rndf(-0.45f, 0.45f);
    nextDriftTime[i] = now + (uint32_t)(rndf(2000, 7000) / rate);
  }
  float aDrift = 1.0f - expf(-dt / (2.5f / rate));
  driftValue[i] += (driftTarget[i] - driftValue[i]) * aDrift;

  float x = lfo + driftValue[i];
  if (x < -1.0f) x = -1.0f;
  if (x >  1.0f) x =  1.0f;

  float target = centreUs(i) + demiCourseUs(i) * x;

  // raccord anti a-coup : au 1er cycle on mesure l'ecart avec la position
  // reelle du servo, puis on le resorbe lentement. Le mouvement demarre
  // donc exactement la ou le servo se trouvait.
  if (!calmeJoinInit[i]) {
    calmeJoin[i]     = servoUs[i] - target;
    calmeJoinInit[i] = true;
  }
  calmeJoin[i] *= expf(-dt / (4.0f / rate));
  if (fabsf(calmeJoin[i]) < 0.5f) calmeJoin[i] = 0;
  target += calmeJoin[i];

  float alpha = 1.0f - expf(-dt / (0.45f / rate));
  servoUs[i] += (target - servoUs[i]) * alpha;
}


// ---------- MODE 2 : nerveux, soubresauts, a-coups ----------
void updateNerveux(int i, float dt) {
  float nv = intensite / 100.0f;
  uint32_t now = millis();

  if (now >= nextJerkTime[i]) {
    float r = rndf(0, 1);

    if (r < 0.72f) {
      // soubresaut : nouvelle cible aleatoire
      float amp = 0.20f + 0.80f * nv;
      jerkTarget[i] = centreUs(i) + demiCourseUs(i) * amp * rndf(-1.0f, 1.0f);
    } else if (r < 0.88f) {
      // micro-saccade autour de la position courante
      jerkTarget[i] = lastWritten[i] + demiCourseUs(i) * 0.15f * rndf(-1.0f, 1.0f);
    } else {
      // suspension : le mouvement se fige. C'est l'alternance saccade /
      // blocage qui rend l'ensemble vivant plutot que mecanique.
      jerkTarget[i] = lastWritten[i];
    }

    float minI = 750.0f - 700.0f * nv;        // 750 ms -> 50 ms
    float maxI = 1900.0f - 1750.0f * nv;      // 1900 ms -> 150 ms
    nextJerkTime[i] = now + (uint32_t)rndf(minI, maxI);
  }

  float alpha = 1.0f - expf(-dt / (0.16f - 0.145f * nv));   // 160 ms -> 15 ms
  servoUs[i] += (jerkTarget[i] - servoUs[i]) * alpha;

  float trTarget = demiCourseUs(i) * 0.05f * nv * rndf(-1.0f, 1.0f);
  tremor[i] += (trTarget - tremor[i]) * 0.5f;
  servoUs[i] += tremor[i] * 0.35f;
}


// =====================================================================
// ======================     BATTERIE      ============================
// =====================================================================
void updateBattery(bool force) {
  int raw = analogRead(BAT_PIN);
  float v = (raw / BAT_ADC_MAX) * batAdcRef / BAT_DIVIDER;

  if (batFirstRead || force) {
    batVoltage   = v;
    batFirstRead = false;
  } else {
    // filtrage lent : les servos provoquent des chutes de tension breves
    // qui feraient sauter la jauge de plusieurs pourcents a chaque geste
    batVoltage += (v - batVoltage) * BAT_FILTRE;
  }
}

int batteryPercent() {
  if (batVoltage <= batSeuil(0))  return 0;
  if (batVoltage >= batSeuil(20)) return 100;

  for (int i = 0; i < 20; i++) {
    if (batVoltage < batSeuil(i + 1)) {
      float t = (batVoltage - batSeuil(i)) / (batSeuil(i + 1) - batSeuil(i));
      return (int)((i + t) * 5.0f + 0.5f);
    }
  }
  return 100;
}

void sendBattery() {
  uint32_t now = millis();
  if (now - lastBatSend < BAT_INTERVAL_MS) return;
  lastBatSend = now;

  updateBattery(false);

  Serial1.print("/bat ");
  Serial1.print(batteryPercent());
  Serial1.print(" ");
  Serial1.println(batVoltage, 2);
}


// =====================================================================
// ==================        SEQUENCEUR         ========================
// =====================================================================
void recordEvent(uint8_t type, uint8_t a, uint8_t b, uint8_t c) {
  if (!recording) return;
  if (seqEventCount >= SEQ_MAX_EVENTS) return;

  uint32_t f = seqLength;

  if (seqEventCount > 0) {
    SeqEvent &last = seqEvents[seqEventCount - 1];
    // un fader OSC envoie des dizaines de messages identiques par seconde :
    // sans ce filtre la liste serait saturee en moins de deux minutes
    if (type == EV_LED && last.type == EV_LED) {
      if (last.a == a && last.b == b && last.c == c) return;
      if (last.frame == f) { last.a = a; last.b = b; last.c = c; return; }
    }
  }

  SeqEvent &e = seqEvents[seqEventCount++];
  e.frame = f;
  e.type  = type;
  e.a = a; e.b = b; e.c = c;
}

void fireEvent(const SeqEvent &e) {
  if (e.type == EV_LED) applyLed(e.a, e.b, e.c);
}

void initSequenceStorage() {
  if (!seqFS.begin(FLASH_FS_SIZE)) {
    Serial1.println("[seq] LittleFS indisponible, stockage RAM seulement");
    fsReady = false;
    return;
  }
  fsReady = true;
  loadSequence();
}

void loadSequence() {
  seqLength     = 0;
  seqEventCount = 0;
  if (!fsReady || !seqFS.exists(SEQ_FILE)) return;

  File f = seqFS.open(SEQ_FILE, FILE_READ);
  if (!f) return;

  uint32_t magic = 0, count = 0, evCount = 0;
  f.read(&magic, sizeof(magic));
  f.read(&count, sizeof(count));
  f.read(&evCount, sizeof(evCount));

  if (magic != SEQ_MAGIC || count == 0 ||
      count > SEQ_MAX_FRAMES || evCount > SEQ_MAX_EVENTS) {
    Serial1.println("[seq] fichier invalide, ignore");
    f.close();
    return;
  }

  f.read((uint8_t*)seqServo, count * NSERVOS * sizeof(uint16_t));
  if (evCount) f.read((uint8_t*)seqEvents, evCount * sizeof(SeqEvent));
  f.close();

  seqLength     = count;
  seqEventCount = evCount;
  computeLoopPoints();

  Serial1.print("[seq] chargee : ");
  Serial1.print(seqLength / (float)SEQ_RATE_HZ, 1);
  Serial1.print(" s, "); Serial1.print(seqEventCount);
  Serial1.println(" evenement(s)");
}

void saveSequence() {
  if (!fsReady)     { Serial1.println("[seq] pas de FS"); return; }
  if (seqLength == 0) { Serial1.println("[seq] rien a sauvegarder"); return; }

  if (seqFS.exists(SEQ_FILE)) seqFS.remove(SEQ_FILE);

  File f = seqFS.open(SEQ_FILE, FILE_WRITE);
  if (!f) { Serial1.println("[seq] ouverture impossible"); return; }

  uint32_t magic   = SEQ_MAGIC;
  uint32_t count   = seqLength;
  uint32_t evCount = seqEventCount;
  f.write(&magic, sizeof(magic));
  f.write(&count, sizeof(count));
  f.write(&evCount, sizeof(evCount));
  f.write((uint8_t*)seqServo, count * NSERVOS * sizeof(uint16_t));
  if (evCount) f.write((uint8_t*)seqEvents, evCount * sizeof(SeqEvent));
  f.close();

  Serial1.print("[seq] sauvegardee : ");
  Serial1.print(seqLength / (float)SEQ_RATE_HZ, 1);
  Serial1.println(" s");
}

void computeLoopPoints() {
  if (seqLength > (uint32_t)(2 * SEQ_CROSS_MAX)) {
    seqCross   = SEQ_CROSS_MAX;
    seqLoopLen = seqLength - seqCross;
  } else {
    seqCross   = 0;
    seqLoopLen = seqLength;
  }
}

void finishRecording() {
  computeLoopPoints();
  Serial1.print("[rec] termine : ");
  Serial1.print(seqLength / (float)SEQ_RATE_HZ, 1);
  Serial1.println(" s");
  saveSequence();
}

// Longueur reellement lue : en boucle on s'arrete au point de bouclage,
// en lecture unique on va jusqu'au bout, fondu compris.
uint32_t playLen() {
  return playLoop ? seqLoopLen : seqLength;
}

// Fondu de bouclage : le debut de la boucle est mixe avec la matiere
// situee juste apres le point de boucle, donc le raccord est continu.
float seqSampleAt(int32_t f, int servo) {
  uint32_t len = playLen();
  if (f < 0) f = 0;
  if ((uint32_t)f >= len) f = len - 1;

  float v = seqServo[f * NSERVOS + servo];
  // le fondu n'a de sens qu'en boucle
  if (playLoop && seqCross > 0 && f < (int32_t)seqCross) {
    float t = (float)f / (float)seqCross;
    v = v * t + (float)seqServo[(f + seqLoopLen) * NSERVOS + servo] * (1.0f - t);
  }
  return v;
}

void updateReplay(float dt) {
  uint32_t len = playLen();
  if (len < 2) return;

  bool fini = false;

  playPos += dt * SEQ_RATE_HZ * (playSpeed / 100.0f);

  if (playPos >= (float)len) {
    if (playLoop && !stopAtEnd) {
      while (playPos >= (float)len) playPos -= (float)len;
      evIdx = 0;
    } else {
      playPos = (float)(len - 1);
      fini = true;
    }
  }

  uint32_t frame = (uint32_t)playPos;
  while (evIdx < seqEventCount &&
         seqEvents[evIdx].frame <= frame &&
         seqEvents[evIdx].frame <  len) {
    fireEvent(seqEvents[evIdx]);
    evIdx++;
  }

  int32_t i0 = (int32_t)playPos;
  int32_t i1 = i0 + 1;
  if ((uint32_t)i1 >= len) i1 = playLoop ? 0 : i0;
  float   fr = playPos - (float)i0;

  for (int i = 0; i < NSERVOS; i++) {
    servoUs[i] = seqSampleAt(i0, i) * (1.0f - fr) + seqSampleAt(i1, i) * fr;
  }

  if (fini) {
    servoMode = MODE_DIRECT;      // les positions atteintes sont conservees
    stopAtEnd = false;
    Serial1.println("[play] fin de sequence");
  }
}


// =====================================================================
// ======================   COMMAND TABLE     ==========================
// =====================================================================
typedef void (*IntHandler)(int*, uint8_t);
typedef void (*FloatHandler)(float*, uint8_t);
typedef void (*StringHandler)(char**, uint8_t);

struct CommandEntry {
  const char* name;
  ArgType type;
  union {
    IntHandler    intHandler;
    FloatHandler  floatHandler;
    StringHandler stringHandler;
  };
};

CommandEntry commandTable[] = {
  { "/servo1",    ARG_INT, .intHandler = cmdServo1 },
  { "/servo2",    ARG_INT, .intHandler = cmdServo2 },
  { "/led",       ARG_INT, .intHandler = led },

  { "/mode",      ARG_INT, .intHandler = cmdMode },
  { "/vitesse",   ARG_INT, .intHandler = cmdVitesse },
  { "/nervosite", ARG_INT, .intHandler = cmdVitesse },
  { "/amplitude", ARG_INT, .intHandler = cmdAmplitude },
  { "/set_limit", ARG_INT, .intHandler = cmdSetLimit },
  { "/get_limit", ARG_INT, .intHandler = cmdGetLimit },
  { "/set_limit_min", ARG_INT, .intHandler = cmdSetLimitMin },
  { "/set_limit_max", ARG_INT, .intHandler = cmdSetLimitMax },
  { "/reset_limit",   ARG_INT, .intHandler = cmdResetLimit },
  { "/limit_min_mode1", ARG_INT, .intHandler = cmdLimitMinMode1 },
  { "/limit_max_mode1", ARG_INT, .intHandler = cmdLimitMaxMode1 },
  { "/reset_limit_mode1", ARG_INT, .intHandler = cmdResetLimitMode1 },
  { "/limit_min_mode2", ARG_INT, .intHandler = cmdLimitMinMode2 },
  { "/limit_max_mode2", ARG_INT, .intHandler = cmdLimitMaxMode2 },
  { "/reset_limit_mode2", ARG_INT, .intHandler = cmdResetLimitMode2 },
  { "/offset_plus",  ARG_INT, .intHandler = cmdOffsetPlus },
  { "/offset_moins", ARG_INT, .intHandler = cmdOffsetMoins },
  { "/vref", ARG_FLOAT, .floatHandler = cmdVref },
  { "/cell", ARG_INT, .intHandler = cmdCell },
  { "/bat_info", ARG_INT, .intHandler = cmdBatInfo },

  { "/rec",       ARG_INT, .intHandler = cmdRec },
  { "/play",      ARG_INT, .intHandler = cmdPlay },
  { "/seq_save",  ARG_INT, .intHandler = cmdSeqSave },
  { "/seq_clear", ARG_INT, .intHandler = cmdSeqClear },
  { "/seq_info",  ARG_INT, .intHandler = cmdSeqInfo },
  { "/play_end",  ARG_INT, .intHandler = cmdPlayEnd },
};

const uint8_t COMMAND_COUNT = sizeof(commandTable) / sizeof(commandTable[0]);


// ====== SERIAL READ ======
void readSerial1() {
  while (Serial1.available()) {
    char c = Serial1.read();

    if (c == '\n') {
      lineBuffer[bufferIndex] = '\0';
      parseLine(lineBuffer);
      bufferIndex = 0;
    }
    else if (bufferIndex < sizeof(lineBuffer) - 1) {
      lineBuffer[bufferIndex++] = c;
    }
  }
}


// ====== PARSING ======
// Tout token numerique remplit A LA FOIS intArgs et floatArgs, et les index
// restent alignes entre les deux tableaux. Une commande ARG_INT fonctionne
// donc meme si l'emetteur envoie "50.0" au lieu de "50".
void parseLine(char* line) {
  argCount = 0;
  newMessage = false;

  char* token = strtok(line, " ");
  if (!token) return;

  strncpy(command, token, MAX_CMD_LEN - 1);
  command[MAX_CMD_LEN - 1] = '\0';

  currentArgType = ARG_INT;

  while ((token = strtok(NULL, " ")) != NULL && argCount < MAX_ARGS) {

    bool numeric = isdigit((unsigned char)token[0]) ||
                   ((token[0] == '-' || token[0] == '+' || token[0] == '.') &&
                     isdigit((unsigned char)token[1]));

    if (numeric) {
      float f = atof(token);
      floatArgs[argCount] = f;
      intArgs[argCount]   = (int)lroundf(f);
      if (strchr(token, '.') != nullptr) currentArgType = ARG_FLOAT;
      argCount++;
    }
    else {
      currentArgType = ARG_STRING;
      stringArgs[argCount] = token;
      floatArgs[argCount]  = 0;
      intArgs[argCount]    = 0;
      argCount++;
    }
  }

  newMessage = true;
}


// =====================================================================
// ======================  COMMAND HANDLERS   ==========================
// =====================================================================
void cmdServoDirect(int index, int us) {
  servoMode = MODE_DIRECT;
  servoUs[index] = constrain(us, US_ABS_MIN, US_ABS_MAX);
  writeServo(index, servoUs[index]);
}

void cmdServo1(int* args, uint8_t count) {
  if (count < 1) return;
  cmdServoDirect(0, args[0]);
}

void cmdServo2(int* args, uint8_t count) {
  if (count < 1) return;
  cmdServoDirect(1, args[0]);
}

// Application physique des LED : appelee par /led ET par la relecture.
// La luminosite est integree dans le RGB plutot que via setBrightness(),
// qui est destructif et degrade progressivement les couleurs.
void applyLed(uint8_t r, uint8_t g, uint8_t b) {
  for (int i = 0; i < NUMPIXELS; i++) {
    pixels.setPixelColor(i, pixels.Color(r, g, b));
  }
  pixels.show();
}

void led(int* args, uint8_t count) {
  if (count < 4) return;

  float scale = constrain(args[3], 0, 255) / 255.0f;
  uint8_t r = constrain(args[0], 0, 255) * scale;
  uint8_t g = constrain(args[1], 0, 255) * scale;
  uint8_t b = constrain(args[2], 0, 255) * scale;

  applyLed(r, g, b);
  recordEvent(EV_LED, r, g, b);
}

// --- /mode <0|1|2> [intensite 0..100] ---
void cmdMode(int* args, uint8_t count) {
  if (count < 1) return;
  int m = constrain(args[0], 0, 2);

  if (count >= 2) intensite = constrain(args[1], 0, 100);

  if (m == MODE_DIRECT) {
    servoMode = MODE_DIRECT;
    Serial1.println("[mode] 0 (direct)");
  } else {
    setServoMode(m);
  }
}

// --- /vitesse <0..100> : vitesse en mode 1, nervosite en mode 2 ---
void cmdVitesse(int* args, uint8_t count) {
  if (count < 1) return;
  intensite = constrain(args[0], 0, 100);
  Serial1.print("[vitesse] "); Serial1.println(intensite);
}

void cmdAmplitude(int* args, uint8_t count) {
  if (count < 1) return;
  amplitudePct = constrain(args[0], 0, 100);
  Serial1.print("[amplitude] "); Serial1.println(amplitudePct);
}

// --- /set_limit <servo 1|2> <min us> <max us> ---
void cmdSetLimit(int* args, uint8_t count) {
  if (count < 3) return;

  int n = args[0] - 1;
  if (n < 0 || n >= NSERVOS) { Serial1.println("[limit] servo inconnu"); return; }

  int mn = constrain(args[1], US_ABS_MIN, US_ABS_MAX);
  int mx = constrain(args[2], US_ABS_MIN, US_ABS_MAX);
  if (mn > mx) { int t = mn; mn = mx; mx = t; }
  if (mx - mn < 10) mx = mn + 10;      // evite une course nulle

  limitMin[n] = mn;
  limitMax[n] = mx;
  saveLimits();

  servoUs[n]    = constrain(servoUs[n],    (float)mn, (float)mx);
  jerkTarget[n] = constrain(jerkTarget[n], (float)mn, (float)mx);
  writeServo(n, servoUs[n]);
}

// --- /set_limit_min [servo] et /set_limit_max [servo] ---
// Apprentissage par demonstration : on amene l'axe a la position voulue,
// puis on capture sa largeur d'impulsion courante comme borne.
void captureLimit(int* args, uint8_t count, bool estMin) {
  int n = (count >= 1) ? args[0] - 1 : 0;
  if (n < 0 || n >= NSERVOS) { Serial1.println("[limit] servo inconnu"); return; }

  int us = (int)lroundf(lastWritten[n]);

  if (estMin) {
    if (us >= limitMax[n]) { Serial1.println("[limit] position >= max, ignore"); return; }
    limitMin[n] = us;
  } else {
    if (us <= limitMin[n]) { Serial1.println("[limit] position <= min, ignore"); return; }
    limitMax[n] = us;
  }

  saveLimits();
  Serial1.print("[limit] servo"); Serial1.print(n + 1);
  Serial1.print(estMin ? " min=" : " max="); Serial1.println(us);
}

// --- /reset_limit [servo] : rouvre la course complete ---
// Sans argument, les deux axes sont remis au maximum.
void cmdResetLimit(int* args, uint8_t count) {
  int deb = 0, fin = NSERVOS - 1;
  if (count >= 1) {
    int n = args[0] - 1;
    if (n < 0 || n >= NSERVOS) { Serial1.println("[limit] servo inconnu"); return; }
    deb = fin = n;
  }

  for (int i = deb; i <= fin; i++) {
    limitMin[i] = US_ABS_MIN;
    limitMax[i] = US_ABS_MAX;
  }
  saveLimits();

  Serial1.print("[limit] remises au maximum : ");
  Serial1.print(US_ABS_MIN); Serial1.print(" / "); Serial1.println(US_ABS_MAX);
}

void cmdSetLimitMin(int* args, uint8_t count) { captureLimit(args, count, true); }
void cmdSetLimitMax(int* args, uint8_t count) { captureLimit(args, count, false); }

// ============================================================
// ====  LIMITES DE MODE / OFFSET / VREF / CELLULES  ==========
// ============================================================

// --- /limit_min_modeN [servo] et /limit_max_modeN [servo] ---
// Apprentissage par demonstration, comme /set_limit_min : on amene l'axe
// a la position voulue puis on capture sa largeur d'impulsion courante.
// Ces bornes s'appliquent EN PLUS des limites dures.
void captureModeLimit(int* args, uint8_t count, int mode, bool estMin) {
  int m = mode - 1;
  int n = (count >= 1) ? args[0] - 1 : 0;
  if (m < 0 || m > 1) return;
  if (n < 0 || n >= NSERVOS) { Serial1.println("[limit] servo inconnu"); return; }

  int us = (int)lroundf(lastWritten[n]);

  if (estMin) {
    if (us >= modeMax[m][n]) { Serial1.println("[limit] position >= max du mode, ignore"); return; }
    modeMin[m][n] = us;
  } else {
    if (us <= modeMin[m][n]) { Serial1.println("[limit] position <= min du mode, ignore"); return; }
    modeMax[m][n] = us;
  }

  saveLimits();
  Serial1.print("[limit] servo"); Serial1.print(n + 1);
  Serial1.print(" mode"); Serial1.print(mode);
  Serial1.print(estMin ? " min=" : " max="); Serial1.println(us);
}

void cmdLimitMinMode1(int* a, uint8_t n) { captureModeLimit(a, n, 1, true);  }
void cmdLimitMaxMode1(int* a, uint8_t n) { captureModeLimit(a, n, 1, false); }
void cmdLimitMinMode2(int* a, uint8_t n) { captureModeLimit(a, n, 2, true);  }
void cmdLimitMaxMode2(int* a, uint8_t n) { captureModeLimit(a, n, 2, false); }

// --- /reset_limit_modeN [servo] : sans argument, tous les axes ---
void resetModeLimit(int* args, uint8_t count, int mode) {
  int m = mode - 1;
  if (m < 0 || m > 1) return;

  int deb = 0, fin = NSERVOS - 1;
  if (count >= 1) {
    int n = args[0] - 1;
    if (n < 0 || n >= NSERVOS) { Serial1.println("[limit] servo inconnu"); return; }
    deb = fin = n;
  }

  for (int i = deb; i <= fin; i++) { modeMin[m][i] = US_ABS_MIN; modeMax[m][i] = US_ABS_MAX; }
  saveLimits();
  Serial1.print("[limit] mode"); Serial1.print(mode);
  Serial1.println(" remis au maximum");
}

void cmdResetLimitMode1(int* a, uint8_t n) { resetModeLimit(a, n, 1); }
void cmdResetLimitMode2(int* a, uint8_t n) { resetModeLimit(a, n, 2); }

// --- /offset_plus [servo] et /offset_moins [servo] ---
// Chaque message decale la sortie physique d'un cran, sans toucher a la
// plage logique : sert a amener mecaniquement le neutre sur 1500 us.
void reglerOffset(int* args, uint8_t count, float delta) {
  int n = (count >= 1) ? args[0] - 1 : 0;
  if (n < 0 || n >= NSERVOS) { Serial1.println("[offset] servo inconnu"); return; }

  servoOffset[n] = constrain(servoOffset[n] + delta, -OFFSET_LIMITE, OFFSET_LIMITE);
  saveLimits();
  writeServo(n, servoUs[n]);        // applique immediatement

  Serial1.print("[offset] servo"); Serial1.print(n + 1);
  Serial1.print(" = "); Serial1.println(servoOffset[n], 1);
}

void cmdOffsetPlus(int* a, uint8_t n)  { reglerOffset(a, n, +OFFSET_STEP); }
void cmdOffsetMoins(int* a, uint8_t n) { reglerOffset(a, n, -OFFSET_STEP); }

// --- /vref <tension> : reference analogique du convertisseur ---
// Se calcule par regle de trois : vref x (tension reelle / tension lue).
void cmdVref(float* a, uint8_t n) {
  if (n < 1) return;
  float v = a[0];
  if (v < 2.5f || v > 4.0f) { Serial1.println("[vref] hors plage 2.5 - 4.0"); return; }
  batAdcRef = v;
  saveLimits();
  Serial1.print("[vref] "); Serial1.println(batAdcRef, 3);
}

// --- /cell <1..6> : nombre de cellules de la batterie ---
// Seule la courbe de decharge en depend : les resistances du pont sont
// une donnee materielle et restent des constantes en tete de fichier.
void cmdCell(int* a, uint8_t n) {
  if (n < 1) return;
  int c = a[0];
  if (c < 1 || c > 6) { Serial1.println("[cell] hors plage 1 - 6"); return; }
  batCells = (uint8_t)c;
  saveLimits();
  Serial1.print("[cell] "); Serial1.print(batCells);
  Serial1.print("S, pleine charge = "); Serial1.print(batSeuil(20) * BAT_DIVIDER, 2);
  Serial1.println(" V sur l'entree analogique");
}

// --- /bat_info : diagnostic de la chaine de mesure batterie ---
// Affiche la valeur brute du convertisseur et la tension reellement
// presente sur la broche, avant toute mise a l'echelle.
void cmdBatInfo(int* a, uint8_t n) {
  int raw = analogRead(BAT_PIN);
  float vPin = (raw / BAT_ADC_MAX) * batAdcRef;

  Serial1.print("[bat] brut=");      Serial1.print(raw);
  Serial1.print("/4095  broche=");   Serial1.print(vPin, 3);
  Serial1.print(" V  batterie=");    Serial1.print(vPin / BAT_DIVIDER, 2);
  Serial1.print(" V  soit ");        Serial1.print(batteryPercent());
  Serial1.println(" %");
  Serial1.print("      config: ");   Serial1.print(batCells);
  Serial1.print("S  R=");            Serial1.print(BAT_R_HAUT, 0);
  Serial1.print("k/");               Serial1.print(BAT_R_BAS, 0);
  Serial1.print("k  rapport=");      Serial1.print(BAT_DIVIDER, 3);
  Serial1.print("  vref=");          Serial1.println(batAdcRef, 3);
}

void cmdGetLimit(int* args, uint8_t count) {
  for (int i = 0; i < NSERVOS; i++) {
    Serial1.print("[limit] servo"); Serial1.print(i + 1);
    Serial1.print(" min="); Serial1.print(limitMin[i]);
    Serial1.print(" max="); Serial1.println(limitMax[i]);
  }
}

// --- /rec 1 : enregistre / /rec 0 : arrete et sauvegarde ---
void cmdRec(int* args, uint8_t count) {
  if (count < 1) return;

  if (args[0] != 0) {
    servoMode     = MODE_DIRECT;
    seqLength     = 0;
    seqEventCount = 0;
    recording     = true;
    lastServoUpdate = millis();
    Serial1.print("[rec] enregistrement, max ");
    Serial1.print(SEQ_MAX_FRAMES / (float)SEQ_RATE_HZ, 0);
    Serial1.println(" s");
  } else {
    if (!recording) return;
    recording = false;
    finishRecording();
  }
}

// --- /play 1 [vitesse %] : boucle / /play 0 : arret ---
void cmdPlay(int* args, uint8_t count) {
  if (count < 1) return;

  if (args[0] != 0) {
    if (seqLength < 2) { Serial1.println("[play] aucune sequence"); return; }
    if (recording) { recording = false; finishRecording(); }

    if (count >= 2) playSpeed = constrain(args[1], 10, 400);
    playLoop = (count >= 3) ? (args[2] != 0) : true;

    computeLoopPoints();
    playPos   = 0.0f;
    evIdx     = 0;
    stopAtEnd = false;
    servoMode = MODE_REPLAY;
    lastServoUpdate = millis();

    Serial1.print(playLoop ? "[play] boucle" : "[play] lecture unique");
    Serial1.print(", vitesse "); Serial1.print(playSpeed); Serial1.println(" %");
  } else {
    if (servoMode == MODE_REPLAY) servoMode = MODE_DIRECT;
    stopAtEnd = false;
    Serial1.println("[play] arret immediat");
  }
}

// --- /play_end : termine le tour en cours puis s'arrete ---
void cmdPlayEnd(int* args, uint8_t count) {
  if (servoMode != MODE_REPLAY) { Serial1.println("[play] pas en lecture"); return; }
  stopAtEnd = true;
  Serial1.println("[play] arret programme en fin de sequence");
}

void cmdSeqSave(int* args, uint8_t count) {
  saveSequence();
}

void cmdSeqClear(int* args, uint8_t count) {
  recording     = false;
  seqLength     = 0;
  seqLoopLen    = 0;
  seqEventCount = 0;
  evIdx         = 0;
  if (servoMode == MODE_REPLAY) servoMode = MODE_DIRECT;
  if (fsReady && seqFS.exists(SEQ_FILE)) seqFS.remove(SEQ_FILE);
  Serial1.println("[seq] effacee");
}

void cmdSeqInfo(int* args, uint8_t count) {
  Serial1.print("[seq] duree=");
  Serial1.print(seqLength / (float)SEQ_RATE_HZ, 1);
  Serial1.print(" s  trames="); Serial1.print(seqLength);
  Serial1.print("/"); Serial1.print(SEQ_MAX_FRAMES);
  Serial1.print("  ev="); Serial1.print(seqEventCount);
  Serial1.print("/"); Serial1.print(SEQ_MAX_EVENTS);
  Serial1.print("  rec="); Serial1.print(recording);
  Serial1.print("  mode="); Serial1.println(servoMode);
}


// ====== DISPATCH ======
void processData() {
  if (!newMessage) return;

  bool handled = false;

  for (uint8_t i = 0; i < COMMAND_COUNT; i++) {
    if (strcmp(command, commandTable[i].name) == 0) {

      switch (commandTable[i].type) {
        case ARG_INT:
          commandTable[i].intHandler(intArgs, argCount);
          break;
        case ARG_FLOAT:
          commandTable[i].floatHandler(floatArgs, argCount);
          break;
        case ARG_STRING:
          commandTable[i].stringHandler(stringArgs, argCount);
          break;
      }

      handled = true;
      break;
    }
  }

  if (!handled) {
    Serial1.print("Commande inconnue: ");
    Serial1.println(command);
  }

  newMessage = false;
}
