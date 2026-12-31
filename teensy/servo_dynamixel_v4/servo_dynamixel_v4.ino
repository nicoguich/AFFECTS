// ============================================================
//  Servo oscillant (inverse) + 2 Dynamixel AX-12A — NON-BLOQUANT
//  Mode roue permanent. Confirmation + retry sur start/stop.
//  Detection d'arrivee basee sur distance reelle parcourue
//  (plus robuste que la verification de zone/cible directe).
//  SN74HC241DWR | Teensy 4.0 | TX4(17)/RX4(16) | DIR : pin 15
// ============================================================

#include "SampleIncludes.h"
#include <Audio.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <SerialFlash.h>
#include <Adafruit_NeoPixel.h>
#include <EEPROM.h>
#include <LittleFS.h>
#include <math.h>

// ====== CONFIG SERIE ======
const uint8_t MAX_ARGS = 8;
const uint8_t MAX_CMD_LEN = 16;
char lineBuffer[64];
uint8_t bufferIndex = 0;

enum ArgType { ARG_INT, ARG_FLOAT, ARG_STRING };

char command[MAX_CMD_LEN];
int   intArgs[MAX_ARGS];
float floatArgs[MAX_ARGS];
char* stringArgs[MAX_ARGS];
uint8_t argCount = 0;
ArgType currentArgType;
bool newMessage = false;

// ====== DYNAMIXEL — CONFIG (deplace avant toute fonction) ======
#define DIR_PIN   15
#define DXL_BAUD  57600UL
#define ID_GAUCHE  2u
#define ID_DROITE  1u

// Duree d'un 1/4 de tour a vitesse max, mesuree empiriquement (~265ms).
// C'est le SEUL parametre qui determine l'amplitude du mouvement :
// aucune lecture de position n'est faite pendant la rotation.
// A reajuster si la vitesse (DXL_SPEED) ou la charge mecanique change.
#define QUARTER_TURN_MS    265
#define DXL_SPEED          1023

#define CMD_RETRY_TIMEOUT_MS 150

#define AX_CW_LIMIT        0x06
#define AX_CCW_LIMIT       0x08
#define AX_TORQUE_ENABLE   0x18
#define AX_GOAL_POS_L      0x1E
#define AX_MOVING_SPEED_L  0x20
#define AX_PRESENT_POS_L   0x24
#define AX_MOVING          0x2E

bool reversed = false;

// Activation des Dynamixel : si false, le servo oscille seul et les
// roues ne bougent pas. Pilotable par /dynamixel <0|1> ou /roues <0|1>.
// INACTIF au demarrage : le robot ne se deplace donc pas tant qu'on ne
// l'a pas autorise explicitement.
bool rouesActives = false;

// Positions cles de recalage (mode position)
const int TARGETS[4] = {50, 360, 670, 975};

// Zone morte du potentiometre : plateau de valeurs corrompues mais
// stables observe lors du franchissement 1023/0. Une position lue
// dans cette plage n'est PAS fiable pour choisir une cible.
#define DEADZONE_MIN  580
#define DEADZONE_MAX  850

bool inDeadZone(int raw) {
  return (raw >= DEADZONE_MIN && raw <= DEADZONE_MAX);
}

// Cible cle la plus proche d'une position brute (distance circulaire)
int nearestTarget(int raw) {
  int best = TARGETS[0];
  int bestDist = 99999;
  for (int i = 0; i < 4; i++) {
    int d = abs(raw - TARGETS[i]);
    int dWrapped = 1024 - d;
    int dist = (d < dWrapped) ? d : dWrapped;
    if (dist < bestDist) { bestDist = dist; best = TARGETS[i]; }
  }
  return best;
}

// Zone morte du potentiometre : plateau de valeurs stables mais
// corrompues, observe lors du franchissement 1023/0 (mesure ~600-830).
// Une position lue dans cette plage n'est PAS exploitable.

#define NUDGE_STEP_MS      120    // duree d'une impulsion de degagement
#define NUDGE_MAX_TRIES    6      // nb max d'impulsions avant abandon
#define HOMING_TIMEOUT_MS  2500   // attente max de l'arrivee en mode position





// ============================================================
// MACHINE A ETATS — definie ICI, avant TOUTE fonction (y compris
// writeServo juste en dessous), pour eviter les problemes de
// prototype auto-genere par l'IDE Arduino.
// ============================================================
enum SideState { S_IDLE, S_STARTING, S_ROTATING, S_STOPPING_OK };

struct WheelSide {
  uint8_t   id;
  SideState state;
  uint32_t  moveStart;
  uint32_t  cmdAttemptStart;
  bool      mirror;   // sens de base fixe (gauche/droite opposes)
};

// gauche.mirror=true, droite.mirror=false : sens opposes par defaut.
// /reverse inverse le sens GLOBAL tout en conservant cette relation miroir.
WheelSide gauche = {ID_GAUCHE, S_IDLE, 0, 0, true};
WheelSide droite  = {ID_DROITE,  S_IDLE, 0, 0, false};

// ============================================================
// PROTOTYPES EXPLICITES — indispensables car l'IDE Arduino
// auto-genere ses propres prototypes AVANT la definition de
// WheelSide, ce qui provoque des erreurs "redeclared as
// different kind of entity". Les declarer nous-memes ici, apres
// le struct, resout le probleme.
// ============================================================
bool sideReversed(WheelSide& s);
void startQuarterTurn(WheelSide& s);
void updateSide(WheelSide& s);
void homeToNearestTarget(WheelSide& s);
void homeAllWheels();

// Sens de rotation EFFECTIF pour ce cote (XOR entre le sens global
// /reverse et le miroir fixe gauche/droite)
bool sideReversed(WheelSide& s) {
  return reversed != s.mirror;
}


// =====================================================================
// ====================   MESURE BATTERIE LIPO   =======================
// =====================================================================
// ---------------------------------------------------------------------
//  A REGLER SELON LE ROBOT : 1 pour une batterie 1S, 2 pour une 2S.
// ---------------------------------------------------------------------
#define BATTERY_CELLS   2
// ---------------------------------------------------------------------

// Pont diviseur : R_HAUT entre V+ et A0, R_BAS entre A0 et GND.
#if BATTERY_CELLS == 1
  const float BAT_R_HAUT = 10.0f;      // 1S : 10k cote +
  const float BAT_R_BAS  = 28.0f;      // 1S : 28k cote masse
#else
  const float BAT_R_HAUT = 68.0f;      // 2S : 68k cote +
  const float BAT_R_BAS  = 28.0f;      // 2S : 28k cote masse
#endif

#define BAT_PIN            A0          // broche 14 -- A CONFIRMER
const float BAT_DIVIDER  = BAT_R_BAS / (BAT_R_HAUT + BAT_R_BAS);
const float BAT_ADC_REF  = 3.45f;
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

float batSeuil(int i) { return BAT_CURVE_CELL[i] * (float)BATTERY_CELLS; }

void updateBattery(bool force) {
  int raw = analogRead(BAT_PIN);
  float v = (raw / BAT_ADC_MAX) * BAT_ADC_REF / BAT_DIVIDER;

  if (batFirstRead || force) {
    batVoltage   = v;
    batFirstRead = false;
  } else {
    // Filtrage lent : le servo et les Dynamixel provoquent des chutes de
    // tension breves qui feraient sauter la jauge a chaque mouvement.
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

  // Trame remontee vers la Raspberry, au meme format que les autres robots
  Serial1.print("/bat ");
  Serial1.print(batteryPercent());
  Serial1.print(" ");
  Serial1.println(batVoltage, 2);
  Serial.println(batVoltage);
}

// ============================================================
// ======================  AUDIO  =============================
// ============================================================
const int waveformTypes[] = {
  WAVEFORM_SINE,
  WAVEFORM_SAWTOOTH,
  WAVEFORM_BANDLIMIT_SAWTOOTH,
  WAVEFORM_SAWTOOTH_REVERSE,
  WAVEFORM_BANDLIMIT_SAWTOOTH_REVERSE,
  WAVEFORM_SQUARE,
  WAVEFORM_BANDLIMIT_SQUARE,
  WAVEFORM_TRIANGLE,
  WAVEFORM_TRIANGLE_VARIABLE,
  WAVEFORM_ARBITRARY,
  WAVEFORM_PULSE,
  WAVEFORM_BANDLIMIT_PULSE,
  WAVEFORM_SAMPLE_HOLD
};
const int waveformCount = sizeof(waveformTypes) / sizeof(int);

AudioSynthWaveformSine      sine1;
AudioSynthWaveformSine      sine2;
AudioPlayMemory             playMem1;
AudioPlayMemory             playMem2;
AudioMixer4                 mixer3;
AudioSynthWaveformModulated waveformMod1;
AudioEffectGranular         granular1;
AudioFilterBiquad           biquad1;
AudioEffectEnvelope         envelope1;
AudioMixer4                 mixer1;
AudioEffectFreeverb         freeverb1;
AudioMixer4                 mixer2;
AudioAmplifier              amp1;
AudioOutputI2S              i2s1;
AudioConnection  patchCord1(sine1, 0, waveformMod1, 0);
AudioConnection  patchCord2(sine2, 0, waveformMod1, 1);
AudioConnection  patchCord3(playMem1, 0, mixer1, 0);
AudioConnection  patchCord4(playMem1, 0, mixer3, 1);
AudioConnection  patchCord5(playMem2, 0, mixer1, 1);
AudioConnection  patchCord6(playMem2, 0, mixer3, 0);
AudioConnection  patchCord7(mixer3, granular1);
AudioConnection  patchCord8(waveformMod1, biquad1);
AudioConnection  patchCord9(granular1, 0, mixer1, 3);
AudioConnection  patchCord10(biquad1, envelope1);
AudioConnection  patchCord11(envelope1, 0, mixer1, 2);
AudioConnection  patchCord12(mixer1, freeverb1);
AudioConnection  patchCord13(mixer1, 0, mixer2, 1);
AudioConnection  patchCord14(freeverb1, 0, mixer2, 0);
AudioConnection  patchCord15(mixer2, amp1);
AudioConnection  patchCord16(amp1, 0, i2s1, 0);
AudioConnection  patchCord17(amp1, 0, i2s1, 1);
AudioAnalyzePeak peak1;
AudioConnection  patchCord18(amp1, 0, peak1, 0);
AudioControlSGTL5000        sgtl5000_1;

#define GRANULAR_MEMORY_SIZE 4096
DMAMEM int16_t granularMemory[GRANULAR_MEMORY_SIZE];

int current_waveform = 0;
extern const int16_t myWaveform[256];

struct SampleEntry {
  const char* name;
  const unsigned int* data;
};

#define SAMPLE(name) { #name, AudioSample##name },
SampleEntry samples[] = {
#include "SampleList.h"
};
#undef SAMPLE
const int sampleCount = sizeof(samples) / sizeof(SampleEntry);


// ============================================================
// ======================   LED   =============================
// ============================================================
#define PIN_led    23
#define NUMPIXELS   4
Adafruit_NeoPixel pixels(NUMPIXELS, PIN_led, NEO_GRB + NEO_KHZ800);


// ============================================================
// ==============  MODES DE MOUVEMENT  ========================
// ============================================================
// Le servo est desormais pilote en PWM MATERIEL : pixels.show()
// coupe les interruptions le temps de sa trame, ce qui deformait
// la largeur d'impulsion produite par la bibliotheque Servo.
#define SERVO1_PIN     2
const int   SERVO_US_MIN  = 544;
const int   SERVO_US_MAX  = 2400;
const float SERVO_PWM_HZ  = 50.0f;
const int   SERVO_PWM_RES = 15;
const float SERVO_PWM_FS  = 32768.0f;
const float SERVO_US_PERIOD = 1000000.0f / SERVO_PWM_HZ;
const uint32_t SERVO_PERIOD_MS = 20;

enum ServoMode : uint8_t {
  MODE_DIRECT  = 0,
  MODE_CALME   = 1,
  MODE_NERVEUX = 2,
  MODE_REPLAY  = 3
};

uint8_t servoMode    = MODE_DIRECT;
uint8_t intensite    = 50;      // vitesse en mode 1, nervosite en mode 2
uint8_t amplitudePct = 100;

float    servo1Angle = 90.0f;
uint32_t lastServoUpdate = 0;

float    phA = 0, phB = 0, phC = 0;
float    driftTarget = 0, driftValue = 0;
uint32_t nextDriftTime = 0;
float    calmeJoin = 0;
bool     calmeJoinInit = false;

float    jerkTarget = 90.0f;
float    tremor = 0.0f;
uint32_t nextJerkTime = 0;


// ============================================================
// ==================   SEQUENCEUR   ==========================
// ============================================================
// Piste servo : 1 octet par trame a 50 Hz. Les LED et les samples
// sont des evenements ponctuels, horodates en numero de trame.
#define SEQ_MAX_SAMPLES   30000        // 600 s = 10 minutes
#define SEQ_RATE_HZ       50
#define SEQ_FILE          "seq1.bin"
#define SEQ_MAGIC         0x53514431UL  // "SQD1"
#define FLASH_FS_SIZE     (512 * 1024)

DMAMEM uint8_t seqBuf[SEQ_MAX_SAMPLES];

#define SEQ_MAX_EVENTS  3000
#define EV_LED      1
#define EV_SAMPLE1  2
#define EV_SAMPLE2  3

struct SeqEvent {
  uint32_t frame;
  uint8_t  type;
  uint8_t  a, b, c;
};

DMAMEM SeqEvent seqEvents[SEQ_MAX_EVENTS];
uint32_t seqEventCount = 0;
uint32_t evIdx         = 0;

LittleFS_Program seqFS;
bool     fsReady    = false;
uint32_t seqLength  = 0;
bool     recording  = false;
float    playPos    = 0.0f;
uint16_t playSpeed  = 100;
bool     playLoop   = true;
bool     stopAtEnd  = false;
uint32_t seqLoopLen = 0;
uint16_t seqCross   = 0;
const uint16_t SEQ_CROSS_MAX = 25;


// ====== SERVO OSCILLANT ======
uint32_t temps = 0;
boolean  marche = false;
// ============================================================
// ==============  TRANSITION ENTRE LES MODES  ================
// ============================================================
// Passer d'un mode a l'autre d'un seul coup est brutal. Pendant la
// transition, la sortie est un fondu entre la source precedente et
// le generateur du nouveau mode.
//   - si on venait de /marche, la source reste VIVANTE : l'oscillation
//     continue de tourner et s'estompe progressivement ;
//   - sinon la source est la position FIGEE au moment du changement,
//     et le nouveau mouvement grandit depuis cet arret.
// Duree reglable par /transition, 5 s par defaut, 0 = instantane.
uint32_t transitionMs     = 5000;

// Position visee par le mode 0 : le mode direct ramene toujours le servo
// au repos, quelle que soit la position atteinte par le mode precedent.
// La valeur reste soumise aux limites, donc elle est recadree si 90 est
// en dehors de la plage reglee.
const float ANGLE_REPOS = 90.0f;

bool     transitionActive = false;
bool     transitionDeMarche = false;
bool     transitionVersDirect = false;   // fondu de sortie vers le mode 0
uint32_t transitionStart  = 0;
float    transitionFrom   = 90;    // position figee au changement
float    marcheAngle      = 90;    // position produite par /marche

void demarrerTransition(float depuis, bool venaitDeMarche) {
  if (transitionMs == 0) { transitionActive = false; return; }
  transitionFrom      = depuis;
  transitionDeMarche  = venaitDeMarche;
  transitionStart      = millis();
  transitionActive     = true;
  transitionVersDirect = false;
  Serial.print("[mode] transition de ");
  Serial.print(transitionMs / 1000.0f, 1); Serial.println(" s");
}

int      angle_min = 90, angle_max = 90;   // utilises par /marche uniquement
boolean  cote_gauche = false;
uint32_t vitesse = 0;

// ====== LIMITES D'ANGLE + EEPROM ======
// Bornes dures appliquees a l'angle LOGIQUE, donc communes a /servo1,
// /marche et a la detection triggerServoSide.
int16_t limitMin = 0;
int16_t limitMax = 180;
float   lastWritten = 90;      // dernier angle logique reellement applique

#define EE_ADDR   0
#define EE_MAGIC  0xC3A1
struct ServoSettings {
  uint16_t magic;
  int16_t  minAngle;
  int16_t  maxAngle;
};

void loadLimits() {
  ServoSettings st;
  EEPROM.get(EE_ADDR, st);

  if (st.magic != EE_MAGIC || st.minAngle < 0 || st.maxAngle > 180 ||
      st.minAngle >= st.maxAngle) {
    limitMin = 0;
    limitMax = 180;
    saveLimits();
    Serial.println("[EEPROM] limites par defaut (0 / 180)");
    return;
  }

  limitMin = st.minAngle;
  limitMax = st.maxAngle;
  Serial.print("[EEPROM] limites chargees : ");
  Serial.print(limitMin); Serial.print(" / "); Serial.println(limitMax);
}

void saveLimits() {
  ServoSettings cur;
  EEPROM.get(EE_ADDR, cur);

  // n'ecrit que si quelque chose a change, pour preserver la flash
  if (cur.magic == EE_MAGIC && cur.minAngle == limitMin && cur.maxAngle == limitMax) return;

  ServoSettings st;
  st.magic    = EE_MAGIC;
  st.minAngle = limitMin;
  st.maxAngle = limitMax;
  EEPROM.put(EE_ADDR, st);

  Serial.print("[EEPROM] limites sauvegardees : ");
  Serial.print(limitMin); Serial.print(" / "); Serial.println(limitMax);
}

void triggerServoSide(int angle);

// Ecrit le servo en sens INVERSE : la logique de detection
// (deadband, triggerServoSide) continue d'utiliser l'angle
// LOGIQUE d'origine, seule la commande physique est inversee.
// Point d'ecriture UNIQUE : les limites s'appliquent partout, et le
// declenchement des roues est evalue a chaque ecriture — donc aussi
// depuis les modes automatiques et la relecture de sequence.
void writeServo(float logicalAngle) {
  if (logicalAngle < limitMin) logicalAngle = limitMin;
  if (logicalAngle > limitMax) logicalAngle = limitMax;
  lastWritten = logicalAngle;

  float physicalAngle = 180.0f - logicalAngle;
  float us = SERVO_US_MIN + (physicalAngle / 180.0f) * (SERVO_US_MAX - SERVO_US_MIN);
  int duty = (int)(us * (SERVO_PWM_FS / SERVO_US_PERIOD) + 0.5f);
  analogWrite(SERVO1_PIN, constrain(duty, 0, (int)SERVO_PWM_FS - 1));

  triggerServoSide((int)lroundf(logicalAngle));
}

#define DEADBAND        10
#define DEADBAND_HIGH   (90 + DEADBAND)
#define DEADBAND_LOW    (90 - DEADBAND)
bool gaucheArmed = true;
bool droiteArmed = true;

// ============================================================
// ====== DRIVER DYNAMIXEL (bas niveau) ======
// ============================================================
uint8_t dxlChecksum(uint8_t id, uint8_t len, uint8_t* data, uint8_t dlen) {
  uint16_t sum = id + len;
  for (uint8_t i = 0; i < dlen; i++) sum += data[i];
  return (~sum) & 0xFF;
}

void sendRaw(uint8_t* pkt, uint8_t len) {
  while (Serial4.available()) Serial4.read();
  digitalWrite(DIR_PIN, HIGH);
  Serial4.write(pkt, len);
  Serial4.flush();
  digitalWrite(DIR_PIN, LOW);
}

int dxlReceive(uint8_t* buf, uint8_t n, uint16_t tms = 15) {
  uint32_t t = millis();
  uint8_t idx = 0;
  while (idx < n && millis() - t < tms) {
    if (Serial4.available()) buf[idx++] = Serial4.read();
  }
  return (idx == n) ? n : -1;
}

int16_t readWord(uint8_t id, uint8_t reg) {
  uint8_t data[] = {0x02, reg, 0x02};
  uint8_t cs = dxlChecksum(id, 4, data, 3);
  uint8_t pkt[] = {0xFF, 0xFF, id, 4, 0x02, reg, 0x02, cs};
  sendRaw(pkt, 8);
  uint8_t r[8];
  int n = dxlReceive(r, 8);
  if (n != 8 || r[0] != 0xFF || r[3] != 0x04 || r[4] != 0x00) return -1;
  return r[5] | (r[6] << 8);
}

int16_t readByte(uint8_t id, uint8_t reg) {
  uint8_t data[] = {0x02, reg, 0x01};
  uint8_t cs = dxlChecksum(id, 4, data, 3);
  uint8_t pkt[] = {0xFF, 0xFF, id, 4, 0x02, reg, 0x01, cs};
  sendRaw(pkt, 8);
  uint8_t r[7];
  int n = dxlReceive(r, 7);
  if (n != 7 || r[0] != 0xFF || r[3] != 0x03 || r[4] != 0x00) return -1;
  return r[5];
}

bool writeWord(uint8_t id, uint8_t reg, uint16_t val) {
  uint8_t lo = val & 0xFF, hi = val >> 8;
  uint8_t data[] = {0x03, reg, lo, hi};
  uint8_t cs = dxlChecksum(id, 5, data, 4);
  uint8_t pkt[] = {0xFF, 0xFF, id, 5, 0x03, reg, lo, hi, cs};
  sendRaw(pkt, 9);
  uint8_t r[6];
  int n = dxlReceive(r, 6);
  return (n == 6 && r[0] == 0xFF && r[2] == id && r[4] == 0x00);
}

bool writeByte(uint8_t id, uint8_t reg, uint8_t val) {
  uint8_t data[] = {0x03, reg, val};
  uint8_t cs = dxlChecksum(id, 4, data, 3);
  uint8_t pkt[] = {0xFF, 0xFF, id, 4, 0x03, reg, val, cs};
  sendRaw(pkt, 8);
  uint8_t r[6];
  int n = dxlReceive(r, 6);
  return (n == 6 && r[0] == 0xFF && r[2] == id && r[4] == 0x00);
}

// Reessaie une ecriture (byte) jusqu'a confirmation, borne dans le temps.
// Utilise uniquement pour les changements de mode (rares), acceptable
// d'attendre quelques ms ici pour garantir la fiabilite.
void reliableWriteByte(uint8_t id, uint8_t reg, uint8_t val) {
  for (int i = 0; i < 5; i++) {
    if (writeByte(id, reg, val)) return;
    delay(10);
  }
  Serial.print("ID"); Serial.print(id);
  Serial.print(" ECHEC ecriture (byte) registre 0x"); Serial.println(reg, HEX);
}

void reliableWriteWord(uint8_t id, uint8_t reg, uint16_t val) {
  for (int i = 0; i < 5; i++) {
    if (writeWord(id, reg, val)) return;
    delay(10);
  }
  Serial.print("ID"); Serial.print(id);
  Serial.print(" ECHEC ecriture (word) registre 0x"); Serial.println(reg, HEX);
}

bool dxlPing(uint8_t id) {
  uint8_t data[] = {0x01};
  uint8_t cs = dxlChecksum(id, 2, data, 1);
  uint8_t pkt[] = {0xFF, 0xFF, id, 0x02, 0x01, cs};
  sendRaw(pkt, 6);
  uint8_t r[6];
  int n = dxlReceive(r, 6);
  return (n == 6 && r[0] == 0xFF && r[2] == id && r[4] == 0x00);
}

void setJointMode(uint8_t id) {
  reliableWriteByte(id, AX_TORQUE_ENABLE, 0);
  reliableWriteWord(id, AX_CW_LIMIT,  0);
  reliableWriteWord(id, AX_CCW_LIMIT, 1023);
  reliableWriteByte(id, AX_TORQUE_ENABLE, 1);
}

void setWheelMode(uint8_t id) {
  reliableWriteByte(id, AX_TORQUE_ENABLE, 0);
  reliableWriteWord(id, AX_CW_LIMIT,  0);
  reliableWriteWord(id, AX_CCW_LIMIT, 0);
  reliableWriteByte(id, AX_TORQUE_ENABLE, 1);
}

// ============================================================
// ============================================================
// HOMING : amene le Dynamixel sur la position cle la plus proche.
//
// 1. Lit la position. Si elle est dans la zone morte (valeur stable
//    mais corrompue), envoie de courtes impulsions en mode roue
//    jusqu'a en sortir — sinon le calcul de cible serait fausse.
// 2. Passe en mode position et rejoint la cible la plus proche.
// 3. Repasse en mode roue pour le fonctionnement normal.
//
// Fonction BLOQUANTE : appelee uniquement au demarrage ou sur
// commande explicite, jamais pendant le cycle de mouvement.
// ============================================================
void homeToNearestTarget(WheelSide& s) {
  Serial.print("ID"); Serial.print(s.id); Serial.println(" homing...");

  int16_t raw = -1;
  for (int i = 0; i < 5 && raw < 0; i++) {
    raw = readWord(s.id, AX_PRESENT_POS_L);
    delay(10);
  }

  if (raw < 0) {
    Serial.print("ID"); Serial.print(s.id);
    Serial.println(" homing ABANDONNE : lecture impossible");
    setWheelMode(s.id);
    return;
  }

  // --- Test zone morte + degagement si necessaire ---
  int tries = 0;
  while (inDeadZone(raw) && tries < NUDGE_MAX_TRIES) {
    Serial.print("ID"); Serial.print(s.id);
    Serial.print(" pos="); Serial.print(raw);
    Serial.println(" en ZONE MORTE -> impulsion de degagement");

    setWheelMode(s.id);
    uint16_t nudgeSpeed = sideReversed(s) ? (1024 + DXL_SPEED) : DXL_SPEED;
    writeWord(s.id, AX_MOVING_SPEED_L, nudgeSpeed);
    delay(NUDGE_STEP_MS);
    writeWord(s.id, AX_MOVING_SPEED_L, 0);
    delay(50);

    raw = readWord(s.id, AX_PRESENT_POS_L);
    if (raw < 0) raw = DEADZONE_MIN;   // force une nouvelle tentative
    tries++;
  }

  if (inDeadZone(raw)) {
    Serial.print("ID"); Serial.print(s.id);
    Serial.println(" homing ABANDONNE : toujours en zone morte");
    setWheelMode(s.id);
    return;
  }

  // --- Deplacement vers la cible cle la plus proche (mode position) ---
  int target = nearestTarget(raw);
  Serial.print("ID"); Serial.print(s.id);
  Serial.print(" pos="); Serial.print(raw);
  Serial.print(" -> cible "); Serial.println(target);

  setJointMode(s.id);
  reliableWriteWord(s.id, AX_MOVING_SPEED_L, DXL_SPEED);
  reliableWriteWord(s.id, AX_GOAL_POS_L, target);

  // Attente de l'arrivee (delai de grace avant de croire MOVING=0,
  // le servo met quelques ms a enregistrer la commande)
  uint32_t t0 = millis();
  delay(80);
  while (millis() - t0 < HOMING_TIMEOUT_MS) {
    int moving = readByte(s.id, AX_MOVING);
    if (moving == 0) break;
    delay(20);
  }

  int16_t finalPos = readWord(s.id, AX_PRESENT_POS_L);
  Serial.print("ID"); Serial.print(s.id);
  Serial.print(" homing termine, pos="); Serial.println(finalPos);

  // --- Retour en mode roue ---
  setWheelMode(s.id);
  s.state = S_IDLE;
}


// Recale les deux roues (utilise au demarrage et par la commande /home)
void homeAllWheels() {
  Serial.println("--- Recalage des roues ---");
  homeToNearestTarget(gauche);
  homeToNearestTarget(droite);
  Serial.println("--- Recalage termine ---");
}


void startQuarterTurn(WheelSide& s) {
  s.moveStart       = millis();
  s.cmdAttemptStart = millis();
  s.state = S_STARTING;
}

// ============================================================
// Une iteration non-bloquante de la machine a etats d'un cote.
// ============================================================
void updateSide(WheelSide& s) {
  if (s.state == S_IDLE) return;
  uint32_t now = millis();

  // ---- Confirmation de la commande de DEMARRAGE (avec retry) ----
  if (s.state == S_STARTING) {
    bool r = sideReversed(s);
    uint16_t speedValue = r ? (1024 + DXL_SPEED) : DXL_SPEED;
    bool ok = writeWord(s.id, AX_MOVING_SPEED_L, speedValue);
    if (ok) {
      s.moveStart = now;   // le chrono demarre a la confirmation reelle
      s.state = S_ROTATING;
    } else if (now - s.cmdAttemptStart >= CMD_RETRY_TIMEOUT_MS) {
      Serial.print("ID"); Serial.print(s.id);
      Serial.println(" ATTENTION : commande START non confirmee, on tente quand meme.");
      s.moveStart = now;
      s.state = S_ROTATING;
    }
    // sinon on reessaiera au prochain passage
    return;
  }

  // ---- Rotation : duree fixe, AUCUNE lecture de position ----
  if (s.state == S_ROTATING) {
    if (now - s.moveStart >= QUARTER_TURN_MS) {
      s.cmdAttemptStart = now;
      s.state = S_STOPPING_OK;
      Serial.print("ID"); Serial.print(s.id);
      Serial.print(" rotation terminee ("); Serial.print(QUARTER_TURN_MS);
      Serial.println("ms)");
    }
    return;
  }

  // ---- Confirmation de la commande d'ARRET (avec retry) ----
  if (s.state == S_STOPPING_OK) {
    bool ok = writeWord(s.id, AX_MOVING_SPEED_L, 0);
    if (ok) {
      s.state = S_IDLE;
    } else if (now - s.cmdAttemptStart >= CMD_RETRY_TIMEOUT_MS) {
      Serial.print("ID"); Serial.print(s.id);
      Serial.println(" ATTENTION : commande STOP non confirmee !");
      s.state = S_IDLE;
    }
    // sinon on reessaiera au prochain passage
    return;
  }
}



// ============================================================
// ==========  GENERATEUR DE MOUVEMENT + SEQUENCEUR  ==========
// ============================================================
float rndf(float a, float b) {
  return a + (b - a) * (random(0, 10001) / 10000.0f);
}

float centreAngle() { return (limitMin + limitMax) * 0.5f; }
float demiCourse()  { return ((limitMax - limitMin) * 0.5f) * (amplitudePct / 100.0f); }

void setServoMode(uint8_t m) {
  if (m == servoMode) return;

  demarrerTransition(lastWritten, marche);
  if (!transitionActive) marche = false;

  servoMode = m;

  // on repart de la position courante : pas de saut au changement de mode
  servo1Angle   = lastWritten;
  jerkTarget    = lastWritten;
  driftValue    = 0;
  driftTarget   = 0;
  calmeJoin     = 0;
  calmeJoinInit = false;
  phA = rndf(0, TWO_PI);
  phB = rndf(0, TWO_PI);
  phC = rndf(0, TWO_PI);
  nextDriftTime = millis();
  nextJerkTime  = millis();

  Serial.print("[mode] "); Serial.println(servoMode);
}

// ============================================================
// ======  REPRISE DE MAIN TEMPORAIRE PAR /servo  =============
// ============================================================
// Pendant un mode automatique (1 ou 2) OU pendant /marche, une commande
// /servo prend la main. Des que les /servo cessent pendant servoHoldMs,
// la source precedente reprend la main depuis la position atteinte,
// sans a-coup.
// Ni l'intensite des modes ni les parametres de /marche ne sont touches
// par /servo : la reprise se fait donc a l'identique.
bool     repriseEnAttente = false;
uint8_t  modeAvantServo   = MODE_DIRECT;
bool     marcheAvantServo = false;
uint32_t servoHoldUntil   = 0;
uint32_t servoHoldMs      = 1000;

// Appele par chaque /servo : memorise la source a reprendre et repousse
// l'echeance. La source n'est memorisee qu'une fois, sinon un second
// /servo l'ecraserait par l'etat direct qu'il vient lui-meme d'installer.
void armerRepriseServo() {
  if (!repriseEnAttente) {
    if (servoMode == MODE_CALME || servoMode == MODE_NERVEUX) {
      modeAvantServo   = servoMode;
      marcheAvantServo = false;
      repriseEnAttente = true;
    } else if (marche) {
      marcheAvantServo = true;
      repriseEnAttente = true;
    }
  }
  if (repriseEnAttente) servoHoldUntil = millis() + servoHoldMs;
}

void annulerRepriseServo() { repriseEnAttente = false; }

// Reprise immediate, sans fondu, depuis la position atteinte.
void reprendreModeApresServo() {
  repriseEnAttente = false;

  if (marcheAvantServo) {
    // le va-et-vient repart de la position courante et basculera au
    // prochain intervalle, avec la vitesse et les angles d'origine
    marche      = true;
    marcheAngle = lastWritten;
    cote_gauche = false;
    temps       = millis();
    Serial.println("[servo] reprise de /marche");
    return;
  }

  // meme re-amorcage que setServoMode, mais sans transition
  servoMode     = modeAvantServo;
  servo1Angle   = lastWritten;
  jerkTarget    = lastWritten;
  driftValue    = 0;
  driftTarget   = 0;
  calmeJoin     = 0;
  calmeJoinInit = false;
  phA = rndf(0, TWO_PI);
  phB = rndf(0, TWO_PI);
  phC = rndf(0, TWO_PI);
  nextDriftTime = millis();
  nextJerkTime  = millis();

  Serial.print("[servo] reprise du mode "); Serial.println(servoMode);
}

void updateServoHold() {
  if (!repriseEnAttente) return;

  // un changement de mode explicite, une relecture ou un /marche relance
  // rendent la reprise caduque
  if (servoMode != MODE_DIRECT || marche) { repriseEnAttente = false; return; }

  // comparaison signee : resiste au debordement de millis()
  if ((int32_t)(millis() - servoHoldUntil) < 0) return;
  reprendreModeApresServo();
}

// ---------- MODE 1 : calme, fluide, organique ----------
void updateCalme(float dt) {
  float sp   = intensite / 100.0f;
  // Le terme quartique n'agit qu'en haut de course : le milieu reste
  // quasi inchange, mais le maximum passe de 2.0 a 5.0.
  float sp2  = sp * sp;
  float rate = 0.15f + 1.85f * sp + 3.0f * sp2 * sp2;

  // periodes 11 s / 6.8 s / 32 s : rapports non harmoniques, donc le
  // motif ne se repete jamais de facon perceptible
  phA += dt * rate * (TWO_PI / 11.0f);
  phB += dt * rate * (TWO_PI / 6.8f);
  phC += dt * rate * (TWO_PI / 32.0f);
  if (phA > TWO_PI) phA -= TWO_PI;
  if (phB > TWO_PI) phB -= TWO_PI;
  if (phC > TWO_PI) phC -= TWO_PI;

  float lfo = 0.55f * sinf(phA) + 0.28f * sinf(phB) + 0.17f * sinf(phC);

  uint32_t now = millis();
  if (now >= nextDriftTime) {
    driftTarget   = rndf(-0.45f, 0.45f);
    nextDriftTime = now + (uint32_t)(rndf(2000, 7000) / rate);
  }
  float aDrift = 1.0f - expf(-dt / (2.5f / rate));
  driftValue += (driftTarget - driftValue) * aDrift;

  float x = lfo + driftValue;
  if (x < -1.0f) x = -1.0f;
  if (x >  1.0f) x =  1.0f;

  float target = centreAngle() + demiCourse() * x;

  // raccord anti a-coup : on mesure l'ecart avec la position reelle au
  // premier cycle, puis on le resorbe lentement
  if (!calmeJoinInit) {
    calmeJoin     = servo1Angle - target;
    calmeJoinInit = true;
  }
  calmeJoin *= expf(-dt / (4.0f / rate));
  if (fabsf(calmeJoin) < 0.05f) calmeJoin = 0;
  target += calmeJoin;

  float alpha = 1.0f - expf(-dt / (0.45f / rate));
  servo1Angle += (target - servo1Angle) * alpha;
}

// ---------- MODE 2 : nerveux, soubresauts, a-coups ----------
void updateNerveux(float dt) {
  float nv = intensite / 100.0f;
  uint32_t now = millis();

  if (now >= nextJerkTime) {
    float r = rndf(0, 1);
    if (r < 0.72f) {
      float amp = 0.20f + 0.80f * nv;
      jerkTarget = centreAngle() + demiCourse() * amp * rndf(-1.0f, 1.0f);
    } else if (r < 0.88f) {
      jerkTarget = lastWritten + demiCourse() * 0.15f * rndf(-1.0f, 1.0f);
    } else {
      // suspension : c'est l'alternance saccade / blocage qui rend
      // l'ensemble vivant plutot que mecanique
      jerkTarget = lastWritten;
    }
    float minI = 750.0f - 700.0f * nv;        // 750 ms -> 50 ms
    float maxI = 1900.0f - 1750.0f * nv;      // 1900 ms -> 150 ms
    nextJerkTime = now + (uint32_t)rndf(minI, maxI);
  }

  float alpha = 1.0f - expf(-dt / (0.16f - 0.145f * nv));   // 160 ms -> 15 ms
  servo1Angle += (jerkTarget - servo1Angle) * alpha;

  float trTarget = demiCourse() * 0.05f * nv * rndf(-1.0f, 1.0f);
  tremor += (trTarget - tremor) * 0.5f;
  servo1Angle += tremor * 0.35f;
}

// ---------- Application physique des LED ----------
// La luminosite est integree au RGB plutot que via setBrightness(),
// qui est destructif et degrade les couleurs a l'usage.
void applyLed(uint8_t r, uint8_t g, uint8_t b) {
  for (int i = 0; i < NUMPIXELS; i++) {
    pixels.setPixelColor(i, pixels.Color(r, g, b));
  }
  pixels.show();
}

// ---------- Evenements de sequence ----------
void recordEvent(uint8_t type, uint8_t a, uint8_t b, uint8_t c) {
  if (!recording) return;
  if (seqEventCount >= SEQ_MAX_EVENTS) return;

  uint32_t f = seqLength;

  if (seqEventCount > 0) {
    SeqEvent &last = seqEvents[seqEventCount - 1];
    // un fader OSC envoie des dizaines de messages identiques par
    // seconde : sans ce filtre la liste serait vite saturee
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

void fireEvent(uint32_t idx) {
  if (idx >= seqEventCount) return;
  uint8_t t = seqEvents[idx].type;
  if (t == EV_LED) {
    setLedBase(seqEvents[idx].a, seqEvents[idx].b, seqEvents[idx].c);
  } else if (t == EV_SAMPLE1) {
    if (seqEvents[idx].a < sampleCount) playMem1.play(samples[seqEvents[idx].a].data);
  } else if (t == EV_SAMPLE2) {
    if (seqEvents[idx].a < sampleCount) playMem2.play(samples[seqEvents[idx].a].data);
  }
}

// ---------- Stockage flash ----------
void computeLoopPoints() {
  if (seqLength > (uint32_t)(2 * SEQ_CROSS_MAX)) {
    seqCross   = SEQ_CROSS_MAX;
    seqLoopLen = seqLength - seqCross;
  } else {
    seqCross   = 0;
    seqLoopLen = seqLength;
  }
}

void loadSequence() {
  seqLength     = 0;
  seqEventCount = 0;
  if (!fsReady || !seqFS.exists(SEQ_FILE)) {
    Serial.println("[seq] aucune sequence enregistree");
    return;
  }

  File f = seqFS.open(SEQ_FILE, FILE_READ);
  if (!f) return;

  uint32_t magic = 0, count = 0, evCount = 0;
  f.read(&magic, 4); f.read(&count, 4); f.read(&evCount, 4);

  if (magic != SEQ_MAGIC || count == 0 ||
      count > SEQ_MAX_SAMPLES || evCount > SEQ_MAX_EVENTS) {
    Serial.println("[seq] fichier invalide, ignore");
    f.close();
    return;
  }

  f.read(seqBuf, count);
  if (evCount) f.read((uint8_t*)seqEvents, evCount * sizeof(SeqEvent));
  f.close();

  seqLength     = count;
  seqEventCount = evCount;
  computeLoopPoints();

  Serial.print("[seq] chargee : ");
  Serial.print(seqLength / (float)SEQ_RATE_HZ, 1);
  Serial.print(" s, "); Serial.print(seqEventCount);
  Serial.println(" evenement(s)");
}

void saveSequence() {
  if (!fsReady)       { Serial.println("[seq] pas de FS"); return; }
  if (seqLength == 0) { Serial.println("[seq] rien a sauvegarder"); return; }

  // Les samples resident en flash (PROGMEM) : pendant l'effacement d'un
  // secteur la flash n'est pas lisible, une lecture par l'interruption
  // audio corromprait l'ecriture.
  playMem1.stop();
  playMem2.stop();
  AudioNoInterrupts();
  delay(20);

  if (seqFS.exists(SEQ_FILE)) seqFS.remove(SEQ_FILE);
  File f = seqFS.open(SEQ_FILE, FILE_WRITE);
  if (!f) { AudioInterrupts(); Serial.println("[seq] ouverture impossible"); return; }

  uint32_t magic = SEQ_MAGIC, count = seqLength, evCount = seqEventCount;
  size_t n = 0;
  n += f.write((const uint8_t*)&magic, 4);
  n += f.write((const uint8_t*)&count, 4);
  n += f.write((const uint8_t*)&evCount, 4);

  uint8_t bloc[256];
  for (uint32_t off = 0; off < count; off += sizeof(bloc)) {
    uint32_t k = min((uint32_t)sizeof(bloc), count - off);
    memcpy(bloc, seqBuf + off, k);
    n += f.write(bloc, k);
  }
  if (evCount) {
    const uint8_t* src = (const uint8_t*)seqEvents;
    uint32_t total = evCount * sizeof(SeqEvent);
    for (uint32_t off = 0; off < total; off += sizeof(bloc)) {
      uint32_t k = min((uint32_t)sizeof(bloc), total - off);
      memcpy(bloc, src + off, k);
      n += f.write(bloc, k);
    }
  }
  f.flush();
  f.close();
  AudioInterrupts();

  uint32_t attendu = 12 + count + evCount * sizeof(SeqEvent);
  File v = seqFS.open(SEQ_FILE, FILE_READ);
  uint32_t taille = v ? v.size() : 0;
  if (v) v.close();

  if (n != attendu || taille != attendu) {
    Serial.print("[seq] ECHEC : ecrit="); Serial.print(n);
    Serial.print(" taille="); Serial.print(taille);
    Serial.print(" attendu="); Serial.println(attendu);
    return;
  }

  Serial.print("[seq] sauvegardee : ");
  Serial.print(seqLength / (float)SEQ_RATE_HZ, 1);
  Serial.print(" s, "); Serial.print(taille); Serial.println(" octets");
}

void initSequenceStorage() {
  if (!seqFS.begin(FLASH_FS_SIZE)) {
    Serial.println("[seq] LittleFS indisponible");
    fsReady = false;
    return;
  }
  fsReady = true;
  Serial.println("[seq] LittleFS monte");
  loadSequence();
}

void finishRecording() {
  computeLoopPoints();
  Serial.print("[rec] termine : ");
  Serial.print(seqLength / (float)SEQ_RATE_HZ, 1);
  Serial.println(" s");
  saveSequence();
}

// ---------- Relecture ----------
uint32_t playLen() { return playLoop ? seqLoopLen : seqLength; }

// Fondu de bouclage : le debut de la boucle est mixe avec la matiere
// situee juste apres le point de boucle, donc le raccord est continu.
float seqSampleAt(int32_t i) {
  uint32_t len = playLen();
  if (i < 0) i = 0;
  if ((uint32_t)i >= len) i = len - 1;

  float v = seqBuf[i];
  if (playLoop && seqCross > 0 && i < (int32_t)seqCross) {
    float t = (float)i / (float)seqCross;
    v = v * t + (float)seqBuf[i + seqLoopLen] * (1.0f - t);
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
    fireEvent(evIdx);
    evIdx++;
  }

  int32_t i0 = (int32_t)playPos;
  int32_t i1 = i0 + 1;
  if ((uint32_t)i1 >= len) i1 = playLoop ? 0 : i0;
  float   fr = playPos - (float)i0;

  float target = seqSampleAt(i0) * (1.0f - fr) + seqSampleAt(i1) * fr;

  // lissage : supprime l'escalier du degre entier
  float alpha = 1.0f - expf(-dt / 0.05f);
  servo1Angle += (target - servo1Angle) * alpha;

  if (fini) {
    servoMode = MODE_DIRECT;
    stopAtEnd = false;
    Serial.println("[play] fin de sequence");
  }
}

// ---------- Boucle de mise a jour ----------
// Melange la sortie de /marche et celle du generateur pendant le fondu.
// servo1Angle reste l'etat interne du generateur : seul l'angle ecrit
// est mixe, sinon le fondu se reboucleraiit sur lui-meme.
float sortieAvecTransition() {
  // Fondu SORTANT : le generateur continue de tourner, mais son amplitude
  // se resorbe vers la position figee. Le mouvement s'eteint au lieu de
  // se couper net.
  if (transitionVersDirect) {
    float t = (millis() - transitionStart) / (float)transitionMs;
    if (t >= 1.0f) {
      t = 1.0f;
      transitionVersDirect = false;
      servoMode   = MODE_DIRECT;
      servo1Angle = transitionFrom;
      Serial.println("[mode] 0 (direct), repos atteint");
    }
    return servo1Angle * (1.0f - t) + transitionFrom * t;
  }

  if (!transitionActive) return servo1Angle;

  float t = (millis() - transitionStart) / (float)transitionMs;
  if (t >= 1.0f) {
    t = 1.0f;
    transitionActive = false;
    marche = false;
    Serial.println("[mode] transition terminee");
  }

  // source vivante si on venait de /marche, figee sinon
  float src = transitionDeMarche ? marcheAngle : transitionFrom;
  return src * (1.0f - t) + servo1Angle * t;
}

void updateServo1() {
  if (servoMode == MODE_DIRECT && !recording) return;

  uint32_t now = millis();
  if (now - lastServoUpdate < SERVO_PERIOD_MS) return;
  float dt = (now - lastServoUpdate) / 1000.0f;
  if (dt > 0.2f) dt = 0.2f;
  lastServoUpdate = now;

  if (recording) {
    seqBuf[seqLength++] = (uint8_t)constrain((int)lroundf(servo1Angle), 0, 180);
    if (seqLength >= SEQ_MAX_SAMPLES) {
      recording = false;
      Serial.println("[rec] buffer plein, arret automatique");
      finishRecording();
    }
    return;
  }

  if (servoMode == MODE_CALME)        updateCalme(dt);
  else if (servoMode == MODE_NERVEUX) updateNerveux(dt);
  else if (servoMode == MODE_REPLAY)  updateReplay(dt);
  else return;

  writeServo(sortieAvecTransition());
}

// ============================================================
void triggerServoSide(int angle) {
  if (angle > DEADBAND_HIGH) {
    if (gaucheArmed) {
      if (rouesActives && gauche.state == S_IDLE) startQuarterTurn(gauche);
      gaucheArmed = false;
      Serial.print("Declenche GAUCHE | angle="); Serial.println(angle);
    }
  } else {
    gaucheArmed = true;
  }

  if (angle < DEADBAND_LOW) {
    if (droiteArmed) {
      if (rouesActives && droite.state == S_IDLE) startQuarterTurn(droite);
      droiteArmed = false;
      Serial.print("Declenche DROITE | angle="); Serial.println(angle);
    }
  } else {
    droiteArmed = true;
  }
}

// ============================================================
void setup() {
  Serial.begin(115200);
  Serial1.begin(115200);
  Serial4.begin(DXL_BAUD);
  pinMode(DIR_PIN, OUTPUT);
  digitalWrite(DIR_PIN, LOW);

  pinMode(13, OUTPUT);
  digitalWrite(13, HIGH);
  delay(300);

  Serial.println("Servo (inverse) + Dynamixel v2, ready");

  if (dxlPing(ID_GAUCHE)) Serial.println("ID_GAUCHE detecte");
  else Serial.println("ERREUR : ID_GAUCHE non detecte !");
  if (dxlPing(ID_DROITE)) Serial.println("ID_DROITE detecte");
  else Serial.println("ERREUR : ID_DROITE non detecte !");

  setWheelMode(ID_GAUCHE);
  setWheelMode(ID_DROITE);


  // --- audio ---
  biquad1.setHighpass(0, 200, 0.707);
  AudioMemory(14);
  sgtl5000_1.enable();
  sgtl5000_1.volume(0.6);
  waveformMod1.amplitude(0.6);
  sine1.frequency(20.3);
  sine2.frequency(1.2);
  current_waveform = WAVEFORM_SINE;
  waveformMod1.begin(current_waveform);
  waveformMod1.frequencyModulation(1);
  envelope1.attack(300);
  envelope1.decay(0);
  envelope1.release(200);
  granular1.begin(granularMemory, GRANULAR_MEMORY_SIZE);
  granular1.setSpeed(1.5);
  amp1.gain(1.0);
  freeverb1.roomsize(0.0);
  freeverb1.damping(0.0);
  mixer2.gain(0, 0.0);
  mixer2.gain(1, 1.0);

  // --- led ---
  pixels.begin();
  pixels.clear();
  pixels.show();

  // --- servo en PWM materiel ---
  analogWriteResolution(SERVO_PWM_RES);
  analogWriteFrequency(SERVO1_PIN, SERVO_PWM_HZ);

  // --- batterie ---
  analogReadResolution(12);
  analogReadAveraging(4);             // moyennage materiel : quelques us,
                                      // supprime le bruit du convertisseur
                                      // sans introduire de retard
  updateBattery(true);                // amorce le filtre des la mise sous tension

  float vPleineCharge = batSeuil(20) * BAT_DIVIDER;
  Serial.print("[bat] batterie "); Serial.print(BATTERY_CELLS);
  Serial.print("S, diviseur "); Serial.print(BAT_DIVIDER, 3);
  Serial.print(", pleine charge = ");
  Serial.print(vPleineCharge, 2); Serial.println(" V sur A0");
  if (vPleineCharge > 3.30f) {
    Serial.println("[bat] *** ALERTE : depasse 3.3 V, pont diviseur inadapte ***");
    Serial.println("[bat] *** debrancher le pont et corriger les resistances ***");
  }

  loadLimits();
  initSequenceStorage();
  randomSeed(micros());

  servo1Angle = 90;
  writeServo(servo1Angle);
  lastServoUpdate = millis();

  // Recalage initial : chaque roue rejoint sa position cle la plus
  // proche (avec test de zone morte), puis repasse en mode roue.
  homeAllWheels();

  Serial.println();
  Serial.println("Commandes : /servo1 <angle> | /marche <ms> <min> <max>");
  Serial.println("            /reverse <0|1> | /roues <0|1> | /home");
  Serial.println("            /set_limit_min | /set_limit_max | /get_limit");
  Serial.println("            /dynamixel <0|1> | /mode <0-2> | /rec | /play");
}

// ============================================================
void loop() {
  readSerial1();
  processData();

  // /marche : va-et-vient historique. Le declenchement des roues est
  // desormais fait par writeServo(), inutile de l'appeler ici.
  if (marche) {
    if (millis() > temps + vitesse) {
      if (!cote_gauche) {
        marcheAngle = angle_min;
        cote_gauche = true;
      } else {
        marcheAngle = angle_max;
        cote_gauche = false;
      }
      temps = millis();
    }
    // pendant la transition, c'est updateServo1 qui ecrit le fondu
    if (!transitionActive) writeServo(marcheAngle);
  }

  sendBattery();           // etat batterie vers la Raspberry, 1 fois/s
  updateLedAudio();        // LED blanches suivant le niveau sonore
  updateServoHold();  // reprise du mode quand les /servo cessent
  updateServo1();          // modes 1 et 2, relecture, enregistrement
  updateSide(gauche);
  updateSide(droite);
}

// ============================================================
// ====== COMMAND TABLE (inchange) ======
// ============================================================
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

void cmdServo1(int* args, uint8_t count);
void marche_auto(int* args, uint8_t count);
void cmdReverse(int* args, uint8_t count);
void cmdRoues(int* args, uint8_t count);
void cmdHome(int* args, uint8_t count);
void cmdSetLimit(int* args, uint8_t count);
void cmdSetLimitMin(int* args, uint8_t count);
void cmdSetLimitMax(int* args, uint8_t count);
void cmdGetLimit(int* args, uint8_t count);
void cmdResetLimit(int* args, uint8_t count);
void cmdDynamixel(int* args, uint8_t count);
void cmdMode(int* args, uint8_t count);
void cmdVitesse(int* args, uint8_t count);
void cmdAmplitude(int* args, uint8_t count);
void cmdTransition(int* args, uint8_t count);
void cmdStop(int* args, uint8_t count);
void cmdServoHold(int* a, uint8_t n);
void cmdRec(int* args, uint8_t count);
void cmdPlay(int* args, uint8_t count);
void cmdPlayEnd(int* args, uint8_t count);
void cmdSeqSave(int* args, uint8_t count);
void cmdSeqClear(int* args, uint8_t count);
void cmdSeqInfo(int* args, uint8_t count);
void cmdLed(int* args, uint8_t count);
void cmdLedEnable(int* args, uint8_t count);
void handleSample1(char** args, uint8_t count);
void handleSample2(char** args, uint8_t count);
void handleSine1(float* args, uint8_t count);
void handleSine2(float* args, uint8_t count);
void volumeG(float* args, uint8_t count);
void volume1(float* args, uint8_t count);
void reverbe(float* args, uint8_t count);
void handlewaveformMod1(float* args, uint8_t count);
void handleEnvelope(int* args, uint8_t count);
void NoteEnv(int* args, uint8_t count);
void handleWaveform(int* args, uint8_t count);
void grane(int* args, uint8_t count);

CommandEntry commandTable[] = {
  { "/servo1",  ARG_INT, .intHandler = cmdServo1   },
  { "/marche",  ARG_INT, .intHandler = marche_auto },
  { "/reverse", ARG_INT, .intHandler = cmdReverse  },
  { "/roues",   ARG_INT, .intHandler = cmdRoues    },
  { "/home",    ARG_INT, .intHandler = cmdHome     },
  { "/set_limit",     ARG_INT, .intHandler = cmdSetLimit    },
  { "/set_limit_min", ARG_INT, .intHandler = cmdSetLimitMin },
  { "/set_limit_max", ARG_INT, .intHandler = cmdSetLimitMax },
  { "/get_limit",     ARG_INT, .intHandler = cmdGetLimit    },
  { "/reset_limit",   ARG_INT, .intHandler = cmdResetLimit  },

  { "/dynamixel", ARG_INT, .intHandler = cmdDynamixel },
  { "/mode",      ARG_INT, .intHandler = cmdMode      },
  { "/vitesse",   ARG_INT, .intHandler = cmdVitesse   },
  { "/nervosite", ARG_INT, .intHandler = cmdVitesse   },
  { "/amplitude",  ARG_INT, .intHandler = cmdAmplitude  },
  { "/transition", ARG_INT, .intHandler = cmdTransition },
  { "/stop",       ARG_INT, .intHandler = cmdStop       },
  { "/servo_hold",  ARG_INT, .intHandler = cmdServoHold },
  { "/rec",       ARG_INT, .intHandler = cmdRec       },
  { "/play",      ARG_INT, .intHandler = cmdPlay      },
  { "/play_end",  ARG_INT, .intHandler = cmdPlayEnd   },
  { "/seq_save",  ARG_INT, .intHandler = cmdSeqSave   },
  { "/seq_clear", ARG_INT, .intHandler = cmdSeqClear  },
  { "/seq_info",  ARG_INT, .intHandler = cmdSeqInfo   },
  { "/led",        ARG_INT, .intHandler = cmdLed       },
  { "/led_enable", ARG_INT, .intHandler = cmdLedEnable },

  { "/sample1", ARG_STRING, .stringHandler = handleSample1 },
  { "/sample2", ARG_STRING, .stringHandler = handleSample2 },

  { "/sine1",        ARG_FLOAT, .floatHandler = handleSine1 },
  { "/sine2",        ARG_FLOAT, .floatHandler = handleSine2 },
  { "/vol",          ARG_FLOAT, .floatHandler = volumeG },
  { "/vol1",         ARG_FLOAT, .floatHandler = volume1 },
  { "/rev",          ARG_FLOAT, .floatHandler = reverbe },
  { "/waveformMod1", ARG_FLOAT, .floatHandler = handlewaveformMod1 },

  { "/envelope", ARG_INT, .intHandler = handleEnvelope },
  { "/NoteEnv",  ARG_INT, .intHandler = NoteEnv },
  { "/waveform", ARG_INT, .intHandler = handleWaveform },
  { "/grane",    ARG_INT, .intHandler = grane },
};
const uint8_t COMMAND_COUNT = sizeof(commandTable) / sizeof(commandTable[0]);

void readSerial1() {
  while (Serial1.available()) {
    char c = Serial1.read();
    if (c == '\n') {
      lineBuffer[bufferIndex] = '\0';
      parseLine(lineBuffer);
      bufferIndex = 0;
    } else if (bufferIndex < sizeof(lineBuffer) - 1) {
      lineBuffer[bufferIndex++] = c;
    }
  }
}

void parseLine(char* line) {
  argCount = 0;
  newMessage = false;
  char* token = strtok(line, " ");
  if (!token) return;
  strncpy(command, token, MAX_CMD_LEN - 1);
  command[MAX_CMD_LEN - 1] = '\0';
  currentArgType = ARG_INT;
  // Tout token numerique remplit A LA FOIS intArgs et floatArgs, et les
  // index restent alignes : une commande entiere fonctionne donc meme si
  // l'emetteur envoie "50.0" au lieu de "50".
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
    } else {
      currentArgType = ARG_STRING;
      stringArgs[argCount] = token;
      floatArgs[argCount]  = 0;
      intArgs[argCount]    = 0;
      argCount++;
    }
  }
  newMessage = true;
}

void cmdServo1(int* args, uint8_t count) {
  if (count < 1) return;

  armerRepriseServo();          // prise de main temporaire si un mode ou /marche tournait
  servoMode = MODE_DIRECT;
  marche = false;
  transitionActive = false;
  transitionVersDirect = false;
  servo1Angle = args[0];
  writeServo(servo1Angle);
}

void marche_auto(int* args, uint8_t count) {
  if (count < 3) return;
  servoMode = MODE_DIRECT;
  marche = true;
  vitesse = (uint32_t)args[0];
  angle_min = args[1];
  angle_max = args[2];
}

void cmdReverse(int* args, uint8_t count) {
  if (count < 1) return;
  reversed = (args[0] == 1);
  Serial.print("Sens : "); Serial.println(reversed ? "INVERSE" : "NORMAL");
}

// /roues <0|1> — active ou desactive les Dynamixel.
// A 0, le servo continue d'osciller mais les roues ne tournent plus.
void cmdRoues(int* args, uint8_t count) {
  if (count < 1) return;
  rouesActives = (args[0] == 1);
  Serial.print("Roues : "); Serial.println(rouesActives ? "ACTIVES" : "DESACTIVEES");

  if (!rouesActives) {
    // Arret immediat de tout mouvement en cours
    writeWord(ID_GAUCHE, AX_MOVING_SPEED_L, 0);
    writeWord(ID_DROITE,  AX_MOVING_SPEED_L, 0);
    gauche.state = S_IDLE;
    droite.state  = S_IDLE;
  }
}

// /home — recale les 2 roues sur leur position cle la plus proche
// (avec test de zone morte), puis repasse en mode roue.
void cmdHome(int* args, uint8_t count) {
  homeAllWheels();
}

// --- /set_limit <min> <max> : reglage numerique explicite ---
void cmdSetLimit(int* args, uint8_t count) {
  if (count < 2) return;

  int mn = constrain(args[0], 0, 180);
  int mx = constrain(args[1], 0, 180);
  if (mn > mx) { int t = mn; mn = mx; mx = t; }
  if (mn == mx) { if (mx < 180) mx++; else mn--; }

  limitMin = mn;
  limitMax = mx;
  saveLimits();
  writeServo(lastWritten);          // recadre immediatement si besoin
}

// --- /set_limit_min et /set_limit_max ---
// Apprentissage par demonstration : on amene le servo a la position
// voulue avec /servo1, puis on capture l'angle courant comme borne.
void captureLimit(bool estMin) {
  int a = lastWritten;

  if (estMin) {
    if (a >= limitMax) { Serial.println("[limit] position >= max actuel, ignore"); return; }
    limitMin = a;
  } else {
    if (a <= limitMin) { Serial.println("[limit] position <= min actuel, ignore"); return; }
    limitMax = a;
  }

  saveLimits();
  Serial.print("[limit] "); Serial.print(estMin ? "min=" : "max=");
  Serial.println(a);
}

// --- /reset_limit : rouvre la course complete ---
void cmdResetLimit(int* args, uint8_t count) {
  limitMin = 0;
  limitMax = 180;
  saveLimits();
  Serial.println("[limit] remises au maximum : 0 / 180");
}

void cmdSetLimitMin(int* args, uint8_t count) { captureLimit(true); }
void cmdSetLimitMax(int* args, uint8_t count) { captureLimit(false); }

void cmdGetLimit(int* args, uint8_t count) {
  Serial.print("[limit] min="); Serial.print(limitMin);
  Serial.print(" max=");        Serial.println(limitMax);
}


// ============================================================
// ==============  NOUVEAUX HANDLERS  =========================
// ============================================================

// --- /dynamixel <0|1> : autorise ou non la rotation des roues ---
// Le servo continue d'osciller dans tous les cas ; seule la mise en
// rotation des Dynamixel est suspendue.
void cmdDynamixel(int* args, uint8_t count) {
  if (count < 1) return;
  rouesActives = (args[0] != 0);
  Serial.print("[dynamixel] "); Serial.println(rouesActives ? "ACTIF" : "INACTIF");

  if (!rouesActives) {
    writeWord(ID_GAUCHE, AX_MOVING_SPEED_L, 0);
    writeWord(ID_DROITE, AX_MOVING_SPEED_L, 0);
    gauche.state = S_IDLE;
    droite.state = S_IDLE;
  }
}

void cmdMode(int* args, uint8_t count) {
  if (count < 1) return;
  int m = constrain(args[0], 0, 2);
  if (count >= 2) intensite = constrain(args[1], 0, 100);

  if (m == MODE_DIRECT) {
    marche = false;
    annulerRepriseServo();
    transitionActive = false;

    if (servoMode != MODE_DIRECT && transitionMs > 0) {
      // le generateur continue de tourner, son amplitude se resorbe
      // progressivement autour de la position de repos
      transitionVersDirect = true;
      transitionFrom  = ANGLE_REPOS;
      transitionStart = millis();
      Serial.print("[mode] fondu vers repos (");
      Serial.print(ANGLE_REPOS, 0); Serial.print(" deg) sur ");
      Serial.print(transitionMs / 1000.0f, 1); Serial.println(" s");
    } else {
      servoMode = MODE_DIRECT;
      transitionVersDirect = false;
      servo1Angle = ANGLE_REPOS;
      writeServo(servo1Angle);
      Serial.println("[mode] 0 (direct), retour au repos");
    }
  } else {
    setServoMode(m);
  }
}

// --- /servo_hold <ms> : delai sans /servo avant reprise du mode ---
void cmdServoHold(int* a, uint8_t n) {
  if (n < 1) return;
  servoHoldMs = (uint32_t)constrain(a[0], 100, 30000);
  Serial.print("[servo_hold] "); Serial.print(servoHoldMs); Serial.println(" ms");
}

// --- /stop : arret immediat du mouvement, quel que soit le mode ---
// Fige le servo sur place, sans fondu, et coupe la rotation en cours des
// Dynamixel. Contrairement a /dynamixel 0, l'autorisation des roues n'est
// PAS modifiee : un mode relance ensuite les declenchera de nouveau.
void cmdStop(int* args, uint8_t count) {
  marche               = false;
  transitionActive     = false;
  transitionVersDirect = false;
  servoMode            = MODE_DIRECT;
  annulerRepriseServo();

  servo1Angle = lastWritten;      // fige exactement la ou il en est
  writeServo(servo1Angle);

  writeWord(ID_GAUCHE, AX_MOVING_SPEED_L, 0);
  writeWord(ID_DROITE, AX_MOVING_SPEED_L, 0);
  gauche.state = S_IDLE;
  droite.state = S_IDLE;

  Serial.print("[stop] fige a "); Serial.println(servo1Angle, 1);
}

// --- /transition <secondes> : duree du fondu entre les modes ---
// 0 rend le changement instantane, comme avant.
void cmdTransition(int* args, uint8_t count) {
  if (count < 1) return;
  int sec = constrain(args[0], 0, 30);
  transitionMs = (uint32_t)sec * 1000UL;
  Serial.print("[transition] "); Serial.print(sec); Serial.println(" s");
}

void cmdVitesse(int* args, uint8_t count) {
  if (count < 1) return;
  intensite = constrain(args[0], 0, 100);
  Serial.print("[vitesse] "); Serial.println(intensite);
}

void cmdAmplitude(int* args, uint8_t count) {
  if (count < 1) return;
  amplitudePct = constrain(args[0], 0, 100);
  Serial.print("[amplitude] "); Serial.println(amplitudePct);
}

void cmdRec(int* args, uint8_t count) {
  if (count < 1) return;
  if (args[0] != 0) {
    servoMode     = MODE_DIRECT;
    annulerRepriseServo();
    marche        = false;
  transitionActive = false;
  transitionVersDirect = false;
    seqLength     = 0;
    seqEventCount = 0;
    recording     = true;
    lastServoUpdate = millis();
    Serial.print("[rec] enregistrement, max ");
    Serial.print(SEQ_MAX_SAMPLES / (float)SEQ_RATE_HZ, 0);
    Serial.println(" s");
  } else {
    if (!recording) return;
    recording = false;
    finishRecording();
  }
}

// --- /play <1|0> [vitesse %] [boucle 1|0] ---
void cmdPlay(int* args, uint8_t count) {
  if (count < 1) return;
  if (args[0] != 0) {
    if (seqLength < 2) { Serial.println("[play] aucune sequence"); return; }
    if (recording) { recording = false; finishRecording(); }

    if (count >= 2) playSpeed = constrain(args[1], 10, 400);
    playLoop = (count >= 3) ? (args[2] != 0) : true;

    computeLoopPoints();
    playPos   = 0.0f;
    evIdx     = 0;
    stopAtEnd = false;
    demarrerTransition(lastWritten, marche);
    marche    = false;
  transitionActive = false;
  transitionVersDirect = false;
    servoMode = MODE_REPLAY;
    lastServoUpdate = millis();

    Serial.print(playLoop ? "[play] boucle" : "[play] lecture unique");
    Serial.print(", vitesse "); Serial.print(playSpeed); Serial.println(" %");
  } else {
    if (servoMode == MODE_REPLAY) servoMode = MODE_DIRECT;
    stopAtEnd = false;
    Serial.println("[play] arret immediat");
  }
}

void cmdPlayEnd(int* args, uint8_t count) {
  if (servoMode != MODE_REPLAY) { Serial.println("[play] pas en lecture"); return; }
  stopAtEnd = true;
  Serial.println("[play] arret programme en fin de sequence");
}

void cmdSeqSave(int* args, uint8_t count) { saveSequence(); }

void cmdSeqClear(int* args, uint8_t count) {
  recording     = false;
  seqLength     = 0;
  seqLoopLen    = 0;
  seqEventCount = 0;
  evIdx         = 0;
  if (servoMode == MODE_REPLAY) servoMode = MODE_DIRECT;
  if (fsReady && seqFS.exists(SEQ_FILE)) seqFS.remove(SEQ_FILE);
  Serial.println("[seq] effacee");
}

void cmdSeqInfo(int* args, uint8_t count) {
  Serial.print("[seq] duree=");
  Serial.print(seqLength / (float)SEQ_RATE_HZ, 1);
  Serial.print(" s  trames="); Serial.print(seqLength);
  Serial.print("/"); Serial.print(SEQ_MAX_SAMPLES);
  Serial.print("  ev="); Serial.print(seqEventCount);
  Serial.print("  rec="); Serial.print(recording);
  Serial.print("  mode="); Serial.println(servoMode);
}


// ============================================================
// ==========  LED PILOTEES PAR LE NIVEAU AUDIO  ==============
// ============================================================
// peak1 est branche sur la sortie de l'ampli : il capte donc tout
// ce qui sort, samples comme synthetiseur, effets compris.
// La couleur posee par /led sert de fond ; le blanc audio s'y ajoute
// par maximum voie par voie, de sorte qu'au silence on retrouve
// exactement la couleur manuelle.
bool     ledAudioEnable = true;
uint8_t  baseR = 0, baseG = 0, baseB = 0;   // couleur posee par /led
float    audioLevel = 0;
uint32_t lastLedUpdate = 0;
const uint32_t LED_PERIOD_MS = 20;

void setLedBase(uint8_t r, uint8_t g, uint8_t b) {
  baseR = r; baseG = g; baseB = b;
  applyLed(r, g, b);
}

void updateLedAudio() {
  // Attaque immediate, retombee lente : sans cette enveloppe la LED
  // clignoterait sur chaque alternance du signal au lieu de suivre
  // la dynamique percue.
  if (peak1.available()) {
    float p = peak1.read();
    if (p > audioLevel) audioLevel = p;
  }

  uint32_t now = millis();
  if (now - lastLedUpdate < LED_PERIOD_MS) return;
  float dt = (now - lastLedUpdate) / 1000.0f;
  lastLedUpdate = now;

  audioLevel *= expf(-dt / 0.12f);          // decroissance ~120 ms
  if (audioLevel < 0.002f) audioLevel = 0;

  if (!ledAudioEnable) return;

  uint8_t w = (uint8_t)(constrain(audioLevel, 0.0f, 1.0f) * 255.0f + 0.5f);
  applyLed(max(baseR, w), max(baseG, w), max(baseB, w));
}

// --- /led_enable <0|1> : active le suivi audio des LED ---
void cmdLedEnable(int* args, uint8_t count) {
  if (count < 1) return;
  ledAudioEnable = (args[0] != 0);
  if (!ledAudioEnable) {
    audioLevel = 0;
    applyLed(baseR, baseG, baseB);          // retour a la couleur manuelle
  }
  Serial.print("[led_enable] "); Serial.println(ledAudioEnable ? "ACTIF" : "INACTIF");
}

void cmdLed(int* args, uint8_t count) {
  if (count < 4) return;
  float scale = constrain(args[3], 0, 255) / 255.0f;
  uint8_t r = constrain(args[0], 0, 255) * scale;
  uint8_t g = constrain(args[1], 0, 255) * scale;
  uint8_t b = constrain(args[2], 0, 255) * scale;
  setLedBase(r, g, b);
  recordEvent(EV_LED, r, g, b);
}

// Recherche d'un sample par nom -> index dans samples[], -1 si inconnu
int findSampleIndex(char* name) {
  for (int i = 0; name[i]; i++) {
    if (name[i] == '\r' || name[i] == '\n') { name[i] = '\0'; break; }
  }
  for (int i = 0; i < sampleCount; i++) {
    if (strcmp(name, samples[i].name) == 0) return i;
  }
  return -1;
}

void handleSample1(char** args, uint8_t count) {
  if (count < 1) return;
  int idx = findSampleIndex(args[0]);
  if (idx < 0) return;
  playMem1.play(samples[idx].data);
  recordEvent(EV_SAMPLE1, (uint8_t)idx, 0, 0);
}

void handleSample2(char** args, uint8_t count) {
  if (count < 1) return;
  int idx = findSampleIndex(args[0]);
  if (idx < 0) return;
  playMem2.play(samples[idx].data);
  recordEvent(EV_SAMPLE2, (uint8_t)idx, 0, 0);
}

void handleSine1(float* args, uint8_t count) {
  if (count < 1) return;
  sine1.frequency(args[0]);
}

void handleSine2(float* args, uint8_t count) {
  if (count < 1) return;
  sine2.frequency(args[0]);
}

void volumeG(float* args, uint8_t count) {
  if (count < 1) return;
  amp1.gain(args[0]);
}

void volume1(float* args, uint8_t count) {
  if (count < 2) return;
  mixer1.gain((int)args[0], args[1]);
}

void reverbe(float* args, uint8_t count) {
  if (count < 3) return;
  mixer2.gain(0, args[0]);
  freeverb1.roomsize(args[1]);
  freeverb1.damping(args[2]);
}

void handlewaveformMod1(float* args, uint8_t count) {
  if (count < 1) return;
  waveformMod1.frequency(args[0]);
}

void handleEnvelope(int* args, uint8_t count) {
  if (count < 3) return;
  envelope1.attack(args[0]);
  envelope1.decay(args[1]);
  envelope1.release(args[2]);
}

void NoteEnv(int* args, uint8_t count) {
  if (count < 1) return;
  if (args[0] == 1)      envelope1.noteOn();
  else if (args[0] == 0) envelope1.noteOff();
}

void handleWaveform(int* args, uint8_t count) {
  if (count < 1) return;
  int index = args[0];
  if (index >= 0 && index < waveformCount) {
    waveformMod1.begin(1.0, 440.0, waveformTypes[index]);
  }
}

void grane(int* args, uint8_t count) {
  if (count < 3) return;
  granular1.stop();
  granular1.beginFreeze(args[0]);
  granular1.beginPitchShift(args[1]);
  granular1.setSpeed(args[2]);
}

void processData() {
  if (!newMessage) return;
  bool handled = false;
  for (uint8_t i = 0; i < COMMAND_COUNT; i++) {
    if (strcmp(command, commandTable[i].name) == 0) {
      switch (commandTable[i].type) {
        case ARG_INT:    commandTable[i].intHandler(intArgs, argCount);       break;
        case ARG_FLOAT:  commandTable[i].floatHandler(floatArgs, argCount);   break;
        case ARG_STRING: commandTable[i].stringHandler(stringArgs, argCount); break;
      }
      handled = true;
      break;
    }
  }
  if (!handled) {
    Serial.print("Commande inconnue: ");
    Serial.println(command);
  }
  newMessage = false;
}
