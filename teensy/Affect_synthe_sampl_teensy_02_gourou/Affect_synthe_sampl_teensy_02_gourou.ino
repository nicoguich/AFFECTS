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
#define PIN_led        23
#define NUMPIXELS 4

Adafruit_NeoPixel pixels(NUMPIXELS, PIN_led,  NEO_GRB + NEO_KHZ800);


// ====== CONFIG ======
const uint8_t MAX_ARGS = 8;
const uint8_t MAX_CMD_LEN = 16;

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
int servo1Value = 0;
bool servo1Updated = false;
uint8_t argCount = 0;
ArgType currentArgType;
bool newMessage = false;

uint32_t temps = 0;
boolean marche = 0;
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

int angle_min = 90, angle_max = 90;   // <-- utilises UNIQUEMENT par /marche (compat v01)
boolean cote_gauche = false;
uint32_t vitesse;


// =====================================================================
// ============  SERVO 1 : LIMITES + MODES DE MOUVEMENT  ===============
// =====================================================================

// --- Calibration mecanique du servo 1 ---
const int  SERVO1_PIN     = 2;
const int  SERVO2_PIN     = 3;
const int  SERVO_US_MIN   = 544;    // largeur d'impulsion pour 0 deg
const int  SERVO_US_MAX   = 2400;   // largeur d'impulsion pour 180 deg
const uint32_t SERVO_PERIOD_MS = 20;  // rafraichissement 50 Hz
// v02b : les impulsions sont generees en PWM MATERIEL (FlexPWM) et non par la
// bibliotheque Servo. pixels.show() coupe les interruptions ~120 us, ce qui
// deformait la largeur d'impulsion et provoquait des a-coups aleatoires.
// En PWM materiel la largeur est produite par le peripherique : plus aucun
// blocage CPU (LED, ecriture flash, audio) ne peut la perturber.
const float SERVO_PWM_HZ  = 50.0f;
const int   SERVO_PWM_RES = 15;                       // 32768 pas
const float SERVO_PWM_FS  = 32768.0f;                 // pleine echelle
const float SERVO_US_PER_PERIOD = 1000000.0f / SERVO_PWM_HZ;   // 20000 us

// --- Modes ---
enum ServoMode : uint8_t {
  MODE_DIRECT  = 0,   // pilotage direct par /servo1
  MODE_CALME   = 1,   // mouvements fluides + aleatoire organique
  MODE_NERVEUX = 2,   // soubresauts, a-coups, tremblements
  MODE_REPLAY  = 3    // relecture en boucle de la sequence enregistree
};

uint8_t servoMode      = MODE_DIRECT;
uint8_t intensite      = 50;    // 0..100  = vitesse en mode 1, nervosite en mode 2
uint8_t amplitudePct   = 100;   // 0..100  excursion utilisee a l'interieur des limites

// --- Limites d'angle (sauvegardees en EEPROM) ---
int16_t limitMin = 0;
int16_t limitMax = 180;

#define EE_ADDR   0
#define EE_MAGIC  0xA53C
struct ServoSettings {
  uint16_t magic;
  int16_t  minAngle;
  int16_t  maxAngle;
};

// --- Etat interne du generateur de mouvement ---
float    servo1Angle   = 90.0f;   // angle courant (lisse) envoye au servo
float    lastWritten   = 90.0f;   // dernier angle reellement ecrit
uint32_t lastServoUpdate = 0;

// mode calme
float    phA = 0, phB = 0, phC = 0;
float    driftTarget = 0, driftValue = 0;
uint32_t nextDriftTime = 0;
float    calmeJoin = 0;      // ecart initial resorbe progressivement (anti a-coup)
bool     calmeJoinInit = false;

// mode nerveux
float    jerkTarget = 90.0f;
float    tremor = 0.0f;
uint32_t nextJerkTime = 0;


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
  const float BAT_R_HAUT = 10.0f;      // version 1S : 10k
  const float BAT_R_BAS  = 28.0f;      // version 1S : 28k
#else
  // ATTENTION : avec 10k / 28k le rapport vaut 0.737, soit 6.19 V sur A0
  // a pleine charge. Les entrees de la Teensy 4.0 ne tolerent pas plus de
  // 3.3 V : ce montage endommage la puce, il ne s'agit pas d'une simple
  // saturation de mesure. Ces valeurs sont celles de la version 1S.
  // Correction : remplacer le 10k cote + par du 68k -> 2.45 V a 8.4 V.
  const float BAT_R_HAUT = 68.0f;      // 68k cote + (etait 10k)
  const float BAT_R_BAS  = 28.0f;      // 28k cote masse
#endif

#define BAT_PIN            A0
const float BAT_DIVIDER  = BAT_R_BAS / (BAT_R_HAUT + BAT_R_BAS);
const float BAT_ADC_REF  = 3.29f;      // reference analogique Teensy 4
const float BAT_ADC_MAX  = 4095.0f;    // 12 bits
const uint32_t BAT_INTERVAL_MS = 1000; // meme rythme que le ping ESP32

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
// une jauge fausse sur toute la partie centrale du plateau.
// Les seuils sont multiplies par le nombre de cellules a l'usage, ce qui
// evite d'entretenir deux tables.
const float BAT_CURVE_CELL[21] = {
  3.27f, 3.61f, 3.69f, 3.71f, 3.73f, 3.75f, 3.77f, 3.79f, 3.80f, 3.82f,
  3.84f, 3.85f, 3.87f, 3.91f, 3.95f, 3.98f, 4.02f, 4.08f, 4.11f, 4.15f, 4.20f
};

float batSeuil(int i) { return BAT_CURVE_CELL[i] * (float)BATTERY_CELLS; }


// =====================================================================
// ==========   SEQUENCEUR : ENREGISTREMENT / RELECTURE   ==============
// =====================================================================
// Echantillonnage a 50 Hz (= SERVO_PERIOD_MS), 1 octet par point.
// 30000 points = 600 s = 10 minutes.  1 octet suffit : /servo1 arrive
// deja quantifie au degre entier, l'enregistrement est donc sans perte.
// La relecture lisse ensuite le signal, ce qui supprime l'effet d'escalier.
#define SEQ_MAX_SAMPLES   30000
#define SEQ_RATE_HZ       50
#define SEQ_FILE          "seq1.bin"
#define SEQ_MAGIC         0x53514132UL     // "SQA2" (multi-piste)
// Flash programme reservee au systeme de fichiers.
// 64 Ko = 16 blocs de 4 Ko : LittleFS les consomme entierement en
// metadonnees et se declare plein. 512 Ko donnent 128 blocs, largement
// de quoi loger la sequence et son historique d'usure.
#define FLASH_FS_SIZE     (512 * 1024)

// --- piste servo : 1 octet par trame ---
DMAMEM uint8_t seqBuf[SEQ_MAX_SAMPLES];

// --- pistes LED + samples : evenements horodates ---
// type 1 = LED (r,g,b deja mis a l'echelle par la luminosite)
// type 2 = sample sur playMem1 (a = index dans samples[])
// type 3 = sample sur playMem2 (a = index dans samples[])
#define SEQ_MAX_EVENTS  3000
#define EV_LED      1
#define EV_SAMPLE1  2
#define EV_SAMPLE2  3

struct SeqEvent {
  uint32_t frame;
  uint8_t  type;
  uint8_t  a, b, c;
};                                   // 8 octets

DMAMEM SeqEvent seqEvents[SEQ_MAX_EVENTS];
uint32_t seqEventCount = 0;
uint32_t evIdx         = 0;          // curseur de lecture des evenements

LittleFS_Program seqFS;
bool     fsReady    = false;

uint32_t seqLength  = 0;        // nombre de points enregistres
bool     recording  = false;
float    playPos    = 0.0f;     // position de lecture en points (fractionnaire)
uint16_t playSpeed  = 100;      // vitesse de relecture en %
bool     playLoop   = true;     // true = boucle, false = lecture unique
bool     stopAtEnd  = false;    // demande d'arret a la fin du tour courant
uint32_t seqLoopLen = 0;        // longueur utile de boucle (hors crossfade)
uint16_t seqCross   = 0;        // longueur du fondu de bouclage, en points
const uint16_t SEQ_CROSS_MAX = 25;   // 0.5 s de fondu


// GUItool: begin automatically generated code
AudioSynthWaveformSine   sine1;          //xy=62.5,20
AudioSynthWaveformSine   sine2;          //xy=62.5,55
AudioPlayMemory          playMem1;       //xy=62.5,92
AudioPlayMemory          playMem2;       //xy=63.5,127
AudioMixer4              mixer3;         //xy=232,279
AudioSynthWaveformModulated waveformMod1;   //xy=249,50
AudioEffectGranular      granular1;      //xy=381,278
AudioFilterBiquad        biquad1;        //xy=397,50
AudioEffectEnvelope      envelope1;      //xy=534,51
AudioMixer4              mixer1;         //xy=612,153
AudioEffectFreeverb      freeverb1;      //xy=714,81
AudioMixer4              mixer2;         //xy=858,178
AudioAmplifier           amp1;           //xy=1000,178
AudioOutputI2S           i2s1;           //xy=1153,178
AudioConnection          patchCord1(sine1, 0, waveformMod1, 0);
AudioConnection          patchCord2(sine2, 0, waveformMod1, 1);
AudioConnection          patchCord3(playMem1, 0, mixer1, 0);
AudioConnection          patchCord4(playMem1, 0, mixer3, 1);
AudioConnection          patchCord5(playMem2, 0, mixer1, 1);
AudioConnection          patchCord6(playMem2, 0, mixer3, 0);
AudioConnection          patchCord7(mixer3, granular1);
AudioConnection          patchCord8(waveformMod1, biquad1);
AudioConnection          patchCord9(granular1, 0, mixer1, 3);
AudioConnection          patchCord10(biquad1, envelope1);
AudioConnection          patchCord11(envelope1, 0, mixer1, 2);
AudioConnection          patchCord12(mixer1, freeverb1);
AudioConnection          patchCord13(mixer1, 0, mixer2, 1);
AudioConnection          patchCord14(freeverb1, 0, mixer2, 0);
AudioConnection          patchCord15(mixer2, amp1);
AudioConnection          patchCord16(amp1, 0, i2s1, 0);
AudioConnection          patchCord17(amp1, 0, i2s1, 1);
AudioAnalyzePeak         peak1;
AudioConnection          patchCord18(amp1, 0, peak1, 0);
AudioControlSGTL5000     sgtl5000_1;     //xy=366,364
// GUItool: end automatically generated code


#define GRANULAR_MEMORY_SIZE 4096
DMAMEM int16_t granularMemory[GRANULAR_MEMORY_SIZE];


int current_waveform = 0;

extern const int16_t myWaveform[256];  // defined in myWaveform.ino

// === Samples ===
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




// =====================================================================
// ======================        SETUP        ==========================
// =====================================================================
void setup() {
  Serial.begin(115200);
  Serial1.begin(115200);

  pixels.begin();

  pinMode(13, OUTPUT);
  digitalWrite(13, HIGH);

  delay(300);
  Serial.println("Waveform Modulation Test");

  // Butterworth filter, 12 db/octave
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

  amp1.gain(1.);
  freeverb1.roomsize(0.);
  freeverb1.damping(0.);

  mixer2.gain(0, 0.);
  mixer2.gain(1, 1.);

  // --- Servos ---
  analogWriteResolution(SERVO_PWM_RES);
  analogWriteFrequency(SERVO1_PIN, SERVO_PWM_HZ);   // broches 2 et 3 = meme
  analogWriteFrequency(SERVO2_PIN, SERVO_PWM_HZ);   // sous-module FlexPWM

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

  // Garde-fou : au-dela de 3.3 V l'entree analogique est hors specification
  // et la broche peut etre endommagee.
  if (vPleineCharge > 3.30f) {
    Serial.println("[bat] *** ALERTE : depasse 3.3 V, pont diviseur inadapte ***");
    Serial.println("[bat] *** debrancher le pont et corriger les resistances ***");
  }

  loadLimits();                       // lecture EEPROM au demarrage
  initSequenceStorage();              // montage LittleFS + chargement seq1.bin

  randomSeed(micros());

  servo1Angle = centreAngle();
  writeServo1(servo1Angle);
  writeServo2(90);

  lastServoUpdate = millis();

  pixels.clear();
  pixels.show();
}


// =====================================================================
// ======================         LOOP        ==========================
// =====================================================================
void loop() {
  readSerial1();
  processData();
  updateLedAudio();   // LED blanches suivant le niveau sonore
  updateMarche();     // ancien mode /marche (compatibilite v01)
  updateServoHold();  // reprise du mode quand les /servo cessent
  updateServo1();     // generateur de mouvement modes 1 et 2
  sendBattery();      // etat batterie vers l'ESP32, 1 fois par seconde
}


// --- ancien mode va-et-vient /marche, conserve tel quel ---
void updateMarche() {
  if (marche != true) return;

  if (millis() > temps + vitesse) {
    if (cote_gauche == false) {
      marcheAngle = angle_min;
      cote_gauche = true;
    } else {
      marcheAngle = angle_max;
      cote_gauche = false;
    }
    temps = millis();
  }

  // pendant la transition, c'est updateServo1 qui ecrit le fondu
  if (!transitionActive) writeServo1(marcheAngle);
}


// =====================================================================
// ==============      LIMITES D'ANGLE  +  EEPROM        ===============
// =====================================================================
void loadLimits() {
  ServoSettings s;
  EEPROM.get(EE_ADDR, s);

  if (s.magic != EE_MAGIC || s.minAngle < 0 || s.maxAngle > 180 || s.minAngle >= s.maxAngle) {
    // EEPROM vierge ou corrompue -> valeurs par defaut
    limitMin = 0;
    limitMax = 180;
    saveLimits();
    Serial.println("[EEPROM] Limites par defaut (0 / 180) ecrites");
  } else {
    limitMin = s.minAngle;
    limitMax = s.maxAngle;
  }

  Serial.print("[EEPROM] Limites chargees : ");
  Serial.print(limitMin); Serial.print(" / "); Serial.println(limitMax);
}

void saveLimits() {
  ServoSettings cur;
  EEPROM.get(EE_ADDR, cur);

  // n'ecrit que si quelque chose a change (preserve la flash)
  if (cur.magic == EE_MAGIC && cur.minAngle == limitMin && cur.maxAngle == limitMax) return;

  ServoSettings s;
  s.magic    = EE_MAGIC;
  s.minAngle = limitMin;
  s.maxAngle = limitMax;
  EEPROM.put(EE_ADDR, s);

  Serial.print("[EEPROM] Limites sauvegardees : ");
  Serial.print(limitMin); Serial.print(" / "); Serial.println(limitMax);
}

float centreAngle() {
  return (limitMin + limitMax) * 0.5f;
}

// demi-course reellement exploitee (limites * amplitude)
float demiCourse() {
  return ((limitMax - limitMin) * 0.5f) * (amplitudePct / 100.0f);
}

// point d'ecriture UNIQUE du servo 1 : tout passe par ici, donc les
// limites sont respectees quel que soit le mode.
void writeServo1(float angle) {
  if (angle < limitMin) angle = limitMin;
  if (angle > limitMax) angle = limitMax;
  lastWritten = angle;

  float us = SERVO_US_MIN + (angle / 180.0f) * (SERVO_US_MAX - SERVO_US_MIN);
  analogWrite(SERVO1_PIN, usToDuty(us));
}

// servo 2 : meme principe, sans limites d'angle
void writeServo2(float angle) {
  if (angle < 0)   angle = 0;
  if (angle > 180) angle = 180;
  float us = SERVO_US_MIN + (angle / 180.0f) * (SERVO_US_MAX - SERVO_US_MIN);
  analogWrite(SERVO2_PIN, usToDuty(us));
}

// conversion largeur d'impulsion -> rapport cyclique PWM
int usToDuty(float us) {
  int d = (int)(us * (SERVO_PWM_FS / SERVO_US_PER_PERIOD) + 0.5f);
  return constrain(d, 0, (int)SERVO_PWM_FS - 1);
}


// =====================================================================
// ==============      GENERATEUR DE MOUVEMENT           ===============
// =====================================================================
float rndf(float a, float b) {
  return a + (b - a) * (random(0, 10001) / 10000.0f);
}

void setServoMode(uint8_t m) {
  if (m == servoMode) return;

  demarrerTransition(lastWritten, marche);
  if (!transitionActive) marche = false;

  servoMode = m;

  // on repart de la position courante -> pas de saut au changement de mode
  servo1Angle = lastWritten;
  jerkTarget  = lastWritten;
  driftValue  = 0;
  driftTarget = 0;
  calmeJoin     = 0;
  calmeJoinInit = false;      // le raccord sera calcule au 1er cycle du mode 1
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

  // --- capture : uniquement le pilotage direct /servo1 ---
  if (recording) {
    seqBuf[seqLength++] = (uint8_t)constrain((int)lroundf(servo1Angle), 0, 180);
    if (seqLength >= SEQ_MAX_SAMPLES) {
      recording = false;
      Serial.println("[rec] buffer plein, arret automatique");
      finishRecording();
    }
    return;    // en enregistrement le servo est deja pilote par cmdServo1
  }

  switch (servoMode) {
    case MODE_CALME:   updateCalme(dt);   break;
    case MODE_NERVEUX: updateNerveux(dt); break;
    case MODE_REPLAY:  updateReplay(dt);  break;
    default: return;
  }

  writeServo1(sortieAvecTransition());
}


// =====================================================================
// ======================     BATTERIE      ============================
// =====================================================================
void updateBattery(bool force) {
  int raw = analogRead(BAT_PIN);
  float v = (raw / BAT_ADC_MAX) * BAT_ADC_REF / BAT_DIVIDER;

  if (batFirstRead || force) {
    batVoltage   = v;
    batFirstRead = false;
  } else {
    // Filtrage lent : le servo provoque des chutes de tension breves qui
    // feraient sauter la jauge de plusieurs pourcents a chaque mouvement.
    batVoltage += (v - batVoltage) * BAT_FILTRE;
  }
}

// Conversion tension -> pourcentage par interpolation dans la courbe.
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

  // Trame lue par l'ESP32, qui la relaie en OSC sur /bat
  Serial1.print("/bat ");
  Serial1.print(batteryPercent());
  Serial1.print(" ");
  Serial1.println(batVoltage, 2);
  Serial.println(batVoltage);
}


// ---------- SEQUENCEUR : capture des evenements ----------
// Appele depuis les handlers /led et /sample pendant l'enregistrement.
void recordEvent(uint8_t type, uint8_t a, uint8_t b, uint8_t c) {
  if (!recording) return;
  if (seqEventCount >= SEQ_MAX_EVENTS) return;      // liste pleine : on ignore

  uint32_t f = seqLength;                            // trame courante

  if (seqEventCount > 0) {
    SeqEvent &last = seqEvents[seqEventCount - 1];

    // LED : on ignore les repetitions de la meme couleur (un fader OSC en
    // envoie des dizaines par seconde) et on ecrase si meme trame.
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

// Rejoue un evenement pendant la relecture.
// Prend un index plutot qu'une reference : l'IDE Arduino insere les
// prototypes generes avant la definition de SeqEvent, donc ce type ne
// doit pas apparaitre dans une signature de fonction.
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


// ---------- SEQUENCEUR : stockage flash ----------
void initSequenceStorage() {
  if (!seqFS.begin(FLASH_FS_SIZE)) {
    Serial.println("[seq] LittleFS indisponible, stockage RAM seulement");
    fsReady = false;
    return;
  }
  fsReady = true;
  Serial.println("[seq] LittleFS monte");
  loadSequence();
}

void loadSequence() {
  seqLength = 0;
  if (!fsReady) return;
  if (!seqFS.exists(SEQ_FILE)) {
    Serial.println("[seq] aucune sequence enregistree");
    return;
  }

  File f = seqFS.open(SEQ_FILE, FILE_READ);
  if (!f) return;

  uint32_t magic = 0, count = 0, evCount = 0;
  f.read(&magic, sizeof(magic));
  f.read(&count, sizeof(count));
  f.read(&evCount, sizeof(evCount));

  if (magic != SEQ_MAGIC || count == 0 ||
      count > SEQ_MAX_SAMPLES || evCount > SEQ_MAX_EVENTS) {
    Serial.println("[seq] fichier invalide ou format ancien, ignore");
    Serial.print("  magic lu="); Serial.print(magic, HEX);
    Serial.print(" attendu="); Serial.print(SEQ_MAGIC, HEX);
    Serial.print("  trames="); Serial.print(count);
    Serial.print("  ev="); Serial.println(evCount);
    Serial.println("  -> faire /seq_clear puis reenregistrer");
    f.close();
    return;
  }

  f.read(seqBuf, count);
  if (evCount) f.read((uint8_t*)seqEvents, evCount * sizeof(SeqEvent));
  f.close();

  seqLength      = count;
  seqEventCount  = evCount;
  computeLoopPoints();

  Serial.print("[seq] chargee : ");
  Serial.print(seqLength / (float)SEQ_RATE_HZ, 1);
  Serial.print(" s, "); Serial.print(seqEventCount);
  Serial.println(" evenement(s)");
}

void saveSequence() {
  if (!fsReady) { Serial.println("[seq] pas de FS, sauvegarde impossible"); return; }
  if (seqLength == 0) { Serial.println("[seq] rien a sauvegarder"); return; }

  // IMPORTANT : les samples audio resident en flash (PROGMEM). Pendant
  // l'effacement/programmation d'un secteur, la flash n'est pas lisible :
  // si un sample joue, l'interruption audio lit dans une flash occupee et
  // l'ecriture peut echouer ou produire un fichier corrompu.
  playMem1.stop();
  playMem2.stop();
  AudioNoInterrupts();
  delay(20);                       // laisse le dernier bloc audio se vider

  if (seqFS.exists(SEQ_FILE)) seqFS.remove(SEQ_FILE);

  File f = seqFS.open(SEQ_FILE, FILE_WRITE);
  if (!f) {
    AudioInterrupts();
    Serial.println("[seq] ouverture fichier impossible");
    return;
  }

  uint32_t magic   = SEQ_MAGIC;
  uint32_t count   = seqLength;
  uint32_t evCount = seqEventCount;

  size_t n1 = f.write((const uint8_t*)&magic,   4);
  size_t n2 = f.write((const uint8_t*)&count,   4);
  size_t n3 = f.write((const uint8_t*)&evCount, 4);

  // seqBuf est en DMAMEM (OCRAM). Certaines versions de LittleFS refusent
  // d'ecrire depuis cette zone : on recopie par blocs via un tampon de pile.
  size_t n4 = 0;
  uint8_t bloc[256];
  for (uint32_t off = 0; off < count; off += sizeof(bloc)) {
    uint32_t n = min((uint32_t)sizeof(bloc), count - off);
    memcpy(bloc, seqBuf + off, n);
    n4 += f.write(bloc, n);
  }

  size_t n5 = 0;
  if (evCount) {
    const uint8_t* src = (const uint8_t*)seqEvents;
    uint32_t total = evCount * sizeof(SeqEvent);
    for (uint32_t off = 0; off < total; off += sizeof(bloc)) {
      uint32_t n = min((uint32_t)sizeof(bloc), total - off);
      memcpy(bloc, src + off, n);
      n5 += f.write(bloc, n);
    }
  }

  Serial.print("[seq] ecrit : "); Serial.print(n1); Serial.print("+");
  Serial.print(n2); Serial.print("+"); Serial.print(n3); Serial.print("+");
  Serial.print(n4); Serial.print("+"); Serial.print(n5);
  Serial.print("  pos="); Serial.println(f.position());

  f.flush();
  f.close();

  AudioInterrupts();

  // --- verification par relecture ---
  // Une ecriture flash peut echouer silencieusement. On relit l'en-tete
  // pour confirmer que le fichier est exploitable au prochain demarrage.
  uint32_t attendu = 12 + count + evCount * sizeof(SeqEvent);
  File v = seqFS.open(SEQ_FILE, FILE_READ);
  if (!v) { Serial.println("[seq] ECHEC : fichier illisible"); return; }

  uint32_t vmagic = 0, vcount = 0, vev = 0;
  v.read(&vmagic, 4); v.read(&vcount, 4); v.read(&vev, 4);
  uint32_t taille = v.size();
  v.close();

  if (vmagic != SEQ_MAGIC || vcount != count || vev != evCount || taille != attendu) {
    Serial.println("[seq] ECHEC de la sauvegarde, fichier incoherent");
    Serial.print("  magic="); Serial.print(vmagic, HEX);
    Serial.print(" trames="); Serial.print(vcount);
    Serial.print(" ev="); Serial.print(vev);
    Serial.print(" taille="); Serial.print(taille);
    Serial.print("/"); Serial.println(attendu);
    return;
  }

  Serial.print("[seq] sauvegardee en flash : ");
  Serial.print(seqLength / (float)SEQ_RATE_HZ, 1);
  Serial.print(" s, "); Serial.print(seqEventCount);
  Serial.print(" evenement(s), "); Serial.print(taille);
  Serial.println(" octets");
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
  Serial.print("[rec] termine : ");
  Serial.print(seqLength / (float)SEQ_RATE_HZ, 1);
  Serial.println(" s");
  saveSequence();
}


// ---------- SEQUENCEUR : relecture ----------
// Longueur reellement lue : en boucle on s'arrete au point de bouclage,
// en lecture unique on va jusqu'au bout, fondu compris.
uint32_t playLen() {
  return playLoop ? seqLoopLen : seqLength;
}

// Fondu enchaine de bouclage : le debut de la boucle est mixe avec la
// matiere situee juste apres le point de boucle, donc le raccord est
// continu et la tete ne "claque" pas a chaque tour.
float seqSampleAt(int32_t i) {
  uint32_t len = playLen();
  if (i < 0) i = 0;
  if ((uint32_t)i >= len) i = len - 1;

  float v = seqBuf[i];
  // le fondu n'a de sens qu'en boucle : en lecture unique on veut la
  // matiere d'origine, du premier au dernier point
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
      evIdx = 0;                     // nouveau tour : on relit les evenements
    } else {
      playPos = (float)(len - 1);    // on se cale sur la derniere trame
      fini = true;
    }
  }

  // declenchement LED / samples : la liste est triee par trame croissante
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

  // lissage : supprime l'escalier du degre entier de /servo1
  float alpha = 1.0f - expf(-dt / 0.05f);
  servo1Angle += (target - servo1Angle) * alpha;

  if (fini) {
    servoMode = MODE_DIRECT;         // la position atteinte est conservee
    stopAtEnd = false;
    Serial.println("[play] fin de sequence");
  }
}


// ---------- MODE 1 : calme, fluide, organique ----------
// Somme de 3 LFO de periodes non harmoniques (jamais de boucle percue)
// + une derive aleatoire lente lissee par un filtre passe-bas.
void updateCalme(float dt) {
  float sp   = intensite / 100.0f;            // 0..1
  // Le terme quartique n'agit qu'en haut de course : le milieu reste
  // quasi inchange, mais le maximum passe de 2.0 a 5.0.
  float sp2  = sp * sp;
  float rate = 0.15f + 1.85f * sp + 3.0f * sp2 * sp2;

  // LFO : periodes de base ~11 s / 6.8 s / 32 s (rapport irrationnel)
  phA += dt * rate * (TWO_PI / 11.0f);
  phB += dt * rate * (TWO_PI / 6.8f);
  phC += dt * rate * (TWO_PI / 32.0f);
  if (phA > TWO_PI) phA -= TWO_PI;
  if (phB > TWO_PI) phB -= TWO_PI;
  if (phC > TWO_PI) phC -= TWO_PI;

  float lfo = 0.55f * sinf(phA) + 0.28f * sinf(phB) + 0.17f * sinf(phC);

  // derive aleatoire : nouvelle intention toutes les 2 a 7 s
  uint32_t now = millis();
  if (now >= nextDriftTime) {
    driftTarget = rndf(-0.45f, 0.45f);
    uint32_t d  = (uint32_t)(rndf(2000, 7000) / rate);
    nextDriftTime = now + d;
  }
  // lissage de la derive (tau ~ 2.5 s)
  float aDrift = 1.0f - expf(-dt / (2.5f / rate));
  driftValue += (driftTarget - driftValue) * aDrift;

  float x = lfo + driftValue;
  if (x < -1.0f) x = -1.0f;
  if (x >  1.0f) x =  1.0f;

  float target = centreAngle() + demiCourse() * x;

  // --- raccord anti a-coup ---
  // Au 1er cycle du mode, on mesure l'ecart entre la position reelle du
  // servo et la cible du generateur, puis on resorbe cet ecart lentement.
  // Le mouvement demarre donc exactement la ou le servo se trouvait.
  if (!calmeJoinInit) {
    calmeJoin     = servo1Angle - target;
    calmeJoinInit = true;
  }
  calmeJoin *= expf(-dt / (4.0f / rate));     // fondu du raccord, ~4 s
  if (fabsf(calmeJoin) < 0.05f) calmeJoin = 0;
  target += calmeJoin;

  // lissage final : garantit la fluidite meme si la cible bouge vite
  float tau   = 0.45f / rate;                 // constante de temps mecanique
  float alpha = 1.0f - expf(-dt / tau);
  servo1Angle += (target - servo1Angle) * alpha;
}


// ---------- MODE 2 : nerveux, soubresauts, a-coups ----------
// Evenements aleatoires : saut brusque / arret net / micro-tremblement.
void updateNerveux(float dt) {
  float nv = intensite / 100.0f;              // 0..1
  uint32_t now = millis();

  if (now >= nextJerkTime) {
    float r = rndf(0, 1);

    if (r < 0.72f) {
      // soubresaut : nouvelle cible aleatoire
      float amp = 0.20f + 0.80f * nv;
      jerkTarget = centreAngle() + demiCourse() * amp * rndf(-1.0f, 1.0f);
    } else if (r < 0.88f) {
      // micro-saccade a cote de la position courante
      jerkTarget = lastWritten + demiCourse() * 0.15f * rndf(-1.0f, 1.0f);
    } else {
      // suspension : on fige (regard qui se bloque)
      jerkTarget = lastWritten;
    }

    // intervalle entre evenements : lent si calme, tres serre si nerveux
    float minI = 750.0f - 700.0f * nv;        // 750 ms -> 50 ms
    float maxI = 1900.0f - 1750.0f * nv;      // 1900 ms -> 150 ms
    nextJerkTime = now + (uint32_t)rndf(minI, maxI);
  }

  // approche tres raide de la cible -> effet "a-coup"
  float tau   = 0.16f - 0.145f * nv;          // 160 ms -> 15 ms
  float alpha = 1.0f - expf(-dt / tau);
  servo1Angle += (jerkTarget - servo1Angle) * alpha;

  // tremblement superpose (filtre pour rester exploitable par le servo)
  float trTarget = demiCourse() * 0.05f * nv * rndf(-1.0f, 1.0f);
  tremor += (trTarget - tremor) * 0.5f;

  servo1Angle += tremor * 0.35f;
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
  { "/servo1",  ARG_INT,    .intHandler = cmdServo1 },
  { "/servo2",  ARG_INT,    .intHandler = cmdServo2 },
  { "/marche",  ARG_INT,    .intHandler = marche_auto },

  // --- nouveaux ---
  { "/mode",      ARG_INT,  .intHandler = cmdMode },
  { "/vitesse",   ARG_INT,  .intHandler = cmdVitesse },
  { "/nervosite", ARG_INT,  .intHandler = cmdNervosite },
  { "/amplitude", ARG_INT,  .intHandler = cmdAmplitude },
  { "/transition", ARG_INT, .intHandler = cmdTransition },
  { "/stop",       ARG_INT, .intHandler = cmdStop },
  { "/servo_hold",  ARG_INT, .intHandler = cmdServoHold },
  { "/set_limit", ARG_INT,  .intHandler = cmdSetLimit },
  { "/get_limit", ARG_INT,  .intHandler = cmdGetLimit },
  { "/set_limit_min", ARG_INT, .intHandler = cmdSetLimitMin },
  { "/set_limit_max", ARG_INT, .intHandler = cmdSetLimitMax },
  { "/reset_limit",   ARG_INT, .intHandler = cmdResetLimit },

  // --- sequenceur ---
  { "/rec",       ARG_INT,  .intHandler = cmdRec },
  { "/play",      ARG_INT,  .intHandler = cmdPlay },
  { "/seq_save",  ARG_INT,  .intHandler = cmdSeqSave },
  { "/seq_clear", ARG_INT,  .intHandler = cmdSeqClear },
  { "/seq_info",  ARG_INT,  .intHandler = cmdSeqInfo },
  { "/seq_test",  ARG_INT,  .intHandler = cmdSeqTest },
  { "/play_end",  ARG_INT,  .intHandler = cmdPlayEnd },

  { "/sine1",   ARG_FLOAT,  .floatHandler = handleSine1 },
  { "/sine2",   ARG_FLOAT,  .floatHandler = handleSine2 },
  { "/vol",     ARG_FLOAT,  .floatHandler = volumeG },
  { "/vol1",    ARG_FLOAT,  .floatHandler = volume1 },
  { "/rev",     ARG_FLOAT,  .floatHandler = reverbe },
  { "/waveformMod1", ARG_FLOAT, .floatHandler = handlewaveformMod1 },

  { "/envelope", ARG_INT,   .intHandler = handleEnvelope },
  { "/NoteEnv",  ARG_INT,   .intHandler = NoteEnv },
  { "/waveform", ARG_INT,   .intHandler = handleWaveform },
  { "/grane",    ARG_INT,   .intHandler = grane },

  { "/sample1", ARG_STRING, .stringHandler = handleSample1 },
  { "/sample2", ARG_STRING, .stringHandler = handleSample2 },
  { "/led",  ARG_INT,    .intHandler = led },
  { "/led_enable", ARG_INT, .intHandler = cmdLedEnable },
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
// Modif v02 : tout token numerique remplit A LA FOIS intArgs et floatArgs.
// -> une commande ARG_INT fonctionne meme si Open Stage Control envoie "50.0",
//    et les index restent alignes entre les deux tableaux.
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
                   ((token[0] == '-' || token[0] == '+' || token[0] == '.') && isdigit((unsigned char)token[1]));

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
void cmdServo1(int* args, uint8_t count) {
  if (count < 1) return;

  armerRepriseServo();          // prise de main temporaire si un mode ou /marche tournait
  servoMode = MODE_DIRECT;
  marche = false;
  transitionActive = false;
  transitionVersDirect = false;
  servo1Angle = args[0];
  writeServo1(servo1Angle);
}

void cmdServo2(int* args, uint8_t count) {
  if (count < 1) return;
  writeServo2(args[0]);
  marche = false;
  transitionActive = false;
  transitionVersDirect = false;
}

void marche_auto(int* args, uint8_t count) {
  if (count < 3) return;
  servoMode = MODE_DIRECT;
  marche = true;

  vitesse   = long(args[0]);
  angle_min = args[1];
  angle_max = args[2];
}

// --- /mode <0|1|2> [param 0..100] ---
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
      writeServo1(servo1Angle);
      Serial.println("[mode] 0 (direct), retour au repos");
    }
  } else {
    setServoMode(m);
  }
}

// --- /vitesse <0..100> : vitesse en mode 1, nervosite en mode 2 ---
// --- /servo_hold <ms> : delai sans /servo avant reprise du mode ---
void cmdServoHold(int* a, uint8_t n) {
  if (n < 1) return;
  servoHoldMs = (uint32_t)constrain(a[0], 100, 30000);
  Serial.print("[servo_hold] "); Serial.print(servoHoldMs); Serial.println(" ms");
}

// --- /stop : arret immediat du mouvement, quel que soit le mode ---
// Fige le servo sur place, sans fondu. Contrairement a /mode 0 il ne
// ramene pas au repos : la position atteinte est conservee telle quelle.
void cmdStop(int* args, uint8_t count) {
  marche               = false;
  transitionActive     = false;
  transitionVersDirect = false;
  servoMode            = MODE_DIRECT;
  annulerRepriseServo();

  servo1Angle = lastWritten;      // fige exactement la ou il en est
  writeServo1(servo1Angle);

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

// --- /nervosite : alias de /vitesse, conserve par commodite ---
void cmdNervosite(int* args, uint8_t count) {
  cmdVitesse(args, count);
}

// --- /amplitude <0..100> : excursion utilisee dans les limites ---
void cmdAmplitude(int* args, uint8_t count) {
  if (count < 1) return;
  amplitudePct = constrain(args[0], 0, 100);
  Serial.print("[amplitude] "); Serial.println(amplitudePct);
}

// --- /set_limit <min> <max> : borne dure + sauvegarde EEPROM ---
void cmdSetLimit(int* args, uint8_t count) {
  if (count < 2) return;

  int mn = constrain(args[0], 0, 180);
  int mx = constrain(args[1], 0, 180);
  if (mn > mx) { int t = mn; mn = mx; mx = t; }
  if (mn == mx) {                       // evite une course nulle
    if (mx < 180) mx++; else mn--;
  }

  limitMin = mn;
  limitMax = mx;
  saveLimits();

  // recadre immediatement la position et les cibles internes
  servo1Angle = constrain(servo1Angle, (float)limitMin, (float)limitMax);
  jerkTarget  = constrain(jerkTarget,  (float)limitMin, (float)limitMax);
  writeServo1(servo1Angle);
}

// --- /set_limit_min et /set_limit_max ---
// Apprentissage par demonstration : on amene la tete a la position voulue,
// puis on capture l'angle courant comme borne. Plus rapide et plus sur que
// de chercher la valeur numerique a tatons.
void captureLimit(bool estMin) {
  int a = (int)lroundf(lastWritten);

  if (estMin) {
    if (a >= limitMax) {
      Serial.println("[limit] position >= max actuel, ignore");
      return;
    }
    limitMin = a;
  } else {
    if (a <= limitMin) {
      Serial.println("[limit] position <= min actuel, ignore");
      return;
    }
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

// --- /get_limit : renvoie les limites sur le moniteur serie ---
void cmdGetLimit(int* args, uint8_t count) {
  Serial.print("[limit] min="); Serial.print(limitMin);
  Serial.print(" max=");        Serial.println(limitMax);
}

// --- /rec 1 : demarre l'enregistrement / /rec 0 : arrete et sauvegarde ---
void cmdRec(int* args, uint8_t count) {
  if (count < 1) return;

  if (args[0] != 0) {
    servoMode  = MODE_DIRECT;      // on n'enregistre que le direct /servo1
    annulerRepriseServo();
    marche     = false;
  transitionActive = false;
  transitionVersDirect = false;
    seqLength      = 0;
    seqEventCount  = 0;
    recording      = true;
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

// --- /play 1 [vitesse %] : relecture en boucle / /play 0 : arret ---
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

// --- /play_end : termine le tour en cours puis s'arrete ---
// Contrairement a /play 0 qui coupe net, la tete finit son geste et reste
// la ou la sequence se termine.
void cmdPlayEnd(int* args, uint8_t count) {
  if (servoMode != MODE_REPLAY) { Serial.println("[play] pas en lecture"); return; }
  stopAtEnd = true;
  Serial.println("[play] arret programme en fin de sequence");
}

// --- /seq_save : force une sauvegarde flash ---
void cmdSeqSave(int* args, uint8_t count) {
  saveSequence();
}

// --- /seq_clear : efface la sequence en RAM et en flash ---
void cmdSeqClear(int* args, uint8_t count) {
  recording      = false;
  seqLength      = 0;
  seqLoopLen     = 0;
  seqEventCount  = 0;
  evIdx          = 0;
  if (servoMode == MODE_REPLAY) servoMode = MODE_DIRECT;
  if (fsReady && seqFS.exists(SEQ_FILE)) seqFS.remove(SEQ_FILE);
  Serial.println("[seq] effacee");
}

// --- /seq_info : etat du sequenceur ---
// --- /seq_test : ecrit un petit fichier temoin et le relit ---
// Permet d'isoler un probleme de systeme de fichiers d'un probleme de
// donnees : si meme 8 octets ne s'ecrivent pas, c'est LittleFS qui est
// en cause, pas le sequenceur.
void cmdSeqTest(int* args, uint8_t count) {
  if (!fsReady) { Serial.println("[test] pas de FS"); return; }

  Serial.print("[test] totalSize="); Serial.print(seqFS.totalSize());
  Serial.print(" usedSize=");        Serial.println(seqFS.usedSize());

  if (seqFS.exists("test.bin")) seqFS.remove("test.bin");

  File f = seqFS.open("test.bin", FILE_WRITE);
  if (!f) { Serial.println("[test] open ECHEC"); return; }

  uint8_t motif[8] = { 1, 2, 3, 4, 5, 6, 7, 8 };
  size_t n = f.write(motif, 8);
  f.flush();
  Serial.print("[test] write="); Serial.print(n);
  Serial.print(" pos="); Serial.println(f.position());
  f.close();

  File v = seqFS.open("test.bin", FILE_READ);
  if (!v) { Serial.println("[test] relecture ECHEC"); return; }
  Serial.print("[test] taille relue="); Serial.println(v.size());
  v.close();
}

void cmdSeqInfo(int* args, uint8_t count) {
  Serial.print("[seq] duree=");
  Serial.print(seqLength / (float)SEQ_RATE_HZ, 1);
  Serial.print(" s  points="); Serial.print(seqLength);
  Serial.print("/"); Serial.print(SEQ_MAX_SAMPLES);
  Serial.print("  ev="); Serial.print(seqEventCount);
  Serial.print("/"); Serial.print(SEQ_MAX_EVENTS);
  Serial.print("  rec="); Serial.print(recording);
  Serial.print("  mode="); Serial.print(servoMode);
  Serial.print("  fs="); Serial.println(fsReady);
}

void handleSine1(float* args, uint8_t count) {
  if (count < 1) return;
  float freq = args[0];
  sine1.frequency(freq);
  Serial.print("[/sine1] Frequence modifiee : ");
  Serial.println(freq);
}

// Application physique : appelee par /led ET par la relecture.
void applyLed(uint8_t r, uint8_t g, uint8_t b) {
  for (int i = 0; i < NUMPIXELS; i++) {
    pixels.setPixelColor(i, pixels.Color(r, g, b));
  }
  pixels.show();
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

void led(int* args, uint8_t count) {
  if (count < 4) return;

  float scale = constrain(args[3], 0, 255) / 255.0;
  uint8_t r = constrain(args[0], 0, 255) * scale;
  uint8_t g = constrain(args[1], 0, 255) * scale;
  uint8_t b = constrain(args[2], 0, 255) * scale;

  setLedBase(r, g, b);
  recordEvent(EV_LED, r, g, b);
}

void handleSine2(float* args, uint8_t count) {
  if (count < 1) return;
  float freq = args[0];
  sine2.frequency(freq);
  Serial.print("[/sine2] Frequence modifiee : ");
  Serial.println(freq);
}


void volumeG(float* args, uint8_t count) {
  if (count < 1) return;
  float vol = args[0];
  amp1.gain(vol);
  Serial.print("[/vol] volume modifie : ");
  Serial.println(vol);
}


void volume1(float* args, uint8_t count) {
  if (count < 1) return;
  float ch = args[0];
  float vol1 = args[1];
  mixer1.gain(ch, vol1);
  Serial.print("[/vol] volume modifie : ");
  Serial.println(vol1);
}

void reverbe(float* args, uint8_t count) {
  if (count < 1) return;
  float volRev = args[0];
  float sizeroom = args[1];
  float dampamount = args[2];
  freeverb1.roomsize(sizeroom);
  freeverb1.damping(dampamount);
  mixer2.gain(0, volRev);

  Serial.print("[/rev] reverbe modifie : ");
  Serial.println(sizeroom);
}

void handlewaveformMod1(float* args, uint8_t count) {
  if (count < 1) return;
  float freq = args[0];
  waveformMod1.frequency(freq);
  Serial.print("[/waveformMod1] Frequence modifiee : ");
  Serial.println(freq);
}

void handleEnvelope(int* args, uint8_t count) {
  if (count < 3) return;

  int envAttack  = args[0];
  int envDecay   = args[1];
  int envRelease = args[2];

  envelope1.attack(envAttack);
  envelope1.decay(envDecay);
  envelope1.release(envRelease);

  Serial.print("[/envelope] Attack: "); Serial.print(envAttack);
  Serial.print("  Decay: "); Serial.print(envDecay);
  Serial.print("  Release: "); Serial.println(envRelease);
}


void NoteEnv(int* args, uint8_t count) {
  if (count < 1) return;
  int noteState = args[0];
  if (noteState == 1) {
    envelope1.noteOn();
    Serial.println("[/Note] note ON");
  } else if (noteState == 0) {
    envelope1.noteOff();
    Serial.println("[/Note] note OFF");
  }
}

void handleWaveform(int* args, uint8_t count) {
  if (count < 1) return;
  int index = args[0];
  if (index >= 0 && index < waveformCount) {
    float currentFreq = 440.0;
    float currentAmp = 1.0;

    waveformMod1.begin(currentAmp, currentFreq, waveformTypes[index]);

    Serial.print("[/waveform] Forme changee : ");
    Serial.println(index);
  } else {
    Serial.println("Index de forme d'onde invalide");
  }
}


// Recherche d'un sample par nom -> index dans samples[], -1 si inconnu.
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

void grane(int* args, uint8_t count) {
  if (count < 3) return;
  granular1.stop();
  granular1.beginFreeze(args[0]);
  granular1.beginPitchShift(args[1]);
  granular1.setSpeed(args[2]);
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
    Serial.print("Commande inconnue: ");
    Serial.println(command);
  }

  newMessage = false;
}
