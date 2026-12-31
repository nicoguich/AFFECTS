#include <WiFi.h>
#include <WiFiUdp.h>
#include <OSCMessage.h>
#include <Adafruit_NeoPixel.h>
#include <Preferences.h>
#include <LittleFS.h>
#include <math.h>

// =====================================================================
// Affect_esp32_simple_02
// Robot autonome sur XIAO ESP32-C3 : pas de Teensy, pas d'audio.
//   - 2 servos, modes de mouvement 1 (calme) et 2 (nerveux)
//   - limites par servo en MICROSECONDES, sauvegardees en NVS
//   - sequenceur : 2 servos + LED, sauvegarde en LittleFS
// Pas de mesure de batterie dans cette version.
// =====================================================================


// =====================================================================
// ======================   CONFIGURATION BROCHES   ====================
// =====================================================================
// Correspondance XIAO ESP32-C3 :
//   D0=GPIO2  D1=GPIO3  D2=GPIO4  D3=GPIO5  D4=GPIO6  D5=GPIO7
//   D6=GPIO21 D7=GPIO20 D8=GPIO8  D9=GPIO9  D10=GPIO10
#define NSERVOS 2
const int SERVO_PIN[NSERVOS] = { 9, 21 };   // servo1 = D9, servo2 = D6
#define PIN_led       20                    // bande NeoPixel, D7
#define PIN_temoin     8                    // LED temoin, D8
#define NUMPIXELS      4

// DIP1..DIP6, DIP1 = poids fort.
const uint8_t dipPins[6] = { 7, 6, 5, 4, 3, 2 };
const uint8_t IP_BASE = 100;
uint8_t dipValue = 0;


// ====== WIFI ======
const char* ssid     = "belkin.259";
const char* password = "4a4c6468";

const int localOscPort = 8888;
WiFiUDP Udp;

IPAddress pingIp(192, 168, 2, 10);
int pingPort = 9005;                  // recalcule selon le DIP dans setup()
uint32_t lastPing = 0;
const uint32_t pingIntervalMs = 1000;
uint8_t hostValue =0;

// ====== SERVOS : LEDC pilote directement ======
// ESP32Servo demande 16 bits de resolution a LEDC. Or le LEDC de l'ESP32-C3
// plafonne a 14 bits (contre 20 sur l'ESP32 classique) : le pilote se
// rabattait sur une resolution grossiere, d'ou des paliers d'environ 20 us.
// En reglant nous-memes 14 bits, un pas vaut :
//    periode / 16384  =  5000 us / 16384  =  0.31 us a 200 Hz
#define SERVO_LEDC_BITS   14
const float SERVO_TICKS = (float)(1UL << SERVO_LEDC_BITS);

// Frequence de rafraichissement. Un servo analogique se limite a 50 Hz,
// mais un digital brushless comme le 9iMOD accepte couramment 200 a 333 Hz :
// il corrige sa position 4 fois plus souvent, ce qui lisse enormement le
// mouvement. Reglable a chaud par /refresh si le servo protestait.
uint16_t servoRefreshHz = 200;

// Periode du generateur : alignee sur le rafraichissement du servo, il
// serait inutile de calculer des consignes qu'il ne lira pas.
const uint32_t SERVO_TICK_MS = 5;

// Bornes absolues de securite, quelle que soit la limite reglee.
const int US_ABS_MIN = 700;
const int US_ABS_MAX = 2300;

// Toutes les consignes sont en MICROSECONDES : environ 1000 pas utiles au
// lieu de 180 en degres, soit une resolution six fois plus fine et bien en
// dessous de la zone morte du servo.
float    servoUs[NSERVOS]     = { 1500, 1500 };  // position lissee
float    servoTarget[NSERVOS] = { 1500, 1500 };  // consigne recue en direct
float    lastWritten[NSERVOS] = { 1500, 1500 };
uint32_t lastServoUpdate = 0;

// Lissage 0..100 : filtre passe-bas sur la consigne. Moins critique qu'en
// degres, mais il reste utile si l'emetteur OSC envoie peu de messages
// par seconde ou par paliers.
uint8_t  lissage = 30;

float lissageTau() {
  return 0.010f + (lissage / 100.0f) * 0.290f;   // 10 ms a 300 ms
}


// ====== MODES ======
enum ServoMode : uint8_t {
  MODE_DIRECT  = 0,
  MODE_CALME   = 1,
  MODE_NERVEUX = 2,
  MODE_REPLAY  = 3
};

uint8_t servoMode    = MODE_DIRECT;
uint8_t intensite    = 50;     // vitesse en mode 1, nervosite en mode 2
uint8_t amplitudePct = 100;

// etat du generateur, independant par servo : sinon les deux axes
// bougeraient a l'unisson, ce qui trahit immediatement la machine
float    phA[NSERVOS], phB[NSERVOS], phC[NSERVOS];
float    driftTarget[NSERVOS], driftValue[NSERVOS];
uint32_t nextDriftTime[NSERVOS];
float    calmeJoin[NSERVOS];
bool     calmeJoinInit[NSERVOS];

float    jerkTarget[NSERVOS];
float    tremor[NSERVOS];
uint32_t nextJerkTime[NSERVOS];


// ====== LIMITES (NVS) ======
int16_t limitMin[NSERVOS] = { 1000, 1000 };
int16_t limitMax[NSERVOS] = { 2000, 2000 };
Preferences prefs;


// ====== SEQUENCEUR ======
// Piste servo : la microseconde brute sur 16 bits, sans encodage ni perte.
// 4 octets par trame, soit 60 Ko pour 5 minutes a 50 Hz.
#define SEQ_MAX_FRAMES   15000        // 300 s a 50 Hz = 5 minutes
#define SEQ_RATE_HZ      50
#define SEQ_FILE         "/seq1.bin"
#define SEQ_MAGIC        0x53514334UL  // "SQC4" (consignes en us)

uint16_t seqServo[SEQ_MAX_FRAMES * NSERVOS];

#define SEQ_MAX_EVENTS  2000
#define EV_LED  1

struct SeqEvent {
  uint32_t frame;
  uint8_t  type;
  uint8_t  a, b, c;
};

SeqEvent seqEvents[SEQ_MAX_EVENTS];
uint32_t seqEventCount = 0;
uint32_t evIdx         = 0;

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


// ====== LED ======
Adafruit_NeoPixel pixels(NUMPIXELS, PIN_led, NEO_GRB + NEO_KHZ800);


// ====== ARGUMENTS OSC ======
const uint8_t MAX_ARGS = 8;
int   intArgs[MAX_ARGS];
float floatArgs[MAX_ARGS];
uint8_t argCount = 0;


// =====================================================================
// ======================        SETUP        ==========================
// =====================================================================
void setup() {
  Serial.begin(115200);
  delay(200);

  pinMode(PIN_temoin, OUTPUT);
  digitalWrite(PIN_temoin, LOW);

  pixels.begin();
  pixels.clear();
  pixels.show();

  // --- DIP ---
  for (uint8_t i = 0; i < 6; i++) pinMode(dipPins[i], INPUT_PULLUP);
  delay(10);
  dipValue = readDip();
  hostValue = IP_BASE + dipValue;
 

  Serial.print("DIP="); Serial.print(dipValue);
  Serial.print("  hote="); Serial.print(hostValue);
  Serial.print("  port="); Serial.println(pingPort);

  // --- servos ---
  for (int i = 0; i < NSERVOS; i++) {
    if (!ledcAttach(SERVO_PIN[i], servoRefreshHz, SERVO_LEDC_BITS)) {
      Serial.print("[servo] ledcAttach ECHEC sur GPIO");
      Serial.println(SERVO_PIN[i]);
    }
  }
  Serial.print("[servo] "); Serial.print(servoRefreshHz);
  Serial.print(" Hz, "); Serial.print(SERVO_LEDC_BITS);
  Serial.print(" bits, pas="); 
  Serial.print((1000000.0f / servoRefreshHz) / SERVO_TICKS, 2);
  Serial.println(" us");

  loadLimits();
  initSequenceStorage();

  randomSeed(micros());

  for (int i = 0; i < NSERVOS; i++) {
    servoUs[i]  = centreUs(i);
    servoTarget[i] = servoUs[i];
    writeServo(i, servoUs[i]);
  }

  // --- WiFi ---
  IPAddress localIp(192, 168, 2, hostValue);
  WiFi.config(localIp, IPAddress(192, 168, 2, 1), IPAddress(255, 255, 255, 0));
  WiFi.begin(ssid, password);

  Serial.print("Connexion WiFi");
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 20000) {
    delay(250);
    digitalWrite(PIN_temoin, !digitalRead(PIN_temoin));   // clignotement rapide
    Serial.print(".");
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("\nWiFi OK, IP "); Serial.println(WiFi.localIP());
    digitalWrite(PIN_temoin, HIGH);
  } else {
    Serial.println("\nWiFi indisponible, fonctionnement local");
    digitalWrite(PIN_temoin, LOW);
  }

  Udp.begin(localOscPort);
  lastServoUpdate = millis();
}


// =====================================================================
// ======================         LOOP        ==========================
// =====================================================================
void loop() {
  receiveOsc();
  updateServoHold();       // reprise du mode quand les /servo cessent
  updateServos();
  sendPing();
  updateTemoin();
}


uint8_t readDip() {
  uint8_t value = 0;
  for (uint8_t i = 0; i < 6; i++) {
    if (digitalRead(dipPins[i]) == LOW) value |= (1 << (5 - i));
  }
  return value;
}


// LED temoin : allumee fixe au repos, clignotement lent en relecture,
// clignotement rapide en enregistrement. Permet de savoir ou en est le
// robot sans console.
void updateTemoin() {
  static uint32_t last = 0;
  static bool etat = false;
  uint32_t now = millis();

  uint32_t periode = 0;
  if (recording)                    periode = 150;
  else if (servoMode == MODE_REPLAY) periode = 700;

  if (periode == 0) {
    digitalWrite(PIN_temoin, WiFi.status() == WL_CONNECTED ? HIGH : LOW);
    return;
  }

  if (now - last >= periode) {
    last = now;
    etat = !etat;
    digitalWrite(PIN_temoin, etat);
  }
}


// =====================================================================
// ==============      LIMITES  +  SAUVEGARDE NVS        ===============
// =====================================================================
void loadLimits() {
  // namespace distinct de la version en degres : d'anciennes valeurs
  // relues telles quelles donneraient des limites absurdes
  prefs.begin("affect_us", false);

  for (int i = 0; i < NSERVOS; i++) {
    char kmin[8], kmax[8];
    snprintf(kmin, sizeof(kmin), "mn%d", i);
    snprintf(kmax, sizeof(kmax), "mx%d", i);
    limitMin[i] = prefs.getShort(kmin, 1000);
    limitMax[i] = prefs.getShort(kmax, 2000);

    if (limitMin[i] < US_ABS_MIN || limitMax[i] > US_ABS_MAX ||
        limitMin[i] >= limitMax[i]) {
      limitMin[i] = 1000;
      limitMax[i] = 2000;
    }
  }

  Serial.print("[NVS] limites (us) : ");
  for (int i = 0; i < NSERVOS; i++) {
    Serial.print(limitMin[i]); Serial.print("-"); Serial.print(limitMax[i]);
    Serial.print(i < NSERVOS - 1 ? " / " : "\n");
  }
}

void saveLimits() {
  for (int i = 0; i < NSERVOS; i++) {
    char kmin[8], kmax[8];
    snprintf(kmin, sizeof(kmin), "mn%d", i);
    snprintf(kmax, sizeof(kmax), "mx%d", i);
    prefs.putShort(kmin, limitMin[i]);      // NVS n'ecrit que si differe
    prefs.putShort(kmax, limitMax[i]);
  }
  Serial.println("[NVS] limites sauvegardees");
}

float centreUs(int i) { return (limitMin[i] + limitMax[i]) * 0.5f; }
float demiCourse(int i) {
  return ((limitMax[i] - limitMin[i]) * 0.5f) * (amplitudePct / 100.0f);
}

// Point d'ecriture UNIQUE : toutes les limites passent par ici.
void writeServo(int i, float us) {
  if (us < limitMin[i]) us = limitMin[i];
  if (us > limitMax[i]) us = limitMax[i];
  lastWritten[i] = us;

  // conversion largeur d'impulsion -> rapport cyclique LEDC
  float periodeUs = 1000000.0f / (float)servoRefreshHz;
  uint32_t duty = (uint32_t)(us * (SERVO_TICKS / periodeUs) + 0.5f);
  ledcWrite(SERVO_PIN[i], duty);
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
    servoUs[i]    = lastWritten[i];
    servoTarget[i]   = lastWritten[i];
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

  Serial.print("[mode] "); Serial.println(servoMode);
}

// ============================================================
// ======  REPRISE DE MAIN TEMPORAIRE PAR /servo  =============
// ============================================================
// Pendant un mode automatique (1 ou 2), une commande /servo prend la
// main. Des que les /servo cessent pendant servoHoldMs, le mode reprend
// la main depuis la position atteinte, sans a-coup.
// L'intensite n'est jamais touchee par /servo : le mode repart donc
// exactement a la vitesse ou il en etait.
uint8_t  modeAvantServo = MODE_DIRECT;   // MODE_DIRECT = aucune reprise en attente
uint32_t servoHoldUntil = 0;
uint32_t servoHoldMs    = 1000;

// Appele par chaque /servo : memorise le mode a reprendre et repousse
// l'echeance. Le mode n'est memorise qu'une fois, sinon un second /servo
// ecraserait la memoire avec MODE_DIRECT.
void armerRepriseServo() {
  if ((servoMode == MODE_CALME || servoMode == MODE_NERVEUX) &&
      modeAvantServo == MODE_DIRECT) {
    modeAvantServo = servoMode;
  }
  if (modeAvantServo != MODE_DIRECT) servoHoldUntil = millis() + servoHoldMs;
}

void annulerRepriseServo() { modeAvantServo = MODE_DIRECT; }

// Reprise immediate : setServoMode re-amorce deja tout l'etat du
// generateur depuis la position atteinte, sans fondu dans cette famille.
void reprendreModeApresServo() {
  uint8_t m = modeAvantServo;
  modeAvantServo = MODE_DIRECT;
  setServoMode(m);
}

void updateServoHold() {
  if (modeAvantServo == MODE_DIRECT) return;

  // un changement de mode explicite ou une relecture rendent la reprise caduque
  if (servoMode != MODE_DIRECT) { modeAvantServo = MODE_DIRECT; return; }

  // comparaison signee : resiste au debordement de millis()
  if ((int32_t)(millis() - servoHoldUntil) < 0) return;
  reprendreModeApresServo();
}

void updateServos() {
  uint32_t now = millis();
  if (now - lastServoUpdate < SERVO_TICK_MS) return;
  float dt = (now - lastServoUpdate) / 1000.0f;
  if (dt > 0.2f) dt = 0.2f;
  lastServoUpdate = now;

  if (servoMode == MODE_REPLAY) {
    updateReplay(dt);
  } else if (servoMode == MODE_DIRECT) {
    // approche filtree de la consigne : c'est ce lissage qui supprime
    // l'escalier du degre entier
    float alpha = 1.0f - expf(-dt / lissageTau());
    for (int i = 0; i < NSERVOS; i++) {
      servoUs[i] += (servoTarget[i] - servoUs[i]) * alpha;
    }
  } else {
    for (int i = 0; i < NSERVOS; i++) {
      if (servoMode == MODE_CALME) updateCalme(i, dt);
      else                         updateNerveux(i, dt);
    }
  }

  // Le generateur tourne a 200 Hz mais la sequence reste echantillonnee a
  // 50 Hz : un accumulateur decouple les deux cadences.
  if (recording) {
    static float recAccum = 0;
    const float pas = 1.0f / (float)SEQ_RATE_HZ;
    recAccum += dt;
    while (recAccum >= pas && seqLength < SEQ_MAX_FRAMES) {
      recAccum -= pas;
      uint32_t base = seqLength * NSERVOS;
      for (int i = 0; i < NSERVOS; i++) {
        seqServo[base + i] = (uint16_t)constrain((int)lroundf(servoUs[i]),
                                                 US_ABS_MIN, US_ABS_MAX);
      }
      seqLength++;
    }
    if (seqLength >= SEQ_MAX_FRAMES) {
      recording = false;
      recAccum  = 0;
      Serial.println("[rec] buffer plein, arret automatique");
      finishRecording();
    }
  }

  for (int i = 0; i < NSERVOS; i++) writeServo(i, servoUs[i]);
}


// ---------- MODE 1 : calme, fluide, organique ----------
void updateCalme(int i, float dt) {
  float sp   = intensite / 100.0f;
  float rate = 0.15f + sp * 1.85f;

  // periodes 11 s / 6.8 s / 32 s : rapports non harmoniques, donc le motif
  // ne se repete jamais de facon perceptible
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

  float target = centreUs(i) + demiCourse(i) * x;

  // raccord anti a-coup : on mesure l'ecart avec la position reelle au
  // premier cycle, puis on le resorbe lentement. Le mouvement demarre donc
  // exactement la ou le servo se trouvait.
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
      float amp = 0.20f + 0.80f * nv;
      jerkTarget[i] = centreUs(i) + demiCourse(i) * amp * rndf(-1.0f, 1.0f);
    } else if (r < 0.88f) {
      jerkTarget[i] = lastWritten[i] + demiCourse(i) * 0.15f * rndf(-1.0f, 1.0f);
    } else {
      // suspension : c'est l'alternance saccade / blocage qui rend
      // l'ensemble vivant plutot que mecanique
      jerkTarget[i] = lastWritten[i];
    }

    float minI = 750.0f - 660.0f * nv;
    float maxI = 1900.0f - 1600.0f * nv;
    nextJerkTime[i] = now + (uint32_t)rndf(minI, maxI);
  }

  float alpha = 1.0f - expf(-dt / (0.16f - 0.13f * nv));
  servoUs[i] += (jerkTarget[i] - servoUs[i]) * alpha;

  float trTarget = demiCourse(i) * 0.05f * nv * rndf(-1.0f, 1.0f);
  tremor[i] += (trTarget - tremor[i]) * (1.0f - expf(-dt / 0.02f));
  servoUs[i] += tremor[i] * 0.35f;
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
    // sans ce filtre la liste serait saturee en une minute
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
  if (seqEvents[idx].type == EV_LED) {
    applyLed(seqEvents[idx].a, seqEvents[idx].b, seqEvents[idx].c);
  }
}

void initSequenceStorage() {
  if (!LittleFS.begin(true)) {          // true = formate si absent
    Serial.println("[seq] LittleFS indisponible");
    fsReady = false;
    return;
  }
  fsReady = true;
  Serial.print("[seq] LittleFS monte, ");
  Serial.print(LittleFS.totalBytes() - LittleFS.usedBytes());
  Serial.println(" octets libres");
  loadSequence();
}

void loadSequence() {
  seqLength     = 0;
  seqEventCount = 0;
  if (!fsReady || !LittleFS.exists(SEQ_FILE)) {
    Serial.println("[seq] aucune sequence enregistree");
    return;
  }

  File f = LittleFS.open(SEQ_FILE, "r");
  if (!f) return;

  uint32_t magic = 0, count = 0, evCount = 0;
  f.read((uint8_t*)&magic, 4);
  f.read((uint8_t*)&count, 4);
  f.read((uint8_t*)&evCount, 4);

  if (magic != SEQ_MAGIC || count == 0 ||
      count > SEQ_MAX_FRAMES || evCount > SEQ_MAX_EVENTS) {
    Serial.println("[seq] fichier invalide, ignore");
    f.close();
    return;
  }

  f.read((uint8_t*)seqServo, count * NSERVOS * sizeof(uint16_t));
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

  File f = LittleFS.open(SEQ_FILE, "w");
  if (!f) { Serial.println("[seq] ouverture impossible"); return; }

  uint32_t magic   = SEQ_MAGIC;
  uint32_t count   = seqLength;
  uint32_t evCount = seqEventCount;

  size_t n = 0;
  n += f.write((uint8_t*)&magic, 4);
  n += f.write((uint8_t*)&count, 4);
  n += f.write((uint8_t*)&evCount, 4);
  n += f.write((uint8_t*)seqServo, count * NSERVOS * sizeof(uint16_t));
  if (evCount) n += f.write((uint8_t*)seqEvents, evCount * sizeof(SeqEvent));
  f.close();

  // verification par relecture : une ecriture flash peut echouer
  // silencieusement, notamment si le systeme de fichiers est plein
  uint32_t attendu = 12 + count * NSERVOS * sizeof(uint16_t)
                        + evCount * sizeof(SeqEvent);
  File v = LittleFS.open(SEQ_FILE, "r");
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

uint32_t playLen() {
  return playLoop ? seqLoopLen : seqLength;
}

// Fondu de bouclage : le debut de la boucle est mixe avec la matiere
// situee juste apres le point de boucle, donc le raccord est continu et
// le robot ne "claque" pas a chaque tour.
float seqSampleAt(int32_t f, int servo) {
  uint32_t len = playLen();
  if (f < 0) f = 0;
  if ((uint32_t)f >= len) f = len - 1;

  float v = seqServo[f * NSERVOS + servo];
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
    fireEvent(evIdx);
    evIdx++;
  }

  int32_t i0 = (int32_t)playPos;
  int32_t i1 = i0 + 1;
  if ((uint32_t)i1 >= len) i1 = playLoop ? 0 : i0;
  float   fr = playPos - (float)i0;

  float alpha = 1.0f - expf(-dt / lissageTau());
  for (int i = 0; i < NSERVOS; i++) {
    float target = seqSampleAt(i0, i) * (1.0f - fr) + seqSampleAt(i1, i) * fr;
    servoUs[i] += (target - servoUs[i]) * alpha;
  }

  if (fini) {
    servoMode = MODE_DIRECT;      // les positions atteintes sont conservees
    stopAtEnd = false;
    Serial.println("[play] fin de sequence");
  }
}


// =====================================================================
// ======================     LED NEOPIXEL     =========================
// =====================================================================
// La luminosite est integree au RGB plutot que via setBrightness(), qui
// est destructif et degrade progressivement les couleurs a l'usage.
void applyLed(uint8_t r, uint8_t g, uint8_t b) {
  for (int i = 0; i < NUMPIXELS; i++) {
    pixels.setPixelColor(i, pixels.Color(r, g, b));
  }
  pixels.show();
}


// =====================================================================
// ======================   COMMANDES OSC     ==========================
// =====================================================================
typedef void (*CmdHandler)(int*, uint8_t);

struct CommandEntry {
  const char* name;
  CmdHandler  handler;
};

void cmdServo1(int* a, uint8_t n);
void cmdServo2(int* a, uint8_t n);
void cmdLed(int* a, uint8_t n);
void cmdMode(int* a, uint8_t n);
void cmdVitesse(int* a, uint8_t n);
void cmdAmplitude(int* a, uint8_t n);
void cmdLissage(int* a, uint8_t n);
void cmdRefresh(int* a, uint8_t n);
void cmdSetLimit(int* a, uint8_t n);
// --- /servo_hold <ms> : delai sans /servo avant reprise du mode ---
void cmdServoHold(int* a, uint8_t n) {
  if (n < 1) return;
  servoHoldMs = (uint32_t)constrain(a[0], 100, 30000);
  Serial.print("[servo_hold] "); Serial.print(servoHoldMs); Serial.println(" ms");
}

void cmdGetLimit(int* a, uint8_t n);
void cmdServoHold(int* a, uint8_t n);
void cmdSetLimitMin(int* a, uint8_t n);
void cmdSetLimitMax(int* a, uint8_t n);
void cmdResetLimit(int* a, uint8_t n);
void cmdRec(int* a, uint8_t n);
void cmdPlay(int* a, uint8_t n);
void cmdPlayEnd(int* a, uint8_t n);
void cmdSeqSave(int* a, uint8_t n);
void cmdSeqClear(int* a, uint8_t n);
void cmdSeqInfo(int* a, uint8_t n);

CommandEntry commandTable[] = {
  { "/servo1",    cmdServo1 },
  { "/servo2",    cmdServo2 },
  { "/led",       cmdLed },
  { "/mode",      cmdMode },
  { "/vitesse",   cmdVitesse },
  { "/nervosite", cmdVitesse },
  { "/amplitude", cmdAmplitude },
  { "/lissage",   cmdLissage },
  { "/refresh",   cmdRefresh },
  { "/set_limit", cmdSetLimit },
  { "/get_limit", cmdGetLimit },
  { "/set_limit_min", cmdSetLimitMin },
  { "/set_limit_max", cmdSetLimitMax },
  { "/reset_limit",   cmdResetLimit },
  { "/servo_hold",    cmdServoHold },
  { "/rec",       cmdRec },
  { "/play",      cmdPlay },
  { "/play_end",  cmdPlayEnd },
  { "/seq_save",  cmdSeqSave },
  { "/seq_clear", cmdSeqClear },
  { "/seq_info",  cmdSeqInfo },
};

const uint8_t COMMAND_COUNT = sizeof(commandTable) / sizeof(commandTable[0]);


void receiveOsc() {
  int packetSize = Udp.parsePacket();
  if (packetSize <= 0) return;
  if (packetSize > 256) {
    while (Udp.available()) Udp.read();
    return;
  }

  static OSCMessage msg;
  msg.empty();
  while (packetSize--) msg.fill(Udp.read());

  if (!msg.hasError()) dispatchOsc(msg);

  Udp.flush();
  yield();
}

void dispatchOsc(OSCMessage &msg) {
  char adresse[24];
  msg.getAddress(adresse, 0, sizeof(adresse) - 1);

  // Les deux tableaux sont remplis pour chaque argument numerique, quel
  // que soit son type d'origine : une commande entiere fonctionne donc
  // meme si Open Stage Control envoie 50.0 au lieu de 50.
  argCount = 0;
  for (int i = 0; i < msg.size() && argCount < MAX_ARGS; i++) {
    if (msg.isInt(i)) {
      intArgs[argCount]   = msg.getInt(i);
      floatArgs[argCount] = (float)msg.getInt(i);
      argCount++;
    } else if (msg.isFloat(i)) {
      floatArgs[argCount] = msg.getFloat(i);
      intArgs[argCount]   = (int)lroundf(msg.getFloat(i));
      argCount++;
    }
  }

  for (uint8_t i = 0; i < COMMAND_COUNT; i++) {
    if (strcmp(adresse, commandTable[i].name) == 0) {
      commandTable[i].handler(intArgs, argCount);
      return;
    }
  }

  Serial.print("Commande inconnue: "); Serial.println(adresse);
}


// ====== PING ======
void sendPing() {
  uint32_t now = millis();
  if (now - lastPing < pingIntervalMs) return;
  lastPing = now;

  if (WiFi.status() != WL_CONNECTED) return;

    String adresse = "/ping/" + String(hostValue);
  OSCMessage ping(adresse.c_str());
    ping.add((int32_t)1);
  Udp.beginPacket(pingIp, pingPort);
  ping.send(Udp);
  Udp.endPacket();
  ping.empty();
}


// =====================================================================
// ======================     HANDLERS        ==========================
// =====================================================================
void cmdServoDirect(int index, int us) {
  armerRepriseServo();          // prise de main temporaire si on est en mode 1 ou 2
  if (servoMode != MODE_DIRECT) {
    // on reprend la main a partir de la position atteinte, sans saut
    for (int i = 0; i < NSERVOS; i++) servoTarget[i] = lastWritten[i];
    servoMode = MODE_DIRECT;
  }
  servoTarget[index] = constrain(us, US_ABS_MIN, US_ABS_MAX);
}

void cmdServo1(int* a, uint8_t n) { if (n >= 1) cmdServoDirect(0, a[0]); }
void cmdServo2(int* a, uint8_t n) { if (n >= 1) cmdServoDirect(1, a[0]); }

void cmdLed(int* a, uint8_t n) {
  if (n < 4) return;
  float scale = constrain(a[3], 0, 255) / 255.0f;
  uint8_t r = constrain(a[0], 0, 255) * scale;
  uint8_t g = constrain(a[1], 0, 255) * scale;
  uint8_t b = constrain(a[2], 0, 255) * scale;

  applyLed(r, g, b);
  recordEvent(EV_LED, r, g, b);
}

void cmdMode(int* a, uint8_t n) {
  if (n < 1) return;
  int m = constrain(a[0], 0, 2);
  if (n >= 2) intensite = constrain(a[1], 0, 100);

  if (m == MODE_DIRECT) {
    servoMode = MODE_DIRECT;
    Serial.println("[mode] 0 (direct)");
  } else {
    setServoMode(m);
  }
}

void cmdVitesse(int* a, uint8_t n) {
  if (n < 1) return;
  intensite = constrain(a[0], 0, 100);
  Serial.print("[vitesse] "); Serial.println(intensite);
}

// --- /lissage <0..100> : 0 = reaction immediate, 100 = tres coulant ---
void cmdLissage(int* a, uint8_t n) {
  if (n < 1) return;
  lissage = constrain(a[0], 0, 100);
  Serial.print("[lissage] "); Serial.print(lissage);
  Serial.print(" -> tau="); Serial.print(lissageTau() * 1000.0f, 0);
  Serial.println(" ms");
}

// --- /refresh <50..333> : frequence de rafraichissement des servos ---
// Permet de trouver la limite du servo sans recompiler. Si le bras se met
// a vibrer ou chauffer, redescendre.
void cmdRefresh(int* a, uint8_t n) {
  if (n < 1) return;
  servoRefreshHz = constrain(a[0], 50, 333);

  for (int i = 0; i < NSERVOS; i++) {
    ledcChangeFrequency(SERVO_PIN[i], servoRefreshHz, SERVO_LEDC_BITS);
    writeServo(i, servoUs[i]);        // reapplique avec la nouvelle echelle
  }

  Serial.print("[refresh] "); Serial.print(servoRefreshHz);
  Serial.print(" Hz, pas=");
  Serial.print((1000000.0f / servoRefreshHz) / SERVO_TICKS, 2);
  Serial.println(" us");
}

void cmdAmplitude(int* a, uint8_t n) {
  if (n < 1) return;
  amplitudePct = constrain(a[0], 0, 100);
  Serial.print("[amplitude] "); Serial.println(amplitudePct);
}

// --- /set_limit <servo 1|2> <min> <max> en microsecondes ---
void cmdSetLimit(int* a, uint8_t n) {
  if (n < 3) return;

  int s = a[0] - 1;
  if (s < 0 || s >= NSERVOS) { Serial.println("[limit] servo inconnu"); return; }

  int mn = constrain(a[1], US_ABS_MIN, US_ABS_MAX);
  int mx = constrain(a[2], US_ABS_MIN, US_ABS_MAX);
  if (mn > mx) { int t = mn; mn = mx; mx = t; }
  if (mx - mn < 10) mx = mn + 10;      // evite une course nulle

  limitMin[s] = mn;
  limitMax[s] = mx;
  saveLimits();

  servoUs[s]  = constrain(servoUs[s],  (float)mn, (float)mx);
  servoTarget[s] = constrain(servoTarget[s], (float)mn, (float)mx);
  jerkTarget[s]  = constrain(jerkTarget[s],  (float)mn, (float)mx);
  writeServo(s, servoUs[s]);
}

// --- /set_limit_min [servo] et /set_limit_max [servo] ---
// Apprentissage par demonstration : on amene l'axe a la position voulue,
// puis on capture sa largeur d'impulsion courante comme borne.
void captureLimit(int* a, uint8_t n, bool estMin) {
  int s = (n >= 1) ? a[0] - 1 : 0;
  if (s < 0 || s >= NSERVOS) { Serial.println("[limit] servo inconnu"); return; }

  int us = (int)lroundf(lastWritten[s]);

  if (estMin) {
    if (us >= limitMax[s]) { Serial.println("[limit] position >= max, ignore"); return; }
    limitMin[s] = us;
  } else {
    if (us <= limitMin[s]) { Serial.println("[limit] position <= min, ignore"); return; }
    limitMax[s] = us;
  }

  saveLimits();
  Serial.print("[limit] servo"); Serial.print(s + 1);
  Serial.print(estMin ? " min=" : " max="); Serial.println(us);
}

// --- /reset_limit [servo] : rouvre la course complete ---
// Sans argument, les deux axes sont remis au maximum.
void cmdResetLimit(int* a, uint8_t n) {
  int deb = 0, fin = NSERVOS - 1;
  if (n >= 1) {
    int s = a[0] - 1;
    if (s < 0 || s >= NSERVOS) { Serial.println("[limit] servo inconnu"); return; }
    deb = fin = s;
  }

  for (int i = deb; i <= fin; i++) {
    limitMin[i] = US_ABS_MIN;
    limitMax[i] = US_ABS_MAX;
  }
  saveLimits();

  Serial.print("[limit] remises au maximum : ");
  Serial.print(US_ABS_MIN); Serial.print(" / "); Serial.println(US_ABS_MAX);
}

void cmdSetLimitMin(int* a, uint8_t n) { captureLimit(a, n, true); }
void cmdSetLimitMax(int* a, uint8_t n) { captureLimit(a, n, false); }

void cmdGetLimit(int* a, uint8_t n) {
  for (int i = 0; i < NSERVOS; i++) {
    Serial.print("[limit] servo"); Serial.print(i + 1);
    Serial.print(" min="); Serial.print(limitMin[i]);
    Serial.print(" max="); Serial.println(limitMax[i]);
  }
}

void cmdRec(int* a, uint8_t n) {
  if (n < 1) return;

  if (a[0] != 0) {
    servoMode     = MODE_DIRECT;
    annulerRepriseServo();
    seqLength     = 0;
    seqEventCount = 0;
    recording     = true;
    lastServoUpdate = millis();
    Serial.print("[rec] enregistrement, max ");
    Serial.print(SEQ_MAX_FRAMES / (float)SEQ_RATE_HZ, 0);
    Serial.println(" s");
  } else {
    if (!recording) return;
    recording = false;
    finishRecording();
  }
}

// --- /play <1|0> [vitesse %] [boucle 1|0] ---
void cmdPlay(int* a, uint8_t n) {
  if (n < 1) return;

  if (a[0] != 0) {
    if (seqLength < 2) { Serial.println("[play] aucune sequence"); return; }
    if (recording) { recording = false; finishRecording(); }

    if (n >= 2) playSpeed = constrain(a[1], 10, 400);
    playLoop = (n >= 3) ? (a[2] != 0) : true;

    computeLoopPoints();
    playPos   = 0.0f;
    evIdx     = 0;
    stopAtEnd = false;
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
void cmdPlayEnd(int* a, uint8_t n) {
  if (servoMode != MODE_REPLAY) { Serial.println("[play] pas en lecture"); return; }
  stopAtEnd = true;
  Serial.println("[play] arret programme en fin de sequence");
}

void cmdSeqSave(int* a, uint8_t n) { saveSequence(); }

void cmdSeqClear(int* a, uint8_t n) {
  recording     = false;
  seqLength     = 0;
  seqLoopLen    = 0;
  seqEventCount = 0;
  evIdx         = 0;
  if (servoMode == MODE_REPLAY) servoMode = MODE_DIRECT;
  if (fsReady && LittleFS.exists(SEQ_FILE)) LittleFS.remove(SEQ_FILE);
  Serial.println("[seq] effacee");
}

void cmdSeqInfo(int* a, uint8_t n) {
  Serial.print("[seq] duree=");
  Serial.print(seqLength / (float)SEQ_RATE_HZ, 1);
  Serial.print(" s  trames="); Serial.print(seqLength);
  Serial.print("/"); Serial.print(SEQ_MAX_FRAMES);
  Serial.print("  ev="); Serial.print(seqEventCount);
  Serial.print("  rec="); Serial.print(recording);
  Serial.print("  mode="); Serial.println(servoMode);
}
