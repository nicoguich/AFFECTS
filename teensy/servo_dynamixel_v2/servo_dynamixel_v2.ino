// ============================================================
//  Servo oscillant (inverse) + 2 Dynamixel AX-12A — NON-BLOQUANT
//  Mode roue permanent. Confirmation + retry sur start/stop.
//  Detection d'arrivee basee sur distance reelle parcourue
//  (plus robuste que la verification de zone/cible directe).
//  SN74HC241DWR | Teensy 4.0 | TX4(17)/RX4(16) | DIR : pin 15
// ============================================================

#include <Servo.h>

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
#define ID_GAUCHE  1u
#define ID_DROITE  2u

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
// roues ne bougent pas. Pilotable via la commande /roues <0|1>.
bool rouesActives = true;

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

// Actionnement des Dynamixel (commande /dxl 0|1).
// Si false, le servo oscillant continue de bouger mais les roues
// ne sont plus declenchees.
bool dxlEnabled = true;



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

// ====== SERVO OSCILLANT ======
Servo    servo_1;
uint32_t temps = 0;
boolean  marche = false;
int      angle_min = 90, angle_max = 90;
boolean  cote_gauche = false;
uint32_t vitesse = 0;

// Ecrit le servo en sens INVERSE : la logique de detection
// (deadband, triggerServoSide) continue d'utiliser l'angle
// LOGIQUE d'origine, seule la commande physique est inversee.
void writeServo(int logicalAngle) {
  int physicalAngle = 180 - logicalAngle;
  servo_1.write(physicalAngle);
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


  servo_1.attach(2);
  writeServo(90);

  // Recalage initial : chaque roue rejoint sa position cle la plus
  // proche (avec test de zone morte), puis repasse en mode roue.
  homeAllWheels();

  Serial.println();
  Serial.println("Commandes : /servo1 <angle> | /marche <ms> <min> <max>");
  Serial.println("            /reverse <0|1> | /roues <0|1> | /home");
}

// ============================================================
void loop() {
  readSerial1();
  processData();

  if (marche) {
    if (millis() > temps + vitesse) {
      if (!cote_gauche) {
        writeServo(angle_min);
        int currentAngle = angle_min;
        cote_gauche = true;
        temps = millis();
        triggerServoSide(currentAngle);
      } else {
        writeServo(angle_max);
        int currentAngle = angle_max;
        cote_gauche = false;
        temps = millis();
        triggerServoSide(currentAngle);
      }
    }
  }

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

CommandEntry commandTable[] = {
  { "/servo1",  ARG_INT, .intHandler = cmdServo1   },
  { "/marche",  ARG_INT, .intHandler = marche_auto },
  { "/reverse", ARG_INT, .intHandler = cmdReverse  },
  { "/roues",   ARG_INT, .intHandler = cmdRoues    },
  { "/home",    ARG_INT, .intHandler = cmdHome     },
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
  while ((token = strtok(NULL, " ")) != NULL && argCount < MAX_ARGS) {
    if (strchr(token, '.') != nullptr) {
      currentArgType = ARG_FLOAT;
      floatArgs[argCount++] = atof(token);
    } else if (isdigit(token[0]) || token[0] == '-') {
      intArgs[argCount++] = atoi(token);
    } else {
      currentArgType = ARG_STRING;
      stringArgs[argCount++] = token;
    }
  }
  newMessage = true;
}

void cmdServo1(int* args, uint8_t count) {
  if (count < 1) return;
  writeServo(args[0]);
  marche = false;
  triggerServoSide(args[0]);
}

void marche_auto(int* args, uint8_t count) {
  if (count < 1) return;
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
