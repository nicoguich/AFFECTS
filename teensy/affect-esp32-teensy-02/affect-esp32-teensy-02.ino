#include <WiFi.h>
#include <WiFiUdp.h>
#include <OSCMessage.h>
#include <HardwareSerial.h>
HardwareSerial MySerial(0);
// ====== WIFI CONFIG ======
const char* ssid     = "belkin.259";
const char* password = "4a4c6468";



// ====== OSC CONFIG ======
const int localOscPort = 8888;
uint8_t hostValue=1;
WiFiUDP Udp;
// ====== DIP SWITCH CONFIG ======
// DIP1->GPIO5, DIP2->GPIO4, DIP3->GPIO3, DIP4->GPIO2, DIP5->GPIO1, DIP6->GPIO0
// Autre côté du DIP au GND -> pull-up interne, fermé = LOW = bit à 1
// Ordre des poids : DIP1 = bit de poids fort (MSB), DIP6 = bit de poids faible (LSB)
// Valeur hôte = 100 + valeur DIP (plage .100 à .163)
const uint8_t dipPins[6] = {7, 6, 5, 4, 3, 2};
const uint8_t IP_BASE = 100;
uint8_t dipValue = 0;
// ====== PING CONFIG ======
IPAddress pingIp(192, 168, 2, 10);
int pingPort = 9005; // recalculé selon le DIP dans setup()
uint32_t lastPing = 0;
const uint32_t pingIntervalMs = 1000;
// ====== TIMING ======
uint32_t lastSend = 0;
const uint32_t sendIntervalMs = 0; // limite série
// ====== RETOUR TEENSY -> OSC ======
// La Teensy emet "/bat <pourcent> <tension>" une fois par seconde sur sa
// liaison serie. On memorise la derniere valeur recue et on la renvoie en
// OSC au meme rythme que le ping, ce qui garantit une cadence reguliere
// meme si la trame serie arrive avec un leger decalage.
char    rxBuf[64];
uint8_t rxIdx = 0;
int32_t batPercent = -1;      // -1 = aucune valeur recue pour l'instant
                              // int32_t explicite : sur ESP32, add(int) est ambigu
float   batVoltage = 0.0f;
// ====== DIP READ ======
uint8_t readDip() {
  uint8_t value = 0;
  for (uint8_t i = 0; i < 6; i++) {
    // fermé (LOW) = bit à 1 ; DIP1 en MSB
    if (digitalRead(dipPins[i]) == LOW) {
      value |= (1 << (5 - i));
    }
  }
  return value;
}
// ====== SETUP ======
void setup() {
  MySerial.begin(115200);
  Serial.begin(115200);

  // Configuration des broches DIP en entrée avec pull-up
  for (uint8_t i = 0; i < 6; i++) {
    pinMode(dipPins[i], INPUT_PULLUP);
  }
  delay(10); // laisse le temps aux pull-up de stabiliser les niveaux
  dipValue = readDip();
//dipValue = 18;
  // Valeur hôte = base 100 + DIP (plage .100 à .163)
  hostValue = IP_BASE + dipValue;

  Serial.print("Valeur DIP : ");
  Serial.println(dipValue);
  Serial.print("Valeur hote : ");
  Serial.println(hostValue);

  // Adresse IP et port d'envoi calculés depuis le DIP
  IPAddress localIp(192, 168, 2, hostValue);
  

  Serial.print("IP locale : ");
  Serial.println(localIp);
  Serial.print("Port d'envoi ping : ");
  Serial.println(pingPort);

  WiFi.config(
    localIp,
    IPAddress(192, 168, 2, 1),
    IPAddress(255, 255, 255, 0)
  );
  WiFi.begin(ssid, password);
  Serial.print("Connexion WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nWiFi connecté");
  Serial.print("Adresse IP : ");
  Serial.println(WiFi.localIP());
  Udp.begin(localOscPort);
  Serial.print("En écoute OSC sur le port ");
  Serial.println(localOscPort);
}
// ====== LOOP ======
void loop() {
  receiveOsc();
  readTeensy();
  sendPing();
}
// ====== LECTURE SERIE DEPUIS LA TEENSY ======
void readTeensy() {
  while (MySerial.available()) {
    char c = MySerial.read();

    if (c == '\n') {
      rxBuf[rxIdx] = '\0';
      parseTeensyLine(rxBuf);
      rxIdx = 0;
    }
    else if (c != '\r' && rxIdx < sizeof(rxBuf) - 1) {
      rxBuf[rxIdx++] = c;
    }
  }
}
void parseTeensyLine(char* line) {
  if (strncmp(line, "/bat", 4) != 0) return;

  char* tok = strtok(line, " ");        // "/bat"
  tok = strtok(NULL, " ");
  if (!tok) return;
  int p = atoi(tok);

  tok = strtok(NULL, " ");
  float v = tok ? atof(tok) : 0.0f;

  batPercent = (int32_t)constrain(p, 0, 100);
  batVoltage = v;
}
// ====== PING SEND ======
void sendPing() {
  uint32_t now = millis();
  if (now - lastPing < pingIntervalMs) return;
  lastPing = now;
  String adresse = "/ping/" + String(hostValue);
  OSCMessage ping(adresse.c_str());
  ping.add((int32_t)1);
  Udp.beginPacket(pingIp, pingPort);
  ping.send(Udp);
  Udp.endPacket();
  ping.empty();

  // etat batterie, envoye au meme rythme que le ping
  if (batPercent >= 0) {
    String adresse = "/bat/" + String(hostValue);
    OSCMessage bat(adresse.c_str());
    bat.add((int32_t)batPercent);
    bat.add((float)batVoltage);
    Udp.beginPacket(pingIp, pingPort);
    bat.send(Udp);
    Udp.endPacket();
    bat.empty();
  }
}
// ====== OSC RECEIVE ======
void receiveOsc() {
  int packetSize = Udp.parsePacket();
  if (packetSize <= 0) return;
  if (packetSize > 256) {
    while (Udp.available()) Udp.read();
    return;
  }
  static OSCMessage msg;
  msg.empty();
  while (packetSize--) {
    msg.fill(Udp.read());
  }
  if (!msg.hasError()) {
    sendOscToSerial(msg);
  }
  Udp.flush();
  yield();
}
// ====== SERIAL RELAY ======
void sendOscToSerial(OSCMessage &msg) {
  uint32_t now = millis();
  if (now - lastSend < sendIntervalMs) return;
  // adresse
  MySerial.print(msg.getAddress());
  MySerial.print(" ");
  //  Serial.print(msg.getAddress());
  //Serial.print(" ");
  // arguments
  for (int i = 0; i < msg.size(); i++) {
    if (msg.isInt(i)) {
      MySerial.print(msg.getInt(i));
    //  Serial.print(msg.getInt(i));
    }
    else if (msg.isFloat(i)) {
      MySerial.print(msg.getFloat(i), 4);
      //Serial.print(msg.getFloat(i), 4);
    }
    else if (msg.isString(i)) {
      char buffer[64];
      msg.getString(i, buffer, sizeof(buffer));
      MySerial.print(buffer);
      //Serial.print(buffer);
    }
    if (i < msg.size() - 1) {
      MySerial.print(" ");
      //Serial.print(" ");
    }
  }
  MySerial.println();
  //Serial.println();
  lastSend = now;
}