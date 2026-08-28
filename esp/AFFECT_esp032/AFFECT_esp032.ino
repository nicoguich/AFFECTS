#include <WiFi.h>
#include <WiFiUdp.h>
#include <OSCMessage.h>
#include <OSCBundle.h>   
const char* ssid = "LABLAB_atelier";
const char* password = "boblebricoleur";
//const char* ssid = "Hoop";
//const char* ssid = "belkin.259";
//const char* ssid = "Pwet";
//const char* password = "4a4c6468";
//const char* password = "hoophoop";

WiFiUDP Udp;
//const IPAddress destIp(192, 168, 2, 7); 
const int localPort = 8888;

const int LED_PIN = 2;  // LED sur GPIO2

class BufferPrint : public Print {
public:
  uint8_t *buf;
  int maxLen;
  int index;

  BufferPrint(uint8_t *b, int len) : buf(b), maxLen(len), index(0) {}

  size_t write(uint8_t b) override {
    if (index < maxLen) {
      buf[index++] = b;
      return 1;
    }
    return 0;
  }

  int size() { return index; }
};

void blink(int ms = 50) {
  digitalWrite(LED_PIN, HIGH);
  delay(ms);
  digitalWrite(LED_PIN, LOW);
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println( "hello");
  WiFi.config(IPAddress(192, 168, 4, 111), IPAddress(192, 168, 4, 1), IPAddress(255, 255, 255, 0));
 //WiFi.config(IPAddress(172, 20, 10, 11), IPAddress(172, 20, 10, 1), IPAddress(255, 255, 255, 0));
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) {
    blink(100);  // clignote tant qu'on n'est pas connecté
    delay(200);
  }

  Serial.println("\n✅ Connecté au WiFi");
  blink(500);  // flash long
  Udp.begin(localPort);
  Serial.print("📡 Écoute OSC sur UDP port ");
  Serial.println(localPort);
}

void loop() {


  int packetSize = Udp.parsePacket();
  if (packetSize > 0) {
    
         digitalWrite(LED_PIN, HIGH);
    OSCMessage msg;
    while (packetSize--) {
      msg.fill(Udp.read());
    }

    if (!msg.hasError()) {
      uint8_t buffer[256];
      BufferPrint bp(buffer, sizeof(buffer));
      msg.send(bp);

      int len = bp.size();

      if (len > 0 && len < 256) {
        // 🟡 Envoi avec header :
        // [0xAA][4 octets taille][contenu OSC]
        Serial.write(0xAA);                              // sync
        Serial.write((uint8_t*)&len, sizeof(len));       // taille
        Serial.write(buffer, len);                       // message

        Serial.print("📤 OSC envoyé : ");
        Serial.print(len);
        Serial.println(" octets");
      } else {
        Serial.println("⚠️ Message OSC trop gros ou vide");
         digitalWrite(LED_PIN, LOW);
      }
    } else {
      Serial.println("❌ Erreur OSC reçu");
      digitalWrite(LED_PIN, LOW);
    }
  }
  else{
    digitalWrite(LED_PIN, LOW);
  }
}
