#include <WiFi.h>
#include <WiFiUdp.h>
#include <OSCMessage.h>
#include <HardwareSerial.h>
#include <esp_wifi.h>   

HardwareSerial MySerial(0);

// ====== WIFI CONFIG ======
const char* ssid     = "belkin.259";
const char* password = "4a4c6468";
/*
const char* ssid     = "LABLAB_atelier";
const char* password = "boblebricoleur";
*/
// ====== OSC CONFIG ======
const int localOscPort = 8888;
const int outPort = 9000;
WiFiUDP Udp;


IPAddress outIp(192, 168, 2, 10);
int temps=0;

void setup() {
  MySerial.begin(115200);    
  Serial.begin(115200);


  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);                  
  esp_wifi_set_ps(WIFI_PS_NONE);          

  WiFi.config(
    IPAddress(192, 168, 2, 145),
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


void loop() {
  receiveOsc();

 if (millis()>temps+1000){
Udp.beginPacket(outIp, outPort);
 OSCMessage ping("/ping");
  ping.add((int32_t)1);
    ping.send(Udp); 
  Udp.endPacket();
  ping.empty();
   temps=millis();
 } 

}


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

  if (msg.hasError()) return;

  sendOscToSerial(msg);
}



void sendOscToSerial(OSCMessage &msg) {
  uint32_t now = millis();


  MySerial.print(msg.getAddress());
  MySerial.print(" ");

  Serial.print(msg.getAddress());
  Serial.print(" ");


  for (int i = 0; i < msg.size(); i++) {
    if (msg.isInt(i)) {
      MySerial.print(msg.getInt(i));
      Serial.print(msg.getInt(i));
    }
    else if (msg.isFloat(i)) {
      MySerial.print(msg.getFloat(i), 4);
      Serial.print(msg.getFloat(i), 4);
    }
    else if (msg.isString(i)) {
      char buffer[64];
      msg.getString(i, buffer, sizeof(buffer));
      MySerial.print(buffer);
      Serial.print(buffer);
    }

    if (i < msg.size() - 1) {
      MySerial.print(" ");
      Serial.print(" ");
    }
  }

  MySerial.println();
  Serial.println();

}
