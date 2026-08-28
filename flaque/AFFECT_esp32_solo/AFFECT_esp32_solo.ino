#include <ESP32Servo.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <OSCMessage.h>
#include <OSCBundle.h>   
#include <esp_wifi.h>   

boolean marche=0;
int angle_min=90,angle_max=90;
boolean cote_gauche=false;
uint32_t vitesse;
uint32_t temps;



Servo servo1,servo2;


//const char* ssid = "LABLAB_atelier";
//const char* ssid = "TAOTIE";
const char* ssid = "belkin.259";
//const char* ssid = "cloudtree";
//const char* password = "sandflies";
const char* password = "4a4c6468";
//const char* password = "hoophoop";
//const char* password = "boblebricoleur";

WiFiUDP Udp;
//const IPAddress destIp(192, 168, 2, 7); 
const int localPort = 8888;

const int LED_PIN = 8;  // LED sur GPIO2



void blink(int ms = 50) {
  digitalWrite(LED_PIN, HIGH);
  delay(ms);
  digitalWrite(LED_PIN, LOW);
}

void setup() {
  Serial.begin(115200);

    WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);                  
  esp_wifi_set_ps(WIFI_PS_NONE);    


  WiFi.config(IPAddress(192, 168, 2, 111), IPAddress(192, 168, 2, 1), IPAddress(255, 255, 255, 0));
 //WiFi.config(IPAddress(192, 168, 4, 110), IPAddress(192, 168, 4, 1), IPAddress(255, 255, 255, 0));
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




  servo1.attach(9);
  servo2.attach(21);

  servo1.write(90);
}

void loop() {
OSCMessage msg;




  int packetSize = Udp.parsePacket();
  if (packetSize > 0) {
    
    while (packetSize--) {
      msg.fill(Udp.read());
    }
  }
    if (!msg.hasError()) {
           
 
            msg.route("/servo1", drive_servo1);
            msg.route("/servo2", drive_servo2);
            msg.route("/marche", marche_auto);                    // message

       blink(20);  // flash rapide

      }


    }


void drive_servo1(OSCMessage &msg, int offset) {
  // if (msg.size() == 0 || !msg.isInt(0)) return;
  servo1.write(msg.getInt(0));
  marche=false; 
  //Serial.print("servo1 ");
  //Serial.println(msg.getInt(0));

}
void drive_servo2(OSCMessage &msg, int offset) {
  // if (msg.size() == 0 || !msg.isInt(0)) return;
  servo2.write(msg.getInt(0));
  marche=false; 
}



void marche_auto(OSCMessage &msg, int offset) {
   if (msg.size() == 0 || !msg.isInt(0)) return;
  marche=true;
  temps=millis();
  vitesse=long((msg.getInt(0)));
  angle_min= msg.getInt(1);
  angle_max= msg.getInt(2);
}
