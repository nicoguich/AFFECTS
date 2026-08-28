#include "ESP8266WiFi.h"

const char* ssid = "Hoop"; //Enter SSID
const char* password = "hoophoop"; //Enter Password
const int LED_PIN = 2;  // LED sur GPIO2

void setup()
{ 
  Serial.begin(115200);
  // Connect to WiFi
  WiFi.begin(ssid, password);
    pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  while (WiFi.status() != WL_CONNECTED) 
  {
     delay(500);
     Serial.print("*");
  }
  
  Serial.println("");
  Serial.println("WiFi connection Successful");
  Serial.print("The IP Address of ESP8266 Module is: ");
  Serial.print(WiFi.localIP());// Print the IP address
}

void loop() 
{
 //digitalWrite(LED_PIN, HIGH);
}