//#include <Servo.h> 
#include <PWMServo.h>
#include "Arduino.h"
#include <Adafruit_NeoPixel.h>


const int BUFFER_SIZE = 11;
char data[BUFFER_SIZE];
#define DirectionPin 	(22u)
#define BaudRate  		(1000000ul)
#define ID				(1u)
#define PIN_led        23
#define NUMPIXELS 5

PWMServo servo1,servo2,servo3,servo4,servo5,servo6;
int data1 =90,data2=90,data3=90,data4=90,data5=90,data6=90,data7=0,data8=0,data9=0,data10=0;
Adafruit_NeoPixel pixels(NUMPIXELS, PIN_led, NEO_GRB + NEO_KHZ800);

unsigned char serial_buffer[2000];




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


void setup() {
Serial1.begin(115200);


pixels.begin();

servo1.attach(2);
servo2.attach(3);
servo3.attach(4);
servo4.attach(5);
servo5.attach(6);
servo6.attach(7);

pinMode(13,OUTPUT);
digitalWrite(13,HIGH);

pixels.clear();  // Set all pixel colors to 'off'
pixels.show();
/*for(int i=0; i<NUMPIXELS; i++) { // For each pixel...

    // pixels.Color() takes RGB values, from 0,0,0 up to 255,255,255
    pixels.setPixelColor(i, pixels.Color(255, 0, 0));
    pixels.show();   // Send the updated pixel colors to the hardware.

    delay(500);
}*/

}

void loop() {

if (Serial1.available() > 0) {


    
    Serial1.readBytes(data,BUFFER_SIZE);
   if (int(data[0])==255){
data1=data[1];
data2=data[2];
data3=data[3];
data4=data[4];
data5=data[5];
data6=data[6];
data7=data[7];
data8=data[8];
data9=data[9];
data10=data[10];


   }
}



servo1.write(data1);                 
servo2.write(data2); 
servo3.write(data3); 
servo4.write(data4); 
servo5.write(data5); 
servo6.write(data6); 
for(int i=0; i<NUMPIXELS; i++) {
pixels.setPixelColor(i, pixels.Color(data7, data8, data9));
pixels.setBrightness(data10);
}

pixels.show();

Serial1.flush();

}
