//#include <Servo.h> 
#include <Servo.h>
#include "Arduino.h"
#include <Adafruit_NeoPixel.h>
#include <OneWire.h>
#include <DallasTemperature.h>


const int BUFFER_SIZE = 11;
char data[BUFFER_SIZE];
#define DirectionPin 	(22u)
#define BaudRate  		(1000000ul)
#define ID				(1u)
#define PIN_led        23
#define NUMPIXELS 45

// ====== DS18B20 CONFIG ======
#define ONE_WIRE_BUS_1 4
#define ONE_WIRE_BUS_2 5
#define TEMP_READ_INTERVAL 1000UL   // periode d'envoi (ms)
#define TEMP_CONVERSION_DELAY 750UL // temps de conversion 12 bits du DS18B20 (ms)

OneWire oneWire1(ONE_WIRE_BUS_1);
OneWire oneWire2(ONE_WIRE_BUS_2);
DallasTemperature tempSensor1(&oneWire1);
DallasTemperature tempSensor2(&oneWire2);

unsigned long lastTempRequestTime = 0;
bool tempConversionInProgress = false;

Servo servo_1,servo_2;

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

tempSensor1.begin();
tempSensor2.begin();
tempSensor1.setWaitForConversion(false); // lecture asynchrone (non bloquante)
tempSensor2.setWaitForConversion(false);
tempSensor1.setResolution(12);
tempSensor2.setResolution(12);

pixels.begin();

servo_1.attach(2);
servo_2.attach(3);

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

  readSerial1();
  processData();
  handleTemperatureSensors();
}


// ====== DS18B20 : lecture non bloquante, envoi toutes les secondes ======
void handleTemperatureSensors() {
  unsigned long now = millis();

  // Etape 1 : on lance une nouvelle conversion toutes les TEMP_READ_INTERVAL ms
  if (!tempConversionInProgress && (now - lastTempRequestTime >= TEMP_READ_INTERVAL)) {
    tempSensor1.requestTemperatures();
    tempSensor2.requestTemperatures();
    lastTempRequestTime = now;
    tempConversionInProgress = true;
  }

  // Etape 2 : une fois la conversion terminee (750ms plus tard), on lit et on envoie
  if (tempConversionInProgress && (now - lastTempRequestTime >= TEMP_CONVERSION_DELAY)) {
    float t1 = tempSensor1.getTempCByIndex(0);
    float t2 = tempSensor2.getTempCByIndex(0);

    Serial1.print("T1 ");
    Serial1.println(t1);
    Serial1.print("T2 ");
    Serial1.println(t2);

    tempConversionInProgress = false;
  }
}


// ====== COMMAND TABLE ======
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
   { "/led",  ARG_INT,    .intHandler = led },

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
    }

    else if (isdigit(token[0]) || token[0] == '-') {
      intArgs[argCount++] = atoi(token);
    }

    else {
      currentArgType = ARG_STRING;
      stringArgs[argCount++] = token;
    }
  }

  newMessage = true;
}



// ====== COMMAND HANDLERS ======
void cmdServo1(int* args, uint8_t count) {
  if (count < 1) return;
servo_1.writeMicroseconds(args[0]);

}

void cmdServo2(int* args, uint8_t count) {
 if (count < 1) return;
  servo_2.writeMicroseconds(args[0]); 
}

void led(int* args, uint8_t count) {


for(int i=0; i<NUMPIXELS; i++) {
pixels.setPixelColor(i, pixels.Color(args[0], args[1], args[2]));
pixels.setBrightness(args[3]);
}

pixels.show();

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


