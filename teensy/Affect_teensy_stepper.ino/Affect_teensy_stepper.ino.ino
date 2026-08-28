

#include <Servo.h> 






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

uint32_t temps=0;
boolean marche=0;
int angle_min=90,angle_max=90;
boolean cote_gauche=false;
uint32_t vitesse;





Servo servo_1;







void setup() {
  Serial.begin(115200);    
  Serial1.begin(115200); 

  pinMode(13,OUTPUT);
  digitalWrite(13,HIGH);

delay(300);
  Serial.println("Waveform Modulation Test");

servo_1.attach(2);


servo_1.write(90);                 




}


void loop() {
  readSerial1();
  processData();

  if (marche==true){
  if (millis()>temps+vitesse){
  if (cote_gauche==false){
  servo_1.write(angle_min);
  cote_gauche=true;
  temps=millis();
  }
 else{
  servo_1.write(angle_max);
  cote_gauche=false;
  temps=millis();
  }
}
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
  { "/marche",  ARG_INT,    .intHandler = marche_auto },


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
servo_1.write(args[0]);
marche=false;
}



void marche_auto(int* args, uint8_t count) {
 if (count < 1) return;
  marche=true;

  vitesse=long(args[0]);
  angle_min= args[1];
  angle_max= args[2];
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
