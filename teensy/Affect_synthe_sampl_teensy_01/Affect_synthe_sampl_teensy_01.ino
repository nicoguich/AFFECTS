#include "SampleIncludes.h"
#include <Audio.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <SerialFlash.h>
#include <Servo.h> 
#include <Adafruit_NeoPixel.h>


const int waveformTypes[] = {
  WAVEFORM_SINE,
  WAVEFORM_SAWTOOTH,
  WAVEFORM_BANDLIMIT_SAWTOOTH,
  WAVEFORM_SAWTOOTH_REVERSE,
  WAVEFORM_BANDLIMIT_SAWTOOTH_REVERSE,
  WAVEFORM_SQUARE,
  WAVEFORM_BANDLIMIT_SQUARE,
  WAVEFORM_TRIANGLE,
  WAVEFORM_TRIANGLE_VARIABLE,
  WAVEFORM_ARBITRARY,
  WAVEFORM_PULSE,
  WAVEFORM_BANDLIMIT_PULSE,
  WAVEFORM_SAMPLE_HOLD
};
const int waveformCount = sizeof(waveformTypes) / sizeof(int);
#define PIN_led        23
#define NUMPIXELS 4

Adafruit_NeoPixel pixels(NUMPIXELS, PIN_led,  NEO_GRB + NEO_KHZ800);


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





// GUItool: begin automatically generated code
AudioSynthWaveformSine   sine1;          //xy=62.5,20
AudioSynthWaveformSine   sine2;          //xy=62.5,55
AudioPlayMemory          playMem1;       //xy=62.5,92
AudioPlayMemory          playMem2;       //xy=63.5,127
AudioMixer4              mixer3;         //xy=232,279
AudioSynthWaveformModulated waveformMod1;   //xy=249,50
AudioEffectGranular      granular1;      //xy=381,278
AudioFilterBiquad        biquad1;        //xy=397,50
AudioEffectEnvelope      envelope1;      //xy=534,51
AudioMixer4              mixer1;         //xy=612,153
AudioEffectFreeverb      freeverb1;      //xy=714,81
AudioMixer4              mixer2;         //xy=858,178
AudioAmplifier           amp1;           //xy=1000,178
AudioOutputI2S           i2s1;           //xy=1153,178
AudioConnection          patchCord1(sine1, 0, waveformMod1, 0);
AudioConnection          patchCord2(sine2, 0, waveformMod1, 1);
AudioConnection          patchCord3(playMem1, 0, mixer1, 0);
AudioConnection          patchCord4(playMem1, 0, mixer3, 1);
AudioConnection          patchCord5(playMem2, 0, mixer1, 1);
AudioConnection          patchCord6(playMem2, 0, mixer3, 0);
AudioConnection          patchCord7(mixer3, granular1);
AudioConnection          patchCord8(waveformMod1, biquad1);
AudioConnection          patchCord9(granular1, 0, mixer1, 3);
AudioConnection          patchCord10(biquad1, envelope1);
AudioConnection          patchCord11(envelope1, 0, mixer1, 2);
AudioConnection          patchCord12(mixer1, freeverb1);
AudioConnection          patchCord13(mixer1, 0, mixer2, 1);
AudioConnection          patchCord14(freeverb1, 0, mixer2, 0);
AudioConnection          patchCord15(mixer2, amp1);
AudioConnection          patchCord16(amp1, 0, i2s1, 0);
AudioConnection          patchCord17(amp1, 0, i2s1, 1);
AudioControlSGTL5000     sgtl5000_1;     //xy=366,364
// GUItool: end automatically generated code



#define GRANULAR_MEMORY_SIZE 4096
DMAMEM int16_t granularMemory[GRANULAR_MEMORY_SIZE];



int current_waveform=0;

extern const int16_t myWaveform[256];  // defined in myWaveform.ino

  // === Samples ===
struct SampleEntry {
  const char* name;
  const unsigned int* data;
};

#define SAMPLE(name) { #name, AudioSample##name },
SampleEntry samples[] = {
  #include "SampleList.h"
};
#undef SAMPLE
const int sampleCount = sizeof(samples) / sizeof(SampleEntry);


Servo servo_1,servo_2;







void setup() {
  Serial.begin(115200);    
  Serial1.begin(115200); 


pixels.begin();

  pinMode(13,OUTPUT);
  digitalWrite(13,HIGH);

delay(300);
  Serial.println("Waveform Modulation Test");

    // Butterworth filter, 12 db/octave
  biquad1.setHighpass(0, 200, 0.707);
  
  // Audio connections require memory to work.  For more
  // detailed information, see the MemoryAndCpuUsage example
  AudioMemory(12);

  // Comment these out if not using the audio adaptor board.
  sgtl5000_1.enable();
  sgtl5000_1.volume(0.6); // caution: very loud - use oscilloscope only!

  // Confirgure both to use "myWaveform" for WAVEFORM_ARBITRARY
  //waveformMod1.arbitraryWaveform(myWaveform, 172.0);

  // Configure for middle C note without modulation
  //waveformMod1.frequency(100.63);
  waveformMod1.amplitude(0.6);
  sine1.frequency(20.3); // Sine waves are low frequency oscillators (LFO)
  sine2.frequency(1.2);

  current_waveform = WAVEFORM_SINE;
  waveformMod1.begin(current_waveform);
  waveformMod1.frequencyModulation(1);

  envelope1.attack(300);
  envelope1.decay(0);
  envelope1.release(200);

  granular1.begin(granularMemory, GRANULAR_MEMORY_SIZE);
  granular1.setSpeed(1.5);


amp1.gain(1.);
freeverb1.roomsize(0.);
freeverb1.damping(0.);

 mixer2.gain(0,0.);
 mixer2.gain(1,1.);
servo_1.attach(2);
servo_2.attach(3);

servo_1.write(90);                 
servo_2.write(90);

  // uncomment to try modulating phase instead of frequency
  //waveformMod1.phaseModulation(720.0); 

  pixels.clear();  // Set all pixel colors to 'off'
pixels.show();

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
  { "/servo2",  ARG_INT,    .intHandler = cmdServo2 },
  { "/marche",  ARG_INT,    .intHandler = marche_auto },

  { "/sine1",   ARG_FLOAT,  .floatHandler = handleSine1 },
  { "/sine2",   ARG_FLOAT,  .floatHandler = handleSine2 },
  { "/vol",     ARG_FLOAT,  .floatHandler = volumeG },
  { "/vol1",    ARG_FLOAT,  .floatHandler = volume1 },
  { "/rev",     ARG_FLOAT,  .floatHandler = reverbe },
  { "/waveformMod1", ARG_FLOAT, .floatHandler = handlewaveformMod1 },

  { "/envelope", ARG_INT,   .intHandler = handleEnvelope },
  { "/NoteEnv",  ARG_INT,   .intHandler = NoteEnv },
  { "/waveform", ARG_INT,   .intHandler = handleWaveform },
  { "/grane",    ARG_INT,   .intHandler = grane },

  { "/sample1", ARG_STRING, .stringHandler = handleSample1 },
  { "/sample2", ARG_STRING, .stringHandler = handleSample2 },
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
servo_1.write(args[0]);
marche=false;
}

void cmdServo2(int* args, uint8_t count) {
 if (count < 1) return;
  servo_2.write(args[0]); 
  marche=false;
}

void marche_auto(int* args, uint8_t count) {
 if (count < 1) return;
  marche=true;

  vitesse=long(args[0]);
  angle_min= args[1];
  angle_max= args[2];
}

void handleSine1(float* args, uint8_t count) {
  if (count < 1) return;
  float freq = args[0];
  sine1.frequency(freq);
  Serial.print("[/sine1] Fréquence modifiée : ");
  Serial.println(freq);
}

void led(int* args, uint8_t count) {


  if (count < 4) return;

  float scale = constrain(args[3], 0, 255) / 255.0;
  uint8_t r = constrain(args[0], 0, 255) * scale;
  uint8_t g = constrain(args[1], 0, 255) * scale;
  uint8_t b = constrain(args[2], 0, 255) * scale;

  for (int i = 0; i < NUMPIXELS; i++) {
    pixels.setPixelColor(i, pixels.Color(r, g, b));
  }
  pixels.show();
}

void handleSine2(float* args, uint8_t count) {
 if (count < 1) return;
  float freq = args[0];
  sine2.frequency(freq);
  Serial.print("[/sine2] Fréquence modifiée : ");
  Serial.println(freq);
}


void volumeG(float* args, uint8_t count) {
 if (count < 1) return;
  float vol = args[0];
  amp1.gain(vol);
  Serial.print("[/vol] volume modifié : ");
  Serial.println(vol);
}


void volume1(float* args, uint8_t count) {
 if (count < 1) return;
  float ch =args[0];
  float vol1 = args[1];
  mixer1.gain(ch,vol1);
  Serial.print("[/vol] volume modifié : ");
  Serial.println(vol1);
}

void reverbe(float* args, uint8_t count) {
 if (count < 1) return;
  float volRev = args[0];
  float sizeroom = args[1];
  float dampamount = args[2];
  freeverb1.roomsize(sizeroom);
  freeverb1.damping(dampamount);
  mixer2.gain(0,volRev);
  
  Serial.print("[/rev] reverbe modifié : ");
  Serial.println(sizeroom);
}

void handlewaveformMod1(float* args, uint8_t count) {
 if (count < 1) return;
  float freq = args[0];
  waveformMod1.frequency(freq);
  Serial.print("[/waveformMod1] Fréquence modifiée : ");
  Serial.println(freq); 
}

void handleEnvelope(int* args, uint8_t count) {
 if (count < 1) return;

    // Renommage des variables pour éviter la confusion avec les méthodes d'enveloppe
    int envAttack = args[0];  // Nom modifié
    int envDecay = args[1];   // Nom modifié
    int envRelease = args[2]; // Nom modifié

    // Mise à jour des paramètres de l'enveloppe
    envelope1.attack(envAttack);  // Utilisation de la méthode `attack()`
    envelope1.decay(envDecay);    // Utilisation de la méthode `decay()`
    envelope1.release(envRelease); // Utilisation de la méthode `release()`

    Serial.print("[/envelope] Attack: "); Serial.print(envAttack);
    Serial.print("  Decay: "); Serial.print(envDecay);
    Serial.print("  Release: "); Serial.println(envRelease);

}


void NoteEnv(int* args, uint8_t count) {
 if (count < 1) return;
    int noteState = args[0];
    if (noteState == 1) {
      envelope1.noteOn();  // Activer l'enveloppe
      //waveformMod1.noteOn();  // Lancer la forme d'onde si besoin
      Serial.println("[/Note] 🎵 note ON");
    } else if (noteState == 0) {
      envelope1.noteOff();  // Désactiver l'enveloppe
     // waveformMod1.noteOff();  // Arrêter la forme d'onde si nécessaire
      Serial.println("[/Note] 🛑 note OFF");
    }
  
}

void handleWaveform(int* args, uint8_t count) {
 if (count < 1) return;
    int index = args[0];
    if (index >= 0 && index < waveformCount) {
      float currentFreq = 440.0;  // Valeur par défaut
      float currentAmp = 1.0;

      // Facultatif : si tu veux conserver la fréquence/amplitude actuelle
      // currentFreq = waveformMod1.frequency(); <-- pas dispo, donc utilise une variable globale si besoin
      // currentAmp = waveformMod1.amplitude(); <-- pas dispo non plus

      waveformMod1.begin(currentAmp, currentFreq, waveformTypes[index]);

      Serial.print("[/waveform] Forme changée : ");
      Serial.println(index);
    } else {
      Serial.println("⚠️ Index de forme d’onde invalide");
    }
  
}


void handleSample1(char** args, uint8_t count) {
  if (count < 1) return;

   char* sampleName = args[0];
  for (int i = 0; sampleName[i]; i++) {
    if (sampleName[i] == '\r' || sampleName[i] == '\n') {
      sampleName[i] = '\0';
      break;
    }
  }

  

  for (int i = 0; i < sampleCount; i++) {


    if (strcmp(sampleName, samples[i].name) == 0) {
      playMem1.play(samples[i].data);
      break;
    }
  }
}

void handleSample2(char** args, uint8_t count) {
 if (count < 1) return;

   char* sampleName = args[0];
  for (int i = 0; sampleName[i]; i++) {
    if (sampleName[i] == '\r' || sampleName[i] == '\n') {
      sampleName[i] = '\0';
      break;
    }
  }

  for (int i = 0; i < sampleCount; i++) {
    if (strcmp(sampleName, samples[i].name) == 0) {
playMem2.play(samples[i].data);
      break;  // trouvé, on arrête ici
    }
  }
}

void grane(int* args, uint8_t count) {
 if (count < 1) return;
  granular1.stop();  // ← Placé ici en tête
  granular1.beginFreeze(args[0]);
  granular1.beginPitchShift(args[1]);
  granular1.setSpeed(args[2]);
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
