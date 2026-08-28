
#include <OSCMessage.h>

OSCMessage msg;
bool reading = false;
int expectedLen = 0;
int readCount = 0;
uint8_t buffer[256];
uint32_t temps;
boolean marche=0;
int angle_min=90,angle_max=90;
boolean cote_gauche=false;
uint32_t vitesse;

#define SAMPLE(name) extern const unsigned int AudioSample##name[];
#include "SampleList.h"
#undef SAMPLE

#include "SampleIncludes.h"


#include <Audio.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <SerialFlash.h>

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
#include <Audio.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <SerialFlash.h>
#include <PWMServo.h> 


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


PWMServo servo_1,servo_2;

void setup() {
  Serial.begin(9600);
   Serial1.begin(115200);
 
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
servo_1.attach(4);
servo_2.attach(3);

servo_1.write(90);                 
servo_2.write(90);

  // uncomment to try modulating phase instead of frequency
  //waveformMod1.phaseModulation(720.0); 
 // Serial1.flush();

}

void loop() {


 
while (Serial1.available()) {
    if (!reading) {
      if (Serial1.read() == 0xAA) {
        while (Serial1.available() < 4);
        uint8_t sizeBytes[4];
        Serial1.readBytes((char*)sizeBytes, 4);
        expectedLen = sizeBytes[0] |
                      (sizeBytes[1] << 8) |
                      (sizeBytes[2] << 16) |
                      (sizeBytes[3] << 24);
       Serial.print("📥 Taille annoncée : ");
        Serial.println(expectedLen);
        if (expectedLen > 0 && expectedLen < (int)sizeof(buffer)) {
          readCount = 0;
          reading = true;
        } else {
          Serial.println("⚠️ Longueur OSC invalide");
        }
      }
    } else {
      if (Serial1.available()) {
        buffer[readCount++] = Serial1.read();
        if (readCount >= expectedLen) {
          msg.empty();
          for (int i = 0; i < expectedLen; i++) {
            msg.fill(buffer[i]);
          }

          if (!msg.hasError()) {
           
            msg.route("/sine1", handleSine1);
            msg.route("/sine2", handleSine2);
            msg.route("/envelope", handleEnvelope);
            msg.route("/NoteEnv", NoteEnv);
            msg.route("/waveformMod1", handlewaveformMod1);
            msg.route("/waveform", handleWaveform);
            msg.route("/sample1", handleSample1);
            msg.route("/sample2", handleSample2);
            msg.route("/vol", volumeG);
            msg.route("/vol1", volume1);
            msg.route("/rev", reverbe);
            msg.route("/grane", grane);
            msg.route("/servo1", servo1);
            msg.route("/servo2", servo2);
            msg.route("/marche", marche_auto);
      
            


          
            printOSCMessage(msg);
          } else {
            Serial.println("❌ Erreur OSC");
          }
          reading = false;
        }
      }
    }
  }  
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

 Serial1.flush();
}

void handleSine1(OSCMessage &msg, int offset) {
  if (msg.size() == 0 || !msg.isFloat(0)) return;
  float freq = msg.getFloat(0);
  sine1.frequency(freq);
  Serial.print("[/sine1] Fréquence modifiée : ");
  Serial.println(freq);
}

void handleSine2(OSCMessage &msg, int offset) {
  if (msg.size() == 0 || !msg.isFloat(0)) return;
  float freq = msg.getFloat(0);
  sine2.frequency(freq);
  Serial.print("[/sine2] Fréquence modifiée : ");
  Serial.println(freq);
}


void volumeG(OSCMessage &msg, int offset) {
  if (msg.size() == 0 || !msg.isFloat(0)) return;
  float vol = msg.getFloat(0);
  amp1.gain(vol);
  Serial.print("[/vol] volume modifié : ");
  Serial.println(vol);
}


void volume1(OSCMessage &msg, int offset) {
  if (msg.size() == 0 || !msg.isFloat(0)) return;
  float ch = msg.getFloat(0);
  float vol1 = msg.getFloat(1);
  mixer1.gain(ch,vol1);
  Serial.print("[/vol] volume modifié : ");
  Serial.println(vol1);
}

void reverbe(OSCMessage &msg, int offset) {
  if (msg.size() == 0 || !msg.isFloat(0)) return;
  float volRev = msg.getFloat(0);
  float sizeroom = msg.getFloat(1);
  float dampamount = msg.getFloat(2);
  freeverb1.roomsize(sizeroom);
  freeverb1.damping(dampamount);
  mixer2.gain(0,volRev);
  
  Serial.print("[/rev] reverbe modifié : ");
  Serial.println(sizeroom);
}

void handlewaveformMod1(OSCMessage &msg, int offset) {
  if (msg.size() == 0 || !msg.isFloat(0)) return;
  float freq = msg.getFloat(0);
  waveformMod1.frequency(freq);
  Serial.print("[/waveformMod1] Fréquence modifiée : ");
  Serial.println(freq); 
}

void handleEnvelope(OSCMessage &msg, int offset) {
  if (msg.size() >= 3 &&
      msg.isInt(0) && msg.isInt(1) && msg.isInt(2)) {

    // Renommage des variables pour éviter la confusion avec les méthodes d'enveloppe
    int envAttack = msg.getInt(0);  // Nom modifié
    int envDecay = msg.getInt(1);   // Nom modifié
    int envRelease = msg.getInt(2); // Nom modifié

    // Mise à jour des paramètres de l'enveloppe
    envelope1.attack(envAttack);  // Utilisation de la méthode `attack()`
    envelope1.decay(envDecay);    // Utilisation de la méthode `decay()`
    envelope1.release(envRelease); // Utilisation de la méthode `release()`

    Serial.print("[/envelope] Attack: "); Serial.print(envAttack);
    Serial.print("  Decay: "); Serial.print(envDecay);
    Serial.print("  Release: "); Serial.println(envRelease);
  } else {
    Serial.println("❌ Mauvais arguments pour /envelope");
  }
}


void NoteEnv(OSCMessage &msg, int offset) {
  if (msg.size() > 0 && msg.isInt(0)) {
    int noteState = msg.getInt(0);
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
}

void handleWaveform(OSCMessage &msg, int offset) {
  if (msg.size() > 0 && msg.isInt(0)) {
    int index = msg.getInt(0);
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
}

// === OSC Handlers ===
void handleSample1(OSCMessage &msg, int offset) {
  if (msg.size() == 0 || !msg.isString(0)) return;
  char sampleName[32];
  msg.getString(0, sampleName, sizeof(sampleName));
  for (int i = 0; i < sampleCount; i++) {
    if (strcmp(sampleName, samples[i].name) == 0) {
  playMem1.play(samples[i].data);
      break;  // trouvé, on arrête ici
    }
  }
}

void handleSample2(OSCMessage &msg, int offset) {
  if (msg.size() == 0 || !msg.isString(0)) return;
  char sampleName[32];
  msg.getString(0, sampleName, sizeof(sampleName));
  for (int i = 0; i < sampleCount; i++) {
    if (strcmp(sampleName, samples[i].name) == 0) {
playMem2.play(samples[i].data);
      break;  // trouvé, on arrête ici
    }
  }
}

void grane(OSCMessage &msg, int offset) {
  if (msg.size() < 3) return;
  granular1.stop();  // ← Placé ici en tête
  granular1.beginFreeze(msg.getFloat(0));
  granular1.beginPitchShift(msg.getFloat(1));
  granular1.setSpeed(msg.getFloat(2));
}


void servo1(OSCMessage &msg, int offset) {
   if (msg.size() == 0 || !msg.isInt(0)) return;
  servo_1.write(msg.getInt(0));
  marche=false; 
}

void servo2(OSCMessage &msg, int offset) {
   if (msg.size() == 0 || !msg.isInt(0)) return;
  servo_2.write(msg.getInt(0)); 
  Serial.println(msg.getInt(0));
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

void printOSCMessage(OSCMessage &msg) {
  char addr[64];
  msg.getAddress(addr, 0);
  Serial.print("📦 OSC reçu : ");
  Serial.println(addr);
  for (int i = 0; i < msg.size(); i++) {
    if (msg.isFloat(i)) {
      Serial.print("  Arg "); Serial.print(i); Serial.print(" : ");
      Serial.println(msg.getFloat(i));
    } else if (msg.isInt(i)) {
      Serial.print("  Arg "); Serial.print(i); Serial.print(" : ");
      Serial.println(msg.getInt(i));
    } else if (msg.isString(i)) {
      char str[128];
    //  msg.getString(i, str);
      Serial.print("  Arg "); Serial.print(i); Serial.print(" : ");
      Serial.println(str);
    }
  }
}







