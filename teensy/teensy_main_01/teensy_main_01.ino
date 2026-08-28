#include <Servo.h> 
#include "Arduino.h"
#include "AX12A.h"

const int BUFFER_SIZE = 11;
char data[BUFFER_SIZE];
#define DirectionPin 	(22u)
#define BaudRate  		(1000000ul)
#define ID				(1u)



Servo servo1,servo2,servo3,servo4,servo5,servo6;
int data1 =90,data2=90,data3=90,data4=90,data5=90,data6=90;

int dyna_id,dyna_speed,dyna_pos;
unsigned char serial_buffer[2000];


void setup() {
Serial1.begin(115200);
Serial1.addMemoryForRead(serial_buffer, sizeof(serial_buffer));
	ax12a.begin(BaudRate, DirectionPin, &Serial2);


servo1.attach(2);
servo2.attach(3);
servo3.attach(4);
servo4.attach(5);
servo5.attach(6);
servo6.attach(7);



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
dyna_id=data[7];
dyna_speed=data[8];
//dyna_pos = data[9];
dyna_pos = ((data[10] & 0xFF) << 8) + (data[9] & 0xFF);
/*Serial1.print("id ");
Serial1.println(dyna_id);
Serial1.print("speed ");
Serial1.println(dyna_speed);
Serial1.print("pos ");
Serial1.println(dyna_pos);*/
   }
}



servo1.write(data1);                 
servo2.write(data2); 
servo3.write(data3); 
servo4.write(data4); 
servo5.write(data5); 
servo6.write(data6); 
ax12a.moveSpeed(dyna_id,dyna_pos,dyna_speed);
Serial1.flush();

}
