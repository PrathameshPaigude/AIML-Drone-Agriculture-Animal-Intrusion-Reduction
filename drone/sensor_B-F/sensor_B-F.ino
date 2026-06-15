#include "C:\Users\Lokesh Pagare\OneDrive\Desktop\drone\Object-Detection-Avoidance-PIXHAWK-main\libraries\mavlink\common\mavlink.h"  // Please change this path as in your system
#include <NewPing.h> // For the ultrasonic sensor
#include <SoftwareSerial.h> // Facilitates communication b/w Arduino and Pixhawk
#define MAX_DISTANCE  70 

//======================= GPIO pins initialization =========================//
SoftwareSerial mySerial(10, 11); /// RX, TX
NewPing sonar_B(3, 3, MAX_DISTANCE);  // Back sensor
NewPing sonar_F(4, 4, MAX_DISTANCE);  // Front sensor
NewPing sonar_L(5, 5, MAX_DISTANCE);  // Left sensor
NewPing sonar_R(6, 6, MAX_DISTANCE);  // Right sensor

//======================= Initialize variables =========================//
unsigned long HeartbeatTime = 0;
int OUTPUT_PITCH = 0;
int OUTPUT_ROLL = 0;
int TRIG_PITCH = 0;
int TRIG_ROLL = 0;
int FRONT_SENSOR = 100;
int BACK_SENSOR = 0;
int LEFT_SENSOR = 0;
int RIGHT_SENSOR = 0;
int PITCH_BACK = 0;
int PITCH_FRONT = 0;
int ROLL_LEFT = 0;
int ROLL_RIGHT = 0;

void setup() {
  Serial.begin(9600);
  mySerial.begin(57600);
  Serial.println("Pixhawk Connected");
}

void loop() {
  if ((millis() - HeartbeatTime) > 1000) {
    HeartbeatTime = millis();
    PIX_HEART_BEAT();
  } 
  
  TRIG_PITCH = sonar_F.ping_cm() + sonar_B.ping_cm(); // Checks the overall Pitch to confirm if obstacle is detected at either side of the drone!
  TRIG_ROLL = sonar_L.ping_cm() + sonar_R.ping_cm();  // Checks the overall Roll to confirm if obstacle is detected at either side of the drone!
  
  FRONT_SENSOR = sonar_F.ping_cm(); // Gets the distance from front-facing sensor
  BACK_SENSOR = sonar_B.ping_cm();  // Gets the distance from back-facing sensor
  LEFT_SENSOR = sonar_L.ping_cm();  // Gets the distance from left-facing sensor
  RIGHT_SENSOR = sonar_R.ping_cm(); // Gets the distance from right-facing sensor
  
  Serial.print("Front Sensor: ");
  Serial.print(FRONT_SENSOR);
  Serial.print(" cm, Back Sensor: ");
  Serial.print(BACK_SENSOR);
  Serial.print(" cm, Left Sensor: ");
  Serial.print(LEFT_SENSOR);
  Serial.print(" cm, Right Sensor: ");
  Serial.print(RIGHT_SENSOR);
  Serial.println(" cm");
  
  OUTPUT_DATA();
}

//======================= Sends data to Mavlink =========================//  
uint8_t N = 0;
void OUTPUT_DATA() {
  CALCULATE_PITCH();
  CALCULATE_ROLL();
  SEND_DATA(OUTPUT_PITCH, OUTPUT_ROLL); 
}

//======================= Calculation for PITCH =========================//
void CALCULATE_PITCH() {
  // Checks if sensor value is less than 70cm and is not equal to zero.
  if (BACK_SENSOR != 0 && BACK_SENSOR < MAX_DISTANCE) {
    PITCH_FRONT = 1500 - 30 - ((70 - BACK_SENSOR) * 6);
    OUTPUT_PITCH = PITCH_FRONT;
  } else if (FRONT_SENSOR != 0 && FRONT_SENSOR < MAX_DISTANCE) {
    PITCH_BACK = 1500 + 30 + ((70 - FRONT_SENSOR) * 6);
    OUTPUT_PITCH = PITCH_BACK;
  } else {
    OUTPUT_PITCH = 1500;
  }
}

//======================= Calculation for ROLL =========================//
void CALCULATE_ROLL() {
  // Checks if sensor value is less than 70cm and is not equal to zero.
  if (LEFT_SENSOR != 0 && LEFT_SENSOR < MAX_DISTANCE) {
    ROLL_RIGHT = 1500 - 30 - ((70 - LEFT_SENSOR) * 6);
    OUTPUT_ROLL = ROLL_RIGHT;
  } else if (RIGHT_SENSOR != 0 && RIGHT_SENSOR < MAX_DISTANCE) {
    ROLL_LEFT = 1500 + 30 + ((70 - RIGHT_SENSOR) * 6);
    OUTPUT_ROLL = ROLL_LEFT;
  } else {
    OUTPUT_ROLL = 1500;
  }
}

//============================MAVLINK COMMAND==========================//
mavlink_message_t msg;
uint8_t buf[MAVLINK_MAX_PACKET_LEN];
uint16_t len;

void PIX_HEART_BEAT() {
  mavlink_msg_heartbeat_pack(255, 0, &msg, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_GENERIC, 0, 1, 0);
  len = mavlink_msg_to_send_buffer(buf, &msg);
  mySerial.write(buf, len);
}

void SEND_DATA(int P, int R) {
  if (TRIG_PITCH != 0 || TRIG_ROLL != 0) {
    mavlink_msg_rc_channels_override_pack(255, 0, &msg, 1, 0, R, P, 0, 0, 0, 0, 0, 0);
    len = mavlink_msg_to_send_buffer(buf, &msg);
  } else {
    mavlink_msg_rc_channels_override_pack(255, 0, &msg, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0);
    len = mavlink_msg_to_send_buffer(buf, &msg);
  }
  mySerial.write(buf, len);
}
