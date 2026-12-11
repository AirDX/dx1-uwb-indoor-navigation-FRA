/*
 * DX1 gimbal board: camera pointing and shooting.
 * Board: Teensy 4.0 with a VL53L5CX 4x4 time-of-flight sensor, a BNO055 IMU, a servo and the camera trigger.
 * Estimates the pitch and yaw of the surface in front of the camera from the 4x4 range image,
 * points the camera with the servo, fires the shutter on request and returns the camera attitude
 * (quaternion) to the main board.
 *
 * Author: Mario J. Cervantes (AIRDX Technologies), 2023-2024. GPL-3.0 (see LICENSE).
 */

#include <Adafruit_BNO055.h>
#include <Wire.h>
#include "Servo.h"
#include <SparkFun_VL53L5CX_Library.h> //http://librarymanager/All#SparkFun_VL53L5CX
#include "Functions.h"

#define ENABLE_ADAPTATIVE_REG 0
#define MAX_ADAPTATIVE_ANGLE 10

// Radian/degree conversion
#define RAD2DEG 57.2957795
#define DEG2RAD 0.01745329252

//// Servo regulation ////
#define SERVO_PIN 23

Servo my_servo;

const float gain_servo = 6.41; // us/deg
int16_t pwm_servo = 0;
int16_t pwm_angle0_servo, pwm_servo_prev;
int16_t pwm0_servo = 1032;
float alpha = 0.03;

float gimbal_angle0 = 120.0;

float gimbal_angle;

//// Time-of-flight LiDAR (VL53L5CX) ////
#define LIDDAR_FREQ 50

SparkFun_VL53L5CX myImager;
VL53L5CX_ResultsData measurementData; // Result data class structure, 1356 byes of RAM

const int imageResolution = 16; //4*4
const int imageWidth = 4; 

const float regression_weights[4] = {0.411421 , 0.13165 , 0.13165 , 0.411421};
const float regression_signs[4] = {1.0 , 1.0 , -1.0 , -1.0};
float pitch_angle, yaw_angle;

float mean_range;
float mean_row[4];
float mean_col[4];

//// Camera ////
#define TRIGGER_PIN 9
#define CAM_MODE_PIN 11

uint32_t camera_counter, trigger_counter;
uint32_t tt_cam;

//// BNO ////
Adafruit_BNO055 BNO_gimbal = Adafruit_BNO055(-1,BNO055_ADDRESS_A,&Wire1);

float  BNO_roll, BNO_pitch, BNO_yaw;
float cam_qW, cam_qX, cam_qY, cam_qZ;

//// Communication with the main board ////
#define SERIAL_PACKAGE_INI 137
#define SERIAL_PACKAGE_END 173
#define SERIAL_PACKAGE_TRIGGER 345
#define SERIAL_PACKAGE_ANGLE 567

RxTxSerial CM_Serial(Serial1,0);

int16_t serialData[2];
int16_t serial_attitude[4];

void setup()
{
  Serial.begin(115200);
  Serial1.begin(115200);

  pinMode(TRIGGER_PIN,OUTPUT);
  digitalWrite(TRIGGER_PIN,0);
  pinMode(CAM_MODE_PIN,OUTPUT);
  digitalWrite(CAM_MODE_PIN,LOW);
  tt_cam = millis();

  Wire.begin(); //This resets to 100kHz I2C
  Wire.setClock(400000); //Sensor has max I2C freq of 400kHz 
  
  Serial.println("Initializing liddar sensor board. This can take up to 10s. Please wait.");
  while (myImager.begin() == false)
  {
    Serial.println(F("Sensor not found - check your wiring. Freezing"));
    delay(1000);
  }
  Serial.println("Liddar initialized");

  while ( !BNO_gimbal.begin() )
  {
    /* There was a problem detecting the BNO055 ... check your connections */
    Serial.println("BNO_gimbal  failed to initialize");
    delay(1000);
  }
  Serial.println("BNO_gimbal initialized");
  
  myImager.setResolution(imageResolution); //Enable 16 pads

  bool response = myImager.setRangingFrequency(LIDDAR_FREQ);
  if (response == true)
  {
    int frequency = myImager.getRangingFrequency();
    if (frequency > 0)
    {
      Serial.print("Ranging frequency set to ");
      Serial.print(frequency);
      Serial.println(" Hz.");
    }
    else
      Serial.println(F("Error recovering ranging frequency."));
  }
  else
  {
    Serial.println(F("Cannot set ranging frequency requested. Freezing..."));
    while (1) ;
  }

  myImager.startRanging();

  while(millis() - tt_cam < 5000)
  {
    delay(250);
  }
  //setting camera to photo mode 
  digitalWrite(CAM_MODE_PIN,HIGH);
  delay(500);
  digitalWrite(CAM_MODE_PIN,LOW);

  my_servo.attach(SERVO_PIN);

  pwm_angle0_servo = (int16_t)(gain_servo*gimbal_angle0+pwm0_servo);
  pwm_servo = pwm_angle0_servo;
  pwm_servo = constrain(pwm_servo,1000,2000);
  my_servo.writeMicroseconds(pwm_servo);

  camera_counter = millis();
  trigger_counter = millis();
}

void loop()
{

  if(CM_Serial.getData_int16_t(2, SERIAL_PACKAGE_INI, SERIAL_PACKAGE_END, serialData))
  {
    if(serialData[0] == SERIAL_PACKAGE_TRIGGER)
    {
      trigger_counter = millis();
      digitalWrite(TRIGGER_PIN,1);
      //after taking the photo, the attitude is sent
      serial_attitude[0] = cam_qW*10000;
      serial_attitude[1] = cam_qX*10000;
      serial_attitude[2] = cam_qY*10000;
      serial_attitude[3] = cam_qZ*10000;

      // sending attitude to Teensy 4.1 serving as GPS(pozyx)
      CM_Serial.sendData_int16_t(SERIAL_PACKAGE_INI, SERIAL_PACKAGE_END, serial_attitude, 4);
      
    } else if(serialData[0] == SERIAL_PACKAGE_ANGLE)
    {
      if(serialData[1]>=0 && serialData[1]<=135) // limitation between 0 - 135 deg for cam ang
      {
        gimbal_angle0 = (float)serialData[1];
      } else
      {
        serialData[1] = -1;
      }
    }
  }


  if((millis()-trigger_counter)>500) // Cam trigger on for 500ms
  {
    digitalWrite(TRIGGER_PIN,0);
    serialData[0] = SERIAL_PACKAGE_TRIGGER;
    serialData[1] = 0;
    // CM_Serial.sendData_int16_t(SERIAL_PACKAGE_INI, SERIAL_PACKAGE_END, serialData, 2);
  }
  

  //Poll sensor for new data
  if (myImager.isDataReady() == true)
  {
    imu::Vector<3> eulAng = BNO_gimbal.getVector(Adafruit_BNO055::VECTOR_EULER);
   imu::Quaternion quat = BNO_gimbal.getQuat();
    
    //RollOffs = -4*knob+2; // roll offset from the knob; zero of the IMU on roll
    cam_qW = quat.w();
    cam_qX = quat.x();
    cam_qY = quat.y();
    cam_qZ = quat.z();

    BNO_roll = eulAng.z();
    BNO_pitch = eulAng.y();
    BNO_yaw = eulAng.x();

    mean_range = 0.0f;
    for(int i = 0; i<imageWidth ; i++)
    {
      mean_row[i] = 0.0f;
      mean_col[i] = 0.0f;
    }
    if (myImager.getRangingData(&measurementData)) //Read distance data into array
    {
      //The ST library returns the data transposed from zone mapping shown in datasheet
      for (int y = 0 ; y < imageWidth ; y++)
      {
        for (int x = 0 ; x < imageWidth ; x++)
        {
          mean_range += (float)measurementData.distance_mm[x + y*imageWidth] / (float)imageResolution;
          mean_row[y] += (float)measurementData.distance_mm[x + y*imageWidth] / (float)imageWidth;
          mean_col[x] += (float)measurementData.distance_mm[x + y*imageWidth] / (float)imageWidth;
        }
      }
      pitch_angle = 0;
      yaw_angle = 0;
      for(int i = 0; i<imageWidth ; i++)
      {
        pitch_angle += regression_signs[i]*atan2(mean_col[i]-mean_range,mean_range*regression_weights[i])*RAD2DEG/((float)imageWidth);
        yaw_angle += regression_signs[i]*atan2(mean_row[i]-mean_range,mean_range*regression_weights[i])*RAD2DEG/((float)imageWidth);
      }


      if(ENABLE_ADAPTATIVE_REG)
      {
        gimbal_angle -= alpha*constrain(pitch_angle,-MAX_ADAPTATIVE_ANGLE,MAX_ADAPTATIVE_ANGLE);
        gimbal_angle = constrain(gimbal_angle,-MAX_ADAPTATIVE_ANGLE,MAX_ADAPTATIVE_ANGLE);   
      } else
      {
        gimbal_angle = 0;
      }

      pwm_servo_prev = pwm_servo;
      pwm_angle0_servo = (int16_t)(gain_servo*gimbal_angle0+pwm0_servo);
      pwm_servo = (int16_t)(gain_servo*gimbal_angle)+pwm_angle0_servo;

      // servo speed limit
      pwm_servo = constrain(pwm_servo,pwm_servo_prev-6,pwm_servo_prev+6);
      pwm_servo = constrain(pwm_servo,1000,2000);
      
      my_servo.writeMicroseconds(pwm_servo);

      //debugging
      Serial.print(mean_range/10.0);Serial.print("\t");
      Serial.print(pitch_angle);Serial.print("\t");
      Serial.print(gimbal_angle);Serial.print("\t");
      Serial.print(pwm_servo);Serial.print("\t");
      Serial.print(yaw_angle);Serial.print("\t");
      // Serial.print(BNO_roll);Serial.print("\t");
      // Serial.print(BNO_pitch);Serial.print("\t");
      // Serial.print(BNO_yaw);Serial.print("\t");
      //Serial.print("\t");Serial.print(mean_row[0]);Serial.print("\t");Serial.print(mean_row[1]);Serial.print("\t");Serial.print(mean_row[2]);Serial.print("\t");Serial.println(mean_row[3]);
      //Serial.print("\t");Serial.print(mean_col[0]);Serial.print("\t");Serial.print(mean_col[1]);Serial.print("\t");Serial.print(mean_col[2]);Serial.print("\t");Serial.println(mean_col[3]);
      Serial.println();
      // Serial.print(cam_qW,4);Serial.print("\t");
      // Serial.print(cam_qX,4);Serial.print("\t");
      // Serial.print(cam_qY,4);Serial.print("\t");
      // Serial.print(cam_qZ,4);Serial.print("\n");

    
    }
  }
  

}
