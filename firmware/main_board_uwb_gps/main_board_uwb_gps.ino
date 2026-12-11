/*
 * DX1 main board: UWB indoor positioning to MAVLink GPS, camera trigger and SD logging.
 * Board: Teensy 4.1 with a Pozyx UWB tag. Talks to the ArduPilot flight controller over MAVLink
 * (GPS_INPUT at 10 Hz) and to the gimbal board over a CRC-checked serial link.
 *
 * Author: Mario J. Cervantes (AIRDX Technologies), 2023-2024.
 * Based on ArduPilot's Tools/Pozyx/IndoorLoiter/IndoorLoiter.ino (GPL-3.0):
 * https://github.com/ArduPilot/ardupilot/blob/master/Tools/Pozyx/IndoorLoiter/IndoorLoiter.ino
 * This file is distributed under the GNU General Public License v3.0 (see LICENSE).
 */
#include <Pozyx.h>
#include <Pozyx_definitions.h>
#include <Wire.h>
#include "common/mavlink.h"
#include "GlobalVariables.h"
#include "Functions.h"
#include "SD_recording.h"


//Using Teensy 4.1
#define SerialMAV Serial1

#define NUM_ANCHORS 7
#define MSG_HEADER          0x01
#define MSGID_BEACON_CONFIG 0x02
#define MSGID_BEACON_DIST   0x03
#define MSGID_POSITION      0x04
#define CMD_SHOOT			345
#define CMD_ANG				567
#define MAV_CMD_SET_MESSAGE_INTERVAL 511
#define RC_CHANNELS_RAW 35

// the network id of the anchors: change these to the network ids of your anchors.
uint16_t anchor_id[NUM_ANCHORS] = { 0x6050, // 
                                    0x603E, //
                                    0x6058, //
                                    0x6016, //
                                    0x6036,
                                    0x604F,
                                	0x602F};

// Please change this to the coordinates measured for the anchors
int32_t anchors_x[NUM_ANCHORS] = {    0,      0,  12000,  12000,  9000,  3000,  3000};    // anchor x-coordinates in mm (horizontal)
int32_t anchors_y[NUM_ANCHORS] = {    0,      0,      0,      0,  5200,  5200,  5200};    // anchor y-coordinates in mm (vertical)
int32_t heights[NUM_ANCHORS]   = {-1190,  -6480,  -5400,  -1190, -3280, -5400, -2240};    // anchor z-coordinates in mm (1.2m above vehicle's starting altitude)


//MAVLINK COMM
mavlink_message_t msg;
uint8_t buf[MAVLINK_MAX_PACKET_LEN];
int sysid = 1;                   // 1 PX, 255 ground station
int compid = 200; 
int targetid = 1;
int target_compid = 0;
int gcs_id = 255;

//gps data
struct GPS_data{
	uint64_t time_usec;
	uint8_t gps_id;
	uint16_t ignore_flags;
	uint32_t time_week_ms;
	uint16_t time_week;
	uint8_t fix_type;
	int32_t lat;
	int32_t lon;
	float alt;
	float hdop;
	float vdop;
	float vn;
	float ve;
	float vd;
	float speed_accuracy;
	float horiz_accuracy;
	float vert_accuracy;
	uint8_t satellites_visible;
	uint16_t yaw;
} gps_data;

/////////////  POZYX SYSTEM
//1e-7 deg aprox 1 cm
float original_lat = 0.0; // in deg   // latitude of the UWB frame origin (x = y = 0), decimal degrees: set for your site
float original_lon = 0.0; // in deg   // longitude of the UWB origin, decimal degrees: set for your site
float original_alt = 0.0; // in m   // altitude of the UWB origin: set for your site
float earth_radius = 6378137.0; //in mts
float yaw_position_system = 0.0; // in deg // rotation from the UWB x axis to true north: set for your site
// posx in direction to north, posy in direction to east
ValMean posx_m(2);
ValMean posy_m(2);
ValMean posz_m(2);
float posx = 0; // in mts
float posy = 0;
float posz = 0;
float ang = 0; // in deg

vect3 coord{0,0,0};

int pozyx_status = 0;

coordinates_t position;
pos_error_t pos_error;
////////////////////////////////////////////////
//Serial COMM to CAM
RxTxSerial SerialCAM(Serial2,0);
uint8_t const START =137;
uint8_t const STOP = 173;

int const NB_CAM_DATA = 2;
int16_t cam_data[2]={CMD_SHOOT,90};
int count_shoot= 0;

float cam_qW, cam_qX, cam_qY, cam_qZ;
int16_t cam_attitude[4]={0}; // in quaternions
uint8_t vehicle_armed = 0;
uint8_t vehicle_auto_guided = 0;
uint8_t flag_armed = 0b10000000; 
bool condition_to_trigger_shooting =  false;

float height_1 = 2;
float height_2 = 4;
float height_3 = 6;
int16_t cam_ang_0 = 90;
int16_t cam_ang_1 = 120;
int16_t cam_ang_2 = 55;
int16_t cam_ang_3 = 55;
uint16_t rc_wheel = 1515;
float delta_ang = 0;

int16_t cam_ang   = cam_ang_0;
int16_t last_cam_ang   = cam_ang_0;

float dist_avion = 2;

/////// SD Card Recording
int const NbData_SD = 10; // 10 data to record on SD card
int recording_time = 30; // 30 sec
float DATA_SD[NbData_SD] = {0};
int photo_num = 0;
bool shoot_sent = false;
bool condition_to_close_file = false;

////////////////////////////////////////////////
uint32_t dt, tt;
uint32_t dt_pozyx, tt_pozyx;
uint32_t period_pozyx = 80000;
uint32_t dt_gps, tt_gps;
uint32_t const period_gps_MAV = 100000;
uint32_t dt_cam, tt_cam;
uint32_t period_cam = 2*1E6;
uint32_t dt_sd, tt_sd;
uint32_t dt_cam_ang, tt_cam_ang;
uint32_t dt_rc, tt_rc;

void setup()
{
	Serial.begin(115200);
	Serial2.begin(115200); // Serial CAM
	Serial3.begin(57600); // Serial for Xbee 

	//Serial for GPS MAV 
	SerialMAV.begin(500000);

	if (Pozyx.begin(false, MODE_POLLING) == POZYX_FAILURE) { // interrupt mode stops heartbeat reception in SerialMAV 
        Serial.println(("ERR: shield"));
        delay(100);
        abort();
    }

    // clear all previous devices in the device list
    Pozyx.clearDevices();
    SetAnchorsManual();
    print_anchor_coordinates(); //in order to print and check the coordinates of the anchors
    Serial.println("Pozyx Ready");
    
    // SD initializing and checking file names
	digitalWrite(13,HIGH); // SD Card not ready
	init_SD_record();
	while (!OK_SDCARD)
	{
		//do nothing, block program
	}
	digitalWrite(13,LOW); // SD_CARD is ready to write
    Serial.println("SD Card Ready");
    
    // GPS_data position Initial
	gps_data.time_usec = 0;
	gps_data.gps_id = 0; 
	gps_data.ignore_flags= GPS_INPUT_IGNORE_FLAG_VEL_HORIZ | GPS_INPUT_IGNORE_FLAG_VEL_VERT | GPS_INPUT_IGNORE_FLAG_SPEED_ACCURACY 
						   | GPS_INPUT_IGNORE_FLAG_HORIZONTAL_ACCURACY | GPS_INPUT_IGNORE_FLAG_VERTICAL_ACCURACY;
	gps_data.time_week_ms = 0,
	gps_data.time_week = 0;
    gps_data.fix_type = 3;
    gps_data.lat = original_lat*1E7;
    gps_data.lon = original_lon*1E7;
    gps_data.alt = original_alt;
    gps_data.hdop = 0.4;
    gps_data.vdop = 1;
    gps_data.vn = 0; // speed towards North in NED
    gps_data.ve = 0;
    gps_data.vd = 0;
    gps_data.speed_accuracy = 0;
    gps_data.horiz_accuracy= 0;
    gps_data.vert_accuracy = 0;
    gps_data.satellites_visible= 12;
    gps_data.yaw= 0;

    //sending position of UWB system in GPS coordinates
    // set the origin
    tt = micros();
	while (micros() - tt < 30*1E6)
	{	
		send_gps_data(gps_data);
		delay(100);
	}
	Serial.println("GPS Ready");
	//requesting RC channel values
	// this is for reading some values from RC herelink
	request_rc_values(1);

	//Positioning CAM
	cam_data[0]=CMD_ANG;
	cam_data[1]=cam_ang;
	SerialCAM.sendData_int16_t(START, STOP, cam_data, NB_CAM_DATA);
	
	// timers
	tt_gps = micros();
    tt_gps = micros();
    tt_cam = micros();
    tt_sd = micros();
    tt_cam_ang = micros();
    tt_rc = micros();


}

void loop()
{	
	dt_rc = micros() - tt_rc;
	if (dt_rc > 5*1E6)
	{
		tt_rc += dt_rc;
		vehicle_armed? request_rc_values(1) : request_rc_values(0);
	}

	//Reading Serial Port for Cam Atttitude once the photo has been shot
	if(SerialCAM.getData_int16_t(4,START,STOP, cam_attitude))
	{
		//record to SD position, orientation of shooting
		// recording period >= period_cam
		cam_qW = cam_attitude[0]/10000.0;
		cam_qX = cam_attitude[1]/10000.0;
		cam_qY = cam_attitude[2]/10000.0;
		cam_qZ = cam_attitude[3]/10000.0;

		DATA_SD[0] = posx*10;
		DATA_SD[1] = posy*10;
		DATA_SD[2] = -posz*10;
		DATA_SD[3] = cam_attitude[0]/10.0;
		DATA_SD[4] = cam_attitude[1]/10.0;
		DATA_SD[5] = cam_attitude[2]/10.0;
		DATA_SD[6] = cam_attitude[3]/10.0;

	    DATA_SD[NbData_SD-1] = ++photo_num;


	    // recording postion in cm
	    if (OK_SDCARD)
	    {
	    	SD_record(DATA_SD, NbData_SD, recording_time, 2);
	    }
    	
	    shoot_sent =  false;
	}

	condition_to_close_file = (!vehicle_armed && !shoot_sent);
	if (condition_to_close_file)
	{	
		close_SD_file();
	}


	dt_pozyx = micros() - tt_pozyx;
    if (dt_pozyx > period_pozyx)
    {
        tt_pozyx += dt_pozyx;

        coordinates_t tmp_position;

        //getting position from pozyx
    	pozyx_status = Pozyx.doPositioning(&tmp_position, POZYX_3D, 0, 0x04);
        if ( pozyx_status == POZYX_SUCCESS) 
        { 	
        	pozyx_status = Pozyx.getPositionError(&pos_error);
	        if (pozyx_status == POZYX_SUCCESS) 
	        {	

        		float aux_posx = tmp_position.x;
        		float aux_posy = tmp_position.y;
        		
        		sat(aux_posx,position.x-250,position.x+250); //limit 5m/s = 500 mm/100ms
	        	sat(aux_posy,position.y-250,position.y+250);
	       
	        	position.x = aux_posx;
	        	position.y = aux_posy;

	        	if ( -tmp_position.z > 0)
	        	{
	        		float aux_posz = tmp_position.z;
	        		sat(aux_posz,position.z-250,position.z+250);
	        		position.z = aux_posz;
	        	}

	        	//position given by pozyx NED(xyz) in mts
	            posx = posx_m.getMean(position.x/1000.0);
	            posy = posy_m.getMean(position.y/1000.0);
	            posz = posz_m.getMean(position.z/1000.0);

	            // display position
	        	Serial.print(posx);Serial.print("\t");
	            Serial.print(posy);Serial.print("\t");
	            Serial.print(-posz);Serial.print("\n");
	           
	        }
    	}
    	else 
    	{
        	// display errors
        	Serial.println("failed to calc position");
    	}
    }


    //after getting the position, send shooting command to camera
    dt_cam = micros() - tt_cam;
    condition_to_trigger_shooting = (dt_cam > period_cam) && (pozyx_status == POZYX_SUCCESS)  && vehicle_armed && vehicle_auto_guided && (abs(posy-dist_avion)< 1.0);
	if ( condition_to_trigger_shooting )
	{
		tt_cam += dt_cam;

		cam_data[0]=CMD_SHOOT;
		cam_data[1]=0;
	
		//sending command to cam: shoot photo or take an angle
		SerialCAM.sendData_int16_t(START, STOP, cam_data, NB_CAM_DATA);
		shoot_sent = true;

	}

	
	// sending camera angle command
	dt_cam_ang = micros() - tt_cam_ang;
	if (dt_cam_ang > 100000)
	{
		tt_cam_ang += dt_cam_ang;

		if (vehicle_armed)
		{	
			// incresase and decrease cam angle by using RC wheel
			if ( rc_wheel < 1150)
			{
				delta_ang -= 0.25;
			}
			else if ( rc_wheel > 1850)
			{
				delta_ang += 0.25;
			}
			sat(delta_ang,-10,10);
		}
		else
		{
			delta_ang = 0;
		}

		// camera angle references accordind to height of the vehicle
		if ( coord.z < 1.0)
		{
			cam_ang = cam_ang_0 + delta_ang;
		}
		else if ( (height_1-0.5) < coord.z && coord.z < (height_1+0.5))
		{
			cam_ang = cam_ang_1 + delta_ang;
		}
		else if ( (height_2-0.5) < coord.z && coord.z < (height_2+0.5) )
		{
			cam_ang = cam_ang_2 + delta_ang;
		}
		else if (  (height_3-0.5) < coord.z && coord.z < (height_3+0.5) )
		{
			cam_ang = cam_ang_3 + delta_ang;
		}
		
		if(last_cam_ang != cam_ang)
		{
			// send angle command to camera
			cam_data[0]=CMD_ANG;
			cam_data[1]=cam_ang;
			SerialCAM.sendData_int16_t(START, STOP, cam_data, NB_CAM_DATA);

			// update last_cam_ang
			last_cam_ang = cam_ang;
		}

	}

    dt_gps = micros() - tt_gps;
    if(dt_gps > period_gps_MAV)
    {
    	tt_gps += dt_gps;

    	// in lat*1E7, long*1E7, alt(m) NED 
		coord.x = posx*cosf(yaw_position_system*DEG2RAD) - posy*sinf(yaw_position_system*DEG2RAD);
		coord.y = posx*sinf(yaw_position_system*DEG2RAD) + posy*cosf(yaw_position_system*DEG2RAD);
		coord.z = -posz;

		gps_data.lat =(original_lat + (coord.x/earth_radius)*RAD2DEG )*1E7;
		gps_data.lon =(original_lon + (coord.y/(earth_radius*cosf(original_lat*DEG2RAD)))*RAD2DEG )*1E7;
		gps_data.alt = original_alt + coord.z;

		send_gps_data(gps_data);

    }

    comm_receive();

}

////// FUNCTIONS
// function to manually set the anchor coordinates
void SetAnchorsManual()
{
    for (uint8_t i=0; i<NUM_ANCHORS; i++) {
        device_coordinates_t anchor;
        anchor.network_id = anchor_id[i];
        anchor.flag = 0x1; 
        anchor.pos.x = anchors_x[i];
        anchor.pos.y = anchors_y[i];
        anchor.pos.z = heights[i];
        Pozyx.addDevice(anchor);
    }
    if (NUM_ANCHORS > 4){
    Pozyx.setSelectionOfAnchors(POZYX_ANCHOR_SEL_AUTO, NUM_ANCHORS, NULL); // select all anchors, NULL  no remote_id
  }
}

// print out the anchor coordinates
void print_anchor_coordinates()
{
  uint8_t list_size;
  int status;

  status = Pozyx.getDeviceListSize(&list_size);
  Serial.print("list: ");
  Serial.println(status*list_size);

  // print error if no anchors are setup
  if (list_size == 0) {
    Serial.println("No Anchors");
    Serial.println(Pozyx.getSystemError());
    return;
  }
}


void send_gps_data(const GPS_data& _gps_data)
{
	mavlink_msg_gps_input_pack(sysid, compid, &msg,
                               _gps_data.time_usec, _gps_data.gps_id, _gps_data.ignore_flags, _gps_data.time_week_ms, _gps_data.time_week,
                               _gps_data.fix_type, _gps_data.lat, _gps_data.lon, _gps_data.alt, _gps_data.hdop, _gps_data.vdop, _gps_data.vn, 
                               _gps_data.ve, _gps_data.vd, _gps_data.speed_accuracy, _gps_data.horiz_accuracy, _gps_data.vert_accuracy, _gps_data.satellites_visible, _gps_data.yaw);
	uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
	SerialMAV.write(buf,len);
	// Serial.println("  ********GPS_DATA SENT***********  ");

}

void comm_receive() 
{
	mavlink_message_t msg;
  	mavlink_status_t status;

  	while(SerialMAV.available()>0) 
  	{
    	uint8_t c = SerialMAV.read();
    	if(mavlink_parse_char(MAVLINK_COMM_0, c, &msg, &status)) 
    	{	
    		// Handle message
	      	switch(msg.msgid) 
	      	{
	        
	        	case MAVLINK_MSG_ID_HEARTBEAT:  // #0: Heartbeat
	        		mavlink_heartbeat_t hb;
	        		mavlink_msg_heartbeat_decode(&msg,&hb);
	        		if ( hb.type == MAV_TYPE_HEXAROTOR)
	        		{
	        			vehicle_armed = (hb.base_mode & flag_armed) >> 7;
	        			vehicle_auto_guided= (uint8_t(hb.base_mode << 4) >> 7 == 1) || (uint8_t(hb.base_mode << 5) >> 7 == 1);
	        		}

	        		break;	        	

	        	case MAVLINK_MSG_ID_RC_CHANNELS_RAW:  // MAVLINK_MSG_ID_RC_CHANNELS_RAW 35
	        		mavlink_rc_channels_raw_t rc_raw;
	        		mavlink_msg_rc_channels_raw_decode(&msg, &rc_raw);
	        		rc_wheel = rc_raw.chan5_raw;
	        		break;

	        	default:
	        		break;
	         }
    	}
    }
}


void request_rc_values(uint8_t StartStop)
{
	if (StartStop == 0)
	{
		mavlink_msg_command_long_pack(sysid, compid, &msg, targetid, target_compid, MAV_CMD_SET_MESSAGE_INTERVAL, 0, RC_CHANNELS_RAW, -1, 0, 0, 0, 0, 0 );
	}
	else
	{
		mavlink_msg_command_long_pack(sysid, compid, &msg, targetid, target_compid, MAV_CMD_SET_MESSAGE_INTERVAL, 0, RC_CHANNELS_RAW, 500000, 0, 0, 0, 0, 0 );
	}

	uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
	SerialMAV.write(buf,len);
	// Serial.println("  ********REQUEST RC_CHANNEL***********  ");

}