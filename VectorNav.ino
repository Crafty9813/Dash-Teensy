// Copyright (c) 2018 Flight Dynamics and Control Lab

// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.


// NOTE: Before running this code, you must configure the IMU as
// defined in the README file. If you want to get different data,
// you must update the respective parameters while configuring the
// IMU. 
// Further, this assumes you are using an Arduino board which has
// more than one serial ports. Serial2 is connected to the IMU and
// Serial is connected to a computer through a USB cable. If you do
// not wish to visualize data in the serial monitor, you may use
// Serial as the IMU port.

// IMU setup Commands use serial monitor  
// $VNASY,0*XX                 // stop async message printing
// $VNWRG,06,0*XX              // stop ASCII message outputs
// $VNWRG,75,2,4,01,0130*XX    // output binary message (see below for details)
// $VNCMD*XX                   // enter command mode
// system save                 // save settings to flash memory
// exit                        // exit command mode
// $VNASY,1*XX                 // resume async message printing

// #define DEBUG_MODE
#ifdef DEBUG_MODE
#define DEBUG_PRINT(...) Serial.printf(__VA_ARGS__)
#else
#define DEBUG_PRINT(...) do {} while (0)
#endif

#include <QNEthernet.h>
#include "sbus.h"
#define IMU_LED_PIN 15

/* SBUS object, reading SBUS */
//bfs::SbusRx sbus_rx(&Serial7);
/* SBUS data */
//bfs::SbusData data;

// Function declarations
void read_imu_data(void);
void check_sync_byte(void);
unsigned short calculate_imu_crc(byte data[], unsigned int length);
void printIPAddress();
void setupEthernet();

using namespace qindesign::network;

constexpr uint32_t kDHCPTimeout = 15000; // 15 seconds
constexpr uint16_t kPort = 8888;         // udp port
constexpr int MAX_NODES = 3;             // Maximum number of nodes
constexpr int MAX_NUM_SAMPLES = 5000;

// Teensy
IPAddress ip(172, 31, 201, 50);
IPAddress subnet(255, 255, 0, 0);
IPAddress gateway(172, 31, 0, 1);

EthernetUDP udp;

bool ethernet_setup_done = false;

// Union functions for byte to float conversions
// IMU sends data as bytes, the union functions are used to convert
// these data into other data types

union Quaternion {
    struct {
        float x;
        float y;
        float z;
        float w;
    };
    float components[4];
    uint8_t bytes[16];
};

union Vec3 {
  struct {
    float x;
    float y;
    float z;
  };
  float components[3];
  uint8_t bytes[12];
};
Quaternion quat;
Vec3 ang_vel;
Vec3 acc;

char buffer[200];

// Checksum
union {unsigned short s; byte b[2];} checksum;

// Parameters
bool imu_sync_detected = false;  // check if the sync byte (0xFA) is detected
byte in[100];  // array to save data send from the IMU

unsigned long lastPrint = 0;
const unsigned long printInterval = 2000;


void setup() {

  pinMode(IMU_LED_PIN, OUTPUT);
  // Start Serial for printing data to the Serial Monitor
  #ifdef DEBUG_MODE
    Serial.begin(115200);
  #endif
  // Start Serial2 for IMU communication
  Serial2.begin(115200);
  //sbus_rx.Begin();

  setupEthernetStatic();
}


void loop() {
  imu_sync_detected = false;

  // Check if new IMU data is available
  if (Serial2.available() > 0) check_sync_byte();

  // If sync byte is detected, read the rest of the data
  if (imu_sync_detected) {
    read_imu_data();
  }
  /*
  if (sbus_rx.Read()) {
    //Grab the received data
    data = sbus_rx.data();

    if (ethernet_setup_done) {
      char rcBuffer[200];
      sprintf(rcBuffer, "%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d",
              data.ch[0], data.ch[1], data.ch[2], data.ch[3],
              data.ch[4], data.ch[5], data.ch[6], data.ch[7],
              data.ch[8], data.ch[9], data.ch[10], data.ch[11],
              data.ch[12], data.ch[13], data.ch[14], data.ch[15],
              data.lost_frame, data.failsafe);
      if (!udp.send("172.31.201.40", 8888, rcBuffer, strlen(rcBuffer))) {
        DEBUG_PRINT("Couldn't send RC UDP packet.\n");
      }
    }

  }*/

  delay(1); // DONT CHANGE
}


// Check for the sync byte (0xFA)
void check_sync_byte(void) {
  
  for (int i = 0; i < 6; i++) {
    Serial2.readBytes(in, 1);
    if (in[0] == 0xFA) {
      imu_sync_detected = true;
      break;
    }
  } 
  //Serial.println("hello");
}


// Read the IMU bytes
void read_imu_data(void) {
  Serial2.readBytes(in, 45);
  
  checksum.b[0] = in[44];
  checksum.b[1] = in[43];

  if (calculate_imu_crc(in, 43) == checksum.s) {
    for (int i = 0; i < 4; i++) {
      quat.bytes[i] = in[3 + i];
      quat.bytes[4 + i] = in[7 + i];
      quat.bytes[8 + i] = in[11 + i];
      quat.bytes[12 + i] = in[15 + i];
      ang_vel.bytes[i] = in[19 + i];
      ang_vel.bytes[4 + i] = in[23 + i];
      ang_vel.bytes[8 + i] = in[27 + i];

      acc.bytes[i] = in[31 + i];
      acc.bytes[4 + i] = in[35 + i];
      acc.bytes[8 + i] = in[39 + i];
      
    } 
    
    sprintf(buffer, "%f,%f,%f,%f,%f,%f,%f,%f,%f,%f",
            quat.x, quat.y, quat.z, quat.w,
            ang_vel.x, ang_vel.y, ang_vel.z,
            acc.x, acc.y, acc.z);

    
    //Serial.println(buffer);
    if (millis() - lastPrint >= printInterval) {
      lastPrint = millis();

      Serial.printf("Quat: %.3f %.3f %.3f %.3f\n", quat.x, quat.y, quat.z, quat.w);

      Serial.printf("Gyro: %.3f %.3f %.3f\n", ang_vel.x, ang_vel.y, ang_vel.z);

      Serial.printf("Accel: %.3f %.3f %.3f\n", acc.x, acc.y, acc.z);
    }
    
    if(ethernet_setup_done){
      if (!udp.send("172.31.201.40", kPort, buffer, strlen(buffer)))
      {
          DEBUG_PRINT("Couldn't send UDP packet.\n");
      }
    }

  }
}

// Calculate the 16-bit CRC for the given ASCII or binary message.
unsigned short calculate_imu_crc(byte data[], unsigned int length)
{
  unsigned int i;
  unsigned short crc = 0;
  for(i=0; i<length; i++){
    crc = (byte)(crc >> 8) | (crc << 8);
    crc ^= data[i];
    crc ^= (byte)(crc & 0xff) >> 4;
    crc ^= crc << 12;
    crc ^= (crc & 0x00ff) << 5;
  }
  return crc;
}

void setupEthernet()
{
    uint8_t mac[6];
    Ethernet.macAddress(mac);
    DEBUG_PRINT("MAC = %02x:%02x:%02x:%02x:%02x:%02x\r\n",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

    Ethernet.onLinkState([](bool state)
                        {ethernet_setup_done = state; 
                        if (state) digitalWrite(IMU_LED_PIN, HIGH);

                        else
                          digitalWrite(IMU_LED_PIN, LOW);
                        DEBUG_PRINT("[Ethernet] Link %s\r\n", state ? "ON" : "OFF"); });

    DEBUG_PRINT("Starting Ethernet with DHCP...\r\n");
    if (!Ethernet.begin())
    {
        DEBUG_PRINT("Failed to start Ethernet\r\n");
        return;
    }
    if (!Ethernet.waitForLocalIP(kDHCPTimeout))
    {
        DEBUG_PRINT("Failed to get IP address from DHCP\r\n");
        return;
    }

    DEBUG_PRINT("Ethernet speed: %d\r\n", Ethernet.linkSpeed());

    printIPAddress();

    udp.begin(kPort);
    DEBUG_PRINT("Done setting Ethernet\r\n");
    pinMode(LED_BUILTIN, OUTPUT);
    digitalWrite(LED_BUILTIN, HIGH);
    
}
void setupEthernetStatic()
{
    uint8_t mac[6];
    Ethernet.macAddress(mac);
    DEBUG_PRINT("MAC = %02x:%02x:%02x:%02x:%02x:%02x\r\n",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

    Ethernet.onLinkState([](bool state)
                         {ethernet_setup_done = state; 
                         if (state)
                            digitalWrite(IMU_LED_PIN, HIGH);

                          else
                              digitalWrite(IMU_LED_PIN, LOW);
                         DEBUG_PRINT("[Ethernet] Link %s\r\n", state ? "ON" : "OFF"); });

    // Set the static IP address
    DEBUG_PRINT("Starting Ethernet with static IP...\r\n");
    if (!Ethernet.begin(ip, subnet, gateway))
    {
      DEBUG_PRINT("Failed to start Ethernet with static IP\r\n");
      return;
    }

    DEBUG_PRINT("Ethernet speed: %d\r\n", Ethernet.linkSpeed());

    printIPAddress();

    //udp.begin(kPort);
    DEBUG_PRINT("Done setting Ethernet\r\n");
    pinMode(LED_BUILTIN, OUTPUT);
    digitalWrite(LED_BUILTIN, HIGH);

}
void printIPAddress()
{
    IPAddress ip = Ethernet.localIP();
    DEBUG_PRINT("    Local IP     = %u.%u.%u.%u\r\n", ip[0], ip[1], ip[2], ip[3]);
    ip = Ethernet.subnetMask();
    DEBUG_PRINT("    Subnet mask  = %u.%u.%u.%u\r\n", ip[0], ip[1], ip[2], ip[3]);
    ip = Ethernet.broadcastIP();
    DEBUG_PRINT("    Broadcast IP = %u.%u.%u.%u\r\n", ip[0], ip[1], ip[2], ip[3]);
    ip = Ethernet.gatewayIP();
    DEBUG_PRINT("    Gateway      = %u.%u.%u.%u\r\n", ip[0], ip[1], ip[2], ip[3]);
    ip = Ethernet.dnsServerIP();
    DEBUG_PRINT("    DNS          = %u.%u.%u.%u\r\n", ip[0], ip[1], ip[2], ip[3]);
}