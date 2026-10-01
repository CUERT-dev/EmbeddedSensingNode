// Dependencies needed
#include <stdio.h>
#include <PubSubClient.h>
#include <WiFi.h>


// Telemetry Structure
typedef struct { 
float accel_x, accel_y, accel_z; 
float gyro_x, gyro_y, gyro_z; 
float latitude; 
float longitude; 
bool  has_fix; 
uint32_t timestamp_ms; 
} TelemetryPacket; 

// WIFI Credintials
const static char* ssid = "acess";
const static char* password = "Khaled@2020";

// Core network details
const static  char* mqtt_server = "192.168.1.5"; 
const static int mqtt_port = 1883; // Or 8883 for secure connections

// Node sends on this Topic
const static char* Topic_name="cuert/sensing_node/telemetry";

// Formatting of string for Telemetry data
char* format = "Accel_x: %.4f Accel_y: %.4f Accel_z: %.4f\n"
              "Gyro_x: %.4f Gyro_y: %.4f Gyro_z:%.4f\n"
              "Latitude: %.4f Longitude: %.4f\n"
              "Has fix: %s  Timestamp_ms: %lu \n";

// Payload Buffer
char Topic_Payload[200];

// Creating Wifi client and passing it onto server handler
WiFiClient webclient;
PubSubClient client(webclient);

// Init Function needed in main to start WIFI and Server Credintials
void MQTT_Publish_init(){
    WiFi.begin(ssid,password);
    client.setServer(mqtt_server,mqtt_port);
}

// Publish Function
bool MQTT_PublishTelemetry(const TelemetryPacket *packet){

  // loop refreshes connection with server to keep it on
  client.loop();

  // Combines format and Data values into the buffer to send it on topic
  snprintf(Topic_Payload, sizeof(Topic_Payload),format,
  packet->accel_x,packet->accel_y,packet->accel_z,
  packet->gyro_x,packet->gyro_y,packet->gyro_z,
  packet->latitude,packet->longitude,
  (packet->has_fix)?"True":"false",(unsigned long)packet->timestamp_ms);

  // client then publishes payload onto topic and returns boolean for connection status
  return client.publish(Topic_name,Topic_Payload);
}
