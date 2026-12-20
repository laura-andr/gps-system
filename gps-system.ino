//import libraries
#include  <Arduino.h>
#include <Update.h>
#include <Wire.h>
#include <Preferences.h>
#include <cstring>
#include <cstdio>
#include <cstdlib>
#include <cmath>

//define physical pins
#define RX2 16
#define TX2 17
#define I2C_SDA 21 
#define I2C_SCL 22 

// INA219 Register Addresses
#define INA219_ADDR           0x43 // Set matching Python code (addr=0x43)
#define _REG_CONFIG           0x00
#define _REG_SHUNTVOLTAGE     0x01
#define _REG_BUSVOLTAGE       0x02
#define _REG_POWER            0x03
#define _REG_CURRENT          0x04
#define _REG_CALIBRATION      0x05

//Error Logs
#define ERR_AT_TIMEOUT 100
#define ERR_AT_FAILURE 101
#define ERR_GPS_INIT 200
#define ERR_GPS_INFO 201
#define ERR_GPS_FIX_TIMEOUT 202
#define ERR_NET_REGISTRATION 300
#define ERR_NET_APN 301
#define ERR_NET_OPEN 302
#define ERR_NET_CLOSE 303
#define ERR_NET_ACTIVATION 304
#define ERR_NET_IP 305
#define ERR_INIT_SOCKET_CONNECTION 400
#define ERR_SOCKET_MSG_FAILURE 401
#define ERR_HTTP_INIT_FAILURE 500
#define ERR_HTTP_GET_FAILURE 501
#define ERR_VERSION_FILE_SIZE 502
#define ERR_VERSION_FILE_READ 503
#define ERR_FIRMWARE_SIZE 504
#define ERR_INSUFFICIENT_SPACE 505
#define ERR_READ_UPDATE 506
#define ERR_UPDATE_FAILURE 507
#define ERR_SLEEP 600

struct Error {
  uint16_t code;
  uint16_t time;
};

// begin define constants 

  // INA219 Driver Constants & Tracking Variable
const uint16_t INA219_CAL_VALUE = 26868;
const float INA219_CURRENT_LSB = 0.1524; // mA per bit
const float INA219_POWER_LSB = 0.003048; // W per bit
int lowVoltageCounter = 0;               // Replaces python 'low = 0'

  // network registration
const char *APN = "fast.t-mobile.com";

  // socket constants
const char *locHost = "www.botech.com.co";
const char *locPort = "9504";
const char *locChannel = "0";

  // ota constants -- must be changed every update
const int LOCAL_VERSION = 0;
const char *dateLastOTA = "000000";

  // ota update time
const char *UPDATE_TIME_BEGIN_UTC = "053000.00";
const char *UPDATE_TIME_END_UTC = "070000.00"; //hhmmss.ss change back to 7

  // ota urls https://dl.dropboxusercontent.com/scl/fi/.../<filename>?rlkey=...&st=...&dl=1
const char *version_url = "https://dl.dropboxusercontent.com/scl/fi/r0rhfi73h7iciwrlumrls/version.txt?rlkey=ddjovrejh5wg06vr26z63uvmu&st=9zyuv7eo&dl=1";
const char *firmware_url = "https://dl.dropboxusercontent.com/scl/fi/1x22iaxccj0rqc2e2tuvf/firmware.ino.bin?rlkey=eh8112jyw16821s8k884o9d76&st=u3ulhjbe&dl=1";

  // gps constant
const int ACTIVE_GPS_INTERVAL = 10; // tracking interval in seconds
const int IDLE_GPS_INTERVAL = 30*60; 
RTC_DATA_ATTR int bootCount = 0;

  // send old location constants
const int NMEA_ARRAY_LENGTH = 800; // number old nmea sentences stored (1500 overflowed static DRAM by ~41 KB)
const int PACKAGE_SIZE = 100; // number old nmea sentences sent at once
  //  nmea constants
constexpr size_t NMEA_MAX_LEN       = 83;   // NMEA 0183 standard max 82 chars + '\0'
constexpr size_t SERIAL_LINE_MAX    = 256;  // Max line length from SIM7670G UART
constexpr size_t GPS_FIELDS_COUNT   = 18;   // Number of CSV fields in +CGNSSINFO
constexpr size_t GPS_FIELD_MAX_LEN  = 20;   // Max chars per individual CSV field
constexpr size_t PAYLOAD_MAX_LEN    = 128;  // Max length for >IU=...,+QGPSGNMEA: ...<\r\n

  // buffer sizes for AT traffic
constexpr size_t AT_RESP_MAX        = 256;  // Max collected response text for one AT command
constexpr size_t AT_CMD_MAX         = 320;  // Max length of one AT command (long enough for the dropbox urls)

  // threshold values to limit number of old nmea sentences stored
const int THRESH_DIST = 300; //in meters
const int THRESH_BEARING = 10; //in degrees

  // AT command timeouts
const unsigned long TO_LOCAL = 2000;
const unsigned long TO_CELL = 10000;
const unsigned long TO_SOCKET = 10000;

//begin define global variables
  // network
bool networkDown = false;

  // device id
Preferences preferences;
const size_t DEVICE_ID_MAX_LEN = 16;
char DEVICE_ID[DEVICE_ID_MAX_LEN];

  // gps global variables
unsigned long lastLocUpdate = 0;
unsigned long gpsStartTime = 0;

char gpsData[SERIAL_LINE_MAX];
size_t gpsDataLen = 0;

char gpsFields[GPS_FIELDS_COUNT][GPS_FIELD_MAX_LEN];
char nmeaSentence[NMEA_MAX_LEN];
size_t nmeaLen = 0;

char nmeaArray[NMEA_ARRAY_LENGTH][NMEA_MAX_LEN];
uint8_t nmeaArrayLens[NMEA_ARRAY_LENGTH]; // Parallel length tracking for O(1) lookups (max 82 fits in a byte)
int nmeaIndex = 0;

  // ota global variables
bool otaExecutedToday = false; 
int serverVersion = 0;
int firmwareSize = 0;

  // error log global variables
const int ERROR_ARRAY_LENGTH = 100;
Error errorLog[ERROR_ARRAY_LENGTH];
int errorIndex = 0;
char dateErrorLogSent[8] = "000000";

// function headers
void stop();
void addError(int code);
void sendErrorLog();
void getDeviceID();
void setDeviceID(const char* newID);
size_t getTime(char *outBuf);
size_t getDate(char *outBuf);
uint16_t convertHhmmssToMinutes(char *utc, size_t len);
void setupPDP();
void setupSSL();
void startSocket();
bool ATNETOPEN();
bool ATNETCLOSE();
bool ATCIPOPEN(const char* host, const char* port, const char* channel);
size_t sendAT(const char* msg, char* respBuf, size_t respSize, unsigned long timeout);
size_t sendAT(const char* msg, unsigned long timeout); // convenience overload: response not needed
bool sendATincludes(const char* msg, const char* inclusion, unsigned long timeout);
size_t sendATHTTPREAD(int numBytesToRead, char* payloadBuf, size_t payloadMax, unsigned long timeout);
long httpGET(const char* url);
void downloadNewVersion();
void setupGPS();
void fixLocation();
bool getGPS();
void buildNmea();
void ddToDegMin(const char* ddStr, bool isLat, char* outBuf, size_t outSize);
int csvToArray(const char* data, char separator, char arrayOut[][GPS_FIELD_MAX_LEN], int maxItems);
size_t appendChecksum(char* sentence, size_t currentLen, size_t maxLen);
void addNmeaToArray();
bool CIPSEND(const char* payload, size_t payloadLen, const char* channel);
void sendNmeaSentence();
void sendOldNmeaToSocket();
void INA219_writeRegister(uint8_t reg, uint16_t value);
uint16_t INA219_readRegister(uint8_t reg);
void setupINA219();
float INA219_getBusVoltage_V();
float INA219_getShuntVoltage_mV();
float INA219_getCurrent_mA();
float INA219_getPower_W();
void checkPowerStatus();
bool isActive();
// added prototypes
size_t trimLine(char* s);
void copyField(char* dst, const char* src, size_t len);
size_t addChecksum(const char* sentence, char* out, size_t outSize);
bool parseHttpAction(const char* resp, int* status, long* len);
void waitForResponse();
void recoverNetwork();
int checkVersion();
double calculateFlatDistance(double lat1, double lon1, double lat2, double lon2);
double distanceMeters(double lat1_dm, double lon1_dm, double lat2_dm, double lon2_dm);



void setup() {
  delay(3000);
  Serial.begin(115200);
  Serial2.setRxBufferSize(4096); // default 256 bytes is too small for 1KB HTTPREAD chunks (must be before begin)
  Serial2.begin(115200, SERIAL_8N1, RX2, TX2);
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setTimeOut(50);
  setupINA219();
  
  delay(1000);

  setDeviceID("189"); // DO THIS ONE TIME PER ESP 32 AND DELETE
  getDeviceID();
  
  delay(1000);
  sendAT("AT", TO_LOCAL);
  delay(1000);
  sendAT("AT+IPR=115200", TO_LOCAL);
  delay(1000);  
  sendAT("AT+CRESET", TO_LOCAL);
  delay(1000);
  sendAT("AT+IPR=115200", TO_LOCAL);
  if (isActive() || bootCount+1 == 2){
    setupGPS();
    setupPDP();
    fixLocation();
    startSocket();
    setupSSL();
  }

  lastLocUpdate = millis();
}

void loop() {
  if (isActive()){
    if(millis() - lastLocUpdate >= (ACTIVE_GPS_INTERVAL * 1000)){
      lastLocUpdate = millis();
      if (getGPS()){
        sendNmeaSentence();
      }
    }
  } else {
    bootCount++;
    if (bootCount == 2){
      bootCount = 0;
      fixLocation();
      if(getGPS()){
        sendNmeaSentence();
      }
      char curTime[7];
      getTime(curTime);
      if (strcmp(curTime, UPDATE_TIME_BEGIN_UTC) >= 0 && strcmp(curTime, UPDATE_TIME_END_UTC) <= 0) {
        char curDate[7];
        getDate(curDate);
        if (strcmp(dateErrorLogSent, curDate) != 0){
          Serial.println("SENDING ERROR LOG");
          sendErrorLog();
        }
        if (strcmp(dateLastOTA, curDate) != 0) {
          downloadNewVersion();
        }
      }
    }
    int count = 0;
    bool failed = false;
    while (ESP_OK != esp_sleep_enable_timer_wakeup(IDLE_GPS_INTERVAL/2 * 1000000ULL)){
      if (count == 3){
        bootCount = 0;
        addError(ERR_SLEEP);
        failed = true;
        break;
      }
      yield();
      count++;
    }
    if (!failed){
      Serial.flush();
      esp_deep_sleep_start(); 
    }
  }
}

//helper functions
void stop() {
  for (int i = 0; i < errorIndex; i++) {
    Serial.printf("%u %u\n", (unsigned)errorLog[i].time, (unsigned)errorLog[i].code);
  }
  ESP.restart();
}

void addError(int code) {
  if (errorIndex < ERROR_ARRAY_LENGTH) {
    char time[7];
    size_t len = getTime(time);
    Error error;
    error.code = (uint16_t)code;
    error.time = convertHhmmssToMinutes(time, len);
    errorLog[errorIndex++] = error;
  }
}

void sendErrorLog(){
  //send with format [{time, code}, {time, code}...]
  startSocket();

  static char payload[ERROR_ARRAY_LENGTH * 14 + 32];
  size_t len = snprintf(payload, sizeof(payload), ">EL=%s,[", DEVICE_ID);
  size_t headerLen = len;

  for (int i = 0; i < errorIndex; i++) {
    Serial.printf("ERROR: %u %u\n", (unsigned)errorLog[i].time, (unsigned)errorLog[i].code);
    if (errorLog[i].code != 0) {
      len += snprintf(payload + len, sizeof(payload) - len, "%s{%u,%u}",
                      (len > headerLen) ? "," : "",
                      (unsigned)errorLog[i].time, (unsigned)errorLog[i].code);
    }
  }
  len += snprintf(payload + len, sizeof(payload) - len, "]<\r\n");

  if (CIPSEND(payload, len, locChannel)) {    
    getDate(dateErrorLogSent);
    errorIndex = 0; // whole log was sent
  }
}

void getDeviceID() {
  memset(DEVICE_ID, 0, DEVICE_ID_MAX_LEN);
  preferences.begin("storage", true);
  preferences.getBytes("device_id", DEVICE_ID, DEVICE_ID_MAX_LEN - 1);
  
  preferences.end();
}

void setDeviceID(const char *newID) {
  if (strlen(newID) >= DEVICE_ID_MAX_LEN) {
    Serial.println("[ERROR] Device ID too long.");
    return;
  }
  getDeviceID();
  
  if (strcmp(DEVICE_ID, newID) != 0) {
    preferences.begin("storage", false);  
    preferences.putBytes("device_id", newID, strlen(newID)+1);
    
    preferences.end();
    
    Serial.print("[SUCCESS] New Device ID written to flash: ");
    Serial.println(newID);
    return;
  }

  Serial.println("[SYSTEM] Device ID is already set to this value. Skipping write.");
}
// outBuf[7]
size_t getTime(char *outBuf) {
  if (getGPS()) {
    if (strlen(gpsFields[10]) >= 6) {
      return snprintf(outBuf, 7, "%s", gpsFields[10]);
    }
  }
  const char *def = "000000";
  return (size_t) snprintf(outBuf, 7, "%s", def);
}
// outBuf[7]  (ddmmyy)
size_t getDate(char *outBuf) {
  if(getGPS()){
    if (strlen(gpsFields[9]) >= 6) {
      return (size_t) snprintf(outBuf, 7, "%s", gpsFields[9]);
    }
  }
  const char *def = "000000";
  return (size_t) snprintf(outBuf, 7, "%s", def);
}

//minutes since midnight utc
//utcStr[8]
uint16_t convertHhmmssToMinutes(char *utc, size_t len) {
  if (len < 4 || utc == NULL) {
    return 0;
  }
  char hoursBuf[3];
  snprintf(hoursBuf, 3, "%s", utc);
  int hours = strtoul(hoursBuf, NULL, 10);

  char minutesBuf[3];
  snprintf(minutesBuf, 3, "%s", &utc[2]);
  int minutes = strtoul(minutesBuf, NULL, 10);
  
  return (uint16_t) ((hours * 60) + minutes);
}

// strips leading/trailing whitespace in place, returns new length (replaces String::trim)
size_t trimLine(char* s) {
  size_t start = 0;
  while (s[start] == ' ' || s[start] == '\t' || s[start] == '\r' || s[start] == '\n') start++;
  size_t len = strlen(s + start);
  if (start > 0) memmove(s, s + start, len + 1);
  while (len > 0 && (s[len-1] == ' ' || s[len-1] == '\t' || s[len-1] == '\r' || s[len-1] == '\n')) {
    s[--len] = '\0';
  }
  return len;
}

// --- Network / AT helpers ---

void setupPDP(){
  bool recovered = true;
  if (!sendATincludes("AT+CEREG?", ",1", TO_CELL) && !sendATincludes("AT+CEREG?", ",5", TO_CELL)) {  
    sendAT("AT+COPS=2", TO_CELL); 
    delay(1500);
    sendAT("AT+COPS=0", TO_CELL); 
    
    unsigned long regStart = millis();
    recovered = false;
    
    while (millis() - regStart < 15000) {
      if (sendATincludes("AT+CEREG?", ",1", TO_CELL) || sendATincludes("AT+CEREG?", ",5", TO_CELL)) {
        recovered = true;
        break; 
      }
      delay(1000);
      yield();
    }
  }

  if (!recovered){
    addError(ERR_NET_REGISTRATION);
    stop();
  }

  sendAT("AT+CGACT=0,1", TO_CELL);

  char cmd[AT_CMD_MAX];
  snprintf(cmd, sizeof(cmd), "AT+CGDCONT=1,\"IPV4V6\",\"%s\"", APN);
  if (sendATincludes(cmd, "ERROR", TO_CELL)){    
    addError(ERR_NET_APN);
    stop();
  }

  if (sendATincludes("AT+CGACT=1,1", "ERROR", TO_CELL)){
    addError(ERR_NET_ACTIVATION);
    stop();
  }

  if (!sendATincludes("AT+NETOPEN?", "+NETOPEN: 1", TO_CELL)){
    if (!ATNETOPEN()){
      ATNETCLOSE();
      if(!ATNETOPEN()){
        stop();
      }
    }
  }

  char ipResponse[AT_RESP_MAX];
  sendAT("AT+CGPADDR=1", ipResponse, sizeof(ipResponse), TO_LOCAL);
  if (!(strstr(ipResponse, "+CGPADDR:") != nullptr && strstr(ipResponse, "\"\"") == nullptr && strstr(ipResponse, "ERROR") == nullptr)) {
   addError(ERR_NET_IP);
   stop();
  }
}

void setupSSL(){
  sendAT("AT+HTTPTERM", TO_CELL);
  delay(100);
  sendAT("AT+HTTPINIT", TO_CELL);
  delay(100);

  sendAT("AT+CSSLCFG=\"sslversion\",0,4", TO_LOCAL); 
  sendAT("AT+CSSLCFG=\"authmode\",0,0", TO_LOCAL);   
  sendAT("AT+CSSLCFG=\"enableSNI\",0,1", TO_LOCAL);  
  sendAT("AT+CSSLCFG=\"ciphersuites\",0,0xFFFF", TO_LOCAL);
}

void recoverNetwork(){
  Serial.println("[NET] Network is down. Starting recovery...");
  sendAT("AT+CIPCLOSE=0", TO_LOCAL);
  delay(100);
  ATNETCLOSE();
  delay(1500);
  char response[AT_RESP_MAX];
  sendAT("AT+CEREG?", response, sizeof(response), TO_LOCAL);
  if (strstr(response, ",1") != nullptr || strstr(response, ",5") != nullptr){
    Serial.println("[NET] Cell connection recovered");
    if (ATNETOPEN()) {
      networkDown = false; 
      Serial.println("[NET] Stack re-opened successfully.");
    }
  }
  if (strstr(response, ",0") != nullptr){
    sendAT("AT+CFUN=1", TO_LOCAL);
  }
}

void startSocket(){
  if (networkDown){
    recoverNetwork();
  }

  sendAT("AT+CIPCLOSE=0", TO_LOCAL);
  delay(150);
  
  Serial.println("[SOCKET] Opening fresh link...");
  ATCIPOPEN(locHost, locPort, "0");
}

bool ATNETOPEN() {
  unsigned long timeout = TO_CELL;
  for (int tries = 0; tries<4; tries++) {
    bool retry = false;
    char curLine[SERIAL_LINE_MAX];
    size_t lineLen = 0;

    Serial2.println("AT+NETOPEN");

    unsigned long start = millis();
    while (millis() - start < timeout/3) {
      while (Serial2.available() > 0) {
        char c = Serial2.read();
        Serial.write(c);
        if (c == '\n') {
          curLine[lineLen] = '\0';
          if (trimLine(curLine) > 0) {
            if (strstr(curLine, "+NETOPEN:") != nullptr){
              if(strstr(curLine, "+NETOPEN: 0") != nullptr){
                return true;
              }
              retry = true;
              break;
            }
            if (strstr(curLine, "ERROR") != nullptr){
              retry = true;
              break;
            }
          }
          lineLen = 0;
        }
        else if (c != '\r') {
          if (lineLen < sizeof(curLine) - 1) curLine[lineLen++] = c;
        }
      }
      yield();
      if (retry) break;
      delay(1);
    }
    addError(ERR_NET_OPEN);
    delay(500);
  }
  addError(ERR_AT_TIMEOUT);
  return false;
}

bool ATNETCLOSE() {
  unsigned long timeout = TO_SOCKET;
  for (int tries = 0; tries<4; tries++) {
    while(Serial2.available()){
      Serial.write(Serial2.read()); 
    }

    bool retry = false;
    char curLine[SERIAL_LINE_MAX];
    size_t lineLen = 0;
    Serial2.println("AT+NETCLOSE");

    unsigned long start = millis();
    while (millis() - start < timeout) {
      while (Serial2.available() > 0) {
        char c = Serial2.read();
        Serial.write(c);
        if (c == '\n') {
          curLine[lineLen] = '\0';
          if (trimLine(curLine) > 0) {
            if (strstr(curLine, "OK") != nullptr || strstr(curLine, "+NETCLOSE: 2") != nullptr || strstr(curLine, "+NETCLOSE: 0") != nullptr){
              return true;
            }
            if (strstr(curLine, "ERROR") != nullptr){
              retry = true;
              break;
            }
          }
          lineLen = 0;
        }
        else if (c != '\r') {
          if (lineLen < sizeof(curLine) - 1) curLine[lineLen++] = c;
        }
      }
      yield();
      if (retry) break;
      waitForResponse();
    }
    addError(ERR_NET_CLOSE);
    delay(500);
  }
  addError(ERR_AT_TIMEOUT);
  return false;
}

bool ATCIPOPEN(const char* host, const char* port, const char* channel){
  unsigned long timeout = TO_SOCKET;

  char openOk0[24];
  char openOk4[24];
  char closeCmd[32];
  char cmd[AT_CMD_MAX];
  snprintf(openOk0, sizeof(openOk0), "+CIPOPEN: %s,0", channel);
  snprintf(openOk4, sizeof(openOk4), "+CIPOPEN: %s,4", channel);
  snprintf(closeCmd, sizeof(closeCmd), "AT+CIPCLOSE=%s", channel);
  snprintf(cmd, sizeof(cmd), "AT+CIPOPEN=%s,\"TCP\",\"%s\",%s", channel, host, port);

  for (int tries = 0; tries<4; tries++) {
    while(Serial2.available()){
      Serial.write(Serial2.read());
    }

    bool retry = false;
    char curLine[SERIAL_LINE_MAX];
    size_t lineLen = 0;

    Serial2.println(cmd);

    unsigned long start = millis();
    while (millis() - start < timeout) {
      while (Serial2.available() > 0) {
        char c = Serial2.read();
        Serial.write(c);
        if (c == '\n') {
          curLine[lineLen] = '\0';
          if (trimLine(curLine) > 0) {
            if (strstr(curLine, "+CIPOPEN:") != nullptr){
              if(strstr(curLine, openOk0) != nullptr || strstr(curLine, openOk4) != nullptr){
                return true;
              }
              retry = true;
              break;
            }
            if (strstr(curLine, "ERROR") != nullptr){
              retry = true;
              break;
            }
          }
          lineLen = 0;
        }
        else if (c != '\r') {
          if (lineLen < sizeof(curLine) - 1) curLine[lineLen++] = c;
        }
      }
      yield();
      if (retry) break;
      waitForResponse();
    }
    addError(ERR_INIT_SOCKET_CONNECTION);
    sendAT(closeCmd, TO_LOCAL);
    delay(500);
  }
  addError(ERR_AT_FAILURE);
  return false;
}

// Sends msg, collects the (trimmed, newline separated) response lines into respBuf (may be nullptr).
// Returns the length of the response text.
size_t sendAT(const char* msg, char* respBuf, size_t respSize, unsigned long timeout) {
  int numTries = 0;
  while (numTries < 4) {
    while (Serial2.available() > 0) {
      Serial2.read(); 
    }
    size_t outLen = 0;
    if (respBuf != nullptr && respSize > 0) respBuf[0] = '\0';
    char curLine[SERIAL_LINE_MAX];
    size_t lineLen = 0;
    Serial2.println(msg);
    unsigned long start = millis();
    while (millis() - start < timeout/3) {
      while (Serial2.available() > 0) {
        char c = Serial2.read();
        Serial.write(c);
        if (c == '\n') {
          curLine[lineLen] = '\0';
          if (trimLine(curLine) > 0) {
            if (respBuf != nullptr && respSize > 0) {
              outLen += snprintf(respBuf + outLen, respSize - outLen, "%s\n", curLine);
              if (outLen >= respSize) outLen = respSize - 1;
            }
            if (strstr(curLine, "OK") != nullptr) return outLen;
            if (strstr(curLine, "ERROR") != nullptr) return outLen;
          }
          lineLen = 0;
        }
        else if (c != '\r') {
          if (lineLen < sizeof(curLine) - 1) curLine[lineLen++] = c;
        }
      }
      yield();
    }
    delay(500);
    numTries++;
  }
  addError(ERR_AT_TIMEOUT);
  if (respBuf != nullptr && respSize > 0) {
    return snprintf(respBuf, respSize, "ERROR_TIMEOUT");
  }
  return 0;
}

size_t sendAT(const char* msg, unsigned long timeout) {
  return sendAT(msg, nullptr, 0, timeout);
}

bool sendATincludes(const char* msg, const char* inclusion, unsigned long timeout){
  char response[AT_RESP_MAX];
  sendAT(msg, response, sizeof(response), timeout);
  return strstr(response, inclusion) != nullptr;
}

// Reads numBytesToRead bytes of the http body into payloadBuf (null terminated, binary safe).
// Returns number of bytes stored (0 on failure).
size_t sendATHTTPREAD(int numBytesToRead, char* payloadBuf, size_t payloadMax, unsigned long timeout) {
  if (payloadBuf == nullptr || payloadMax == 0) return 0;
  payloadBuf[0] = '\0';

  while (Serial2.available() > 0) {
      Serial.write(Serial2.read());
  }
  Serial2.print("AT+HTTPREAD=0,");
  Serial2.println(numBytesToRead);
  
  unsigned long start = millis();
  char curLine[SERIAL_LINE_MAX];
  size_t lineLen = 0;
  bool headerFound = false;
  int dataLen = -1;
  int bytesCollected = 0;

  while (millis() - start < timeout) {
    while (Serial2.available() > 0) {
      char c = Serial2.read();
      Serial.write(c); 

      if (!headerFound) {
        if (c == '\n') {
          curLine[lineLen] = '\0';
          if (trimLine(curLine) > 0) {
            if (strstr(curLine, "ERROR") != nullptr) {
              return 0; 
            }
            char* tag = strstr(curLine, "+HTTPREAD:");
            if (tag != nullptr) {
              char* p = tag + 10;
              while (*p == ' ') p++;
              if (strncmp(p, "DATA,", 5) == 0) p += 5; // some firmwares send "+HTTPREAD: DATA,<len>"
              dataLen = atoi(p);
              headerFound = true;
              if (dataLen <= 0) return 0;
            }
          }
          lineLen = 0;
        } else if (c != '\r') {
          if (lineLen < sizeof(curLine) - 1) curLine[lineLen++] = c;
        }
      } else {
        if ((size_t)bytesCollected < payloadMax - 1) {
          payloadBuf[bytesCollected] = c;
        }
        bytesCollected++;
        if (bytesCollected >= dataLen) {
          size_t stored = ((size_t)bytesCollected < payloadMax - 1) ? (size_t)bytesCollected : payloadMax - 1;
          payloadBuf[stored] = '\0';
          return stored;
        }
      }
    }
    yield();
  }

  return 0;
}

void waitForResponse(){
  unsigned long startWait = millis();
  while (Serial2.available() == 0){
    if (millis() - startWait > 2000) {
      yield();
      return;
    }
  }
}

// parses "+HTTPACTION: <method>,<status>,<len>"
bool parseHttpAction(const char* resp, int* status, long* len) {
  const char* p = strstr(resp, "+HTTPACTION:");
  if (p == nullptr) return false;
  return sscanf(p, "+HTTPACTION: %*d,%d,%ld", status, len) == 2;
}

// --- HTTP/OTA helpers ---
long httpGET(const char* url) {
  int tries = 0;
  char cmd[AT_CMD_MAX];

  while (tries < 3){
    sendAT("AT+HTTPTERM", TO_CELL); 
    delay(100);
    
    if (!sendATincludes("AT+HTTPINIT", "OK", TO_CELL)){
      addError(ERR_HTTP_INIT_FAILURE);
      tries++;
      delay(500);
      continue;
    } 
    
    snprintf(cmd, sizeof(cmd), "AT+HTTPPARA=\"URL\",\"%s\"", url);
    if (!sendATincludes(cmd, "OK", TO_CELL)){
      addError(ERR_HTTP_GET_FAILURE);
      sendAT("AT+HTTPTERM", TO_CELL);
      tries++;
      delay(500);
      continue;
    } 
    
    Serial2.println("AT+HTTPACTION=0");
    
    char actionResponse[192];
    size_t actionLen = 0;
    actionResponse[0] = '\0';
    unsigned long actionStart = millis();
    bool foundActionNotification = false;
    
    while (millis() - actionStart < 20000) { 
      while (Serial2.available() > 0) {
        char c = Serial2.read();
        Serial.write(c); 
        if (actionLen < sizeof(actionResponse) - 1) {
          actionResponse[actionLen++] = c;
          actionResponse[actionLen] = '\0';
        }
        
        if (c == '\n' && strstr(actionResponse, "+HTTPACTION:") != nullptr) {
          foundActionNotification = true;
          break;
        }
      }
      if (foundActionNotification) break;
      yield();
    }
    
    Serial.printf("FULL ACTION RESP: [%s]\n", actionResponse);

    int status = 0;
    long dataLen = 0;
    if (parseHttpAction(actionResponse, &status, &dataLen)) {
      if (status == 200) {
        return dataLen; 
      } else {
        Serial.printf("\nDropbox Connection Rejected. Error Code: %d\n", status);
      }
    }
    
    tries++;
    delay(500);
  }
  
  addError(ERR_HTTP_GET_FAILURE);
  return 0; 
}

int checkVersion() {
  Serial.println("\nChecking for available firmware updates...");
  
  long metadataFileSize = httpGET(version_url); 
  if (metadataFileSize <= 0) {
    addError(ERR_VERSION_FILE_SIZE);
    Serial.println("[ERROR] Failed to obtain valid version.txt size from server.");
    return -1;
  }
  
  int tries = 0;
  while (tries < 3) {
    char response[64];
    sendATHTTPREAD((int)metadataFileSize, response, sizeof(response), TO_CELL);
    Serial.printf("READRESPONSE%s\n", response);

    char* newline = strchr(response, '\n');
    if (newline != nullptr) {
      *newline = '\0';
      const char* verStr = response;
      const char* sizeStr = newline + 1;
      
      serverVersion = atoi(verStr);
      firmwareSize = atoi(sizeStr);
      
      Serial.printf("[SUCCESS] Metadata Sync -> Target Version: %d | Expected Size: %ld bytes\n", serverVersion, firmwareSize);
      return serverVersion;
    } else {
      Serial.println("[ERROR] Failed to parse version information.");
      stop();
    }
  }
  return -1;
}

void downloadNewVersion() {
  checkVersion();
  if (firmwareSize <= 0) {
    Serial.println("Error: Valid firmware size not found. Aborting.");
    return;
  }
  if (serverVersion <= LOCAL_VERSION) {
    Serial.println("Firmware is up to date. Skipping OTA.");
    return;
  }

  if (!Update.begin(firmwareSize)) {
    Serial.printf("CRITICAL ERROR: File size (%ld bytes) exceeds available space!\n", firmwareSize);
    return;
  }

  long currentPosition = 0;
  const int chunkSize = 1024; 
  bool downloadComplete = false;
  static char payload[chunkSize + 1];
  char cmd[AT_CMD_MAX];

  while (currentPosition < firmwareSize && !downloadComplete) {
    sendAT("AT+HTTPTERM", TO_CELL);
    delay(100);
    sendAT("AT+HTTPINIT", TO_CELL);
    delay(100);
    snprintf(cmd, sizeof(cmd), "AT+HTTPPARA=\"URL\",\"%s\"", firmware_url);
    sendAT(cmd, TO_CELL);

    long endPosition = currentPosition + chunkSize - 1;
    if (endPosition >= firmwareSize) {
      endPosition = firmwareSize - 1;
    }
    long targetBytesThisChunk = (endPosition - currentPosition) + 1;
    
    snprintf(cmd, sizeof(cmd), "AT+HTTPPARA=\"USERDATA\",\"Range: bytes=%ld-%ld\"", currentPosition, endPosition);
    sendAT(cmd, TO_CELL);

    Serial2.println("AT+HTTPACTION=0");
    
    char actionResponse[192];
    size_t actionLen = 0;
    actionResponse[0] = '\0';
    unsigned long actionStart = millis();
    long receivedBytes = 0;
    while (millis() - actionStart < 20000) {
      while (Serial2.available() > 0) {
        char c = Serial2.read();
        Serial.write(c);
        if (actionLen < sizeof(actionResponse) - 1) {
          actionResponse[actionLen++] = c;
          actionResponse[actionLen] = '\0';
        }
        if (c == '\n' && strstr(actionResponse, "+HTTPACTION:") != nullptr) break;
      }
      if (strstr(actionResponse, "+HTTPACTION:") != nullptr) break;
      yield();
    }

    int status = 0;
    if (parseHttpAction(actionResponse, &status, &receivedBytes)) {
      if (status != 200 && status != 206) {
        Serial.printf("\nNetwork error at position %ld. Status: %d\n", currentPosition, status);
        Update.abort();
        return;
      }
    } else {
      Serial.println("No HTTPACTION response received.");
      Update.abort();
      return;
    }

    if (receivedBytes <= 0) {
      downloadComplete = true;
      break;
    }

    size_t payloadLen = sendATHTTPREAD((int)targetBytesThisChunk, payload, sizeof(payload), TO_CELL);
    if (payloadLen == 0) {
      Serial.println("Error: HTTPREAD returned no data.");
      Update.abort();
      return;
    }

    long bytesToWrite = (long)payloadLen;
    if (bytesToWrite > (firmwareSize - currentPosition)) {
      bytesToWrite = firmwareSize - currentPosition;
    }

    size_t bytesWritten = Update.write((uint8_t*)payload, (size_t)bytesToWrite);
    if ((long)bytesWritten != bytesToWrite) {
      Serial.println("Error: Update.write failed.");
      Update.abort();
      return;
    }
    currentPosition += bytesToWrite;

    Serial.printf("Verified Download Progress: %.2f%% (%ld / %ld bytes flashed)\n",
                  ((float)currentPosition / firmwareSize) * 100, currentPosition, firmwareSize);
    
    if (currentPosition >= firmwareSize) {
      downloadComplete = true;
    }
  }

  if (Update.end() && Update.isFinished()) {
    Serial.println("\n[SUCCESS] Binary matches signature constraints! Rebooting...");
    sendAT("AT+HTTPTERM", TO_CELL);
    delay(500);
    ESP.restart();
  } else {
    Serial.printf("\n[FAILURE] Update verification failed. Core reason: %s\n", Update.errorString());
    sendAT("AT+HTTPTERM", TO_CELL);
  }
}

//-- GPS Helpers--
void setupGPS(){
  sendAT("AT+CGNSSPWR=0", TO_LOCAL);
  delay(500);
  if (!sendATincludes("AT+CGNSSPWR=1", "OK", 10000)){
    if (sendATincludes("AT+CFUN?", "1", 1000)){
      addError(ERR_GPS_INIT);
      stop();
    }
    else if (sendATincludes("AT+CFUN=1", "ERROR", TO_LOCAL)){
        addError(ERR_GPS_INIT);
        stop();
    }
    sendAT("AT+CGNSSPWR=0", TO_LOCAL);
    delay(500);
    if (!(sendATincludes("AT+CGNSSPWR=1", "OK", 10000))){
      addError(ERR_GPS_INIT);
      stop();
    }
  }
}

void fixLocation(){
  gpsStartTime = millis();
  char response[AT_RESP_MAX];
  sendAT("AT+CGNSSINFO", response, sizeof(response), TO_LOCAL);
  if (strstr(response, "ERROR") != nullptr){
    stop();
  }
  while (sendATincludes("AT+CGNSSINFO", ",,,,", TO_LOCAL)){
    Serial.println(millis() - gpsStartTime);
    if (millis() - gpsStartTime > 480000){
      setupGPS();
      gpsStartTime = millis();
      addError(ERR_GPS_FIX_TIMEOUT);
    }
    yield();
    delay(500);
  }
  Serial.println("GPS location fixed");
}

bool getGPS(){
char curLine[SERIAL_LINE_MAX];
    size_t lineIdx = 0;
    bool foundData = false;

    while (Serial2.available() > 0) {
        char c = Serial2.read();
        Serial.write(c);

        if (c == '\n') {
            if (lineIdx > 0) {
                curLine[lineIdx] = '\0';

                char* tagPtr = strstr(curLine, "+CGNSSINFO:");
                if (tagPtr != nullptr) {
                    char* dataStart = tagPtr + 11;
                    size_t offset = dataStart - curLine;
                    if (lineIdx > offset) {
                        gpsDataLen = lineIdx - offset;
                        if (gpsDataLen >= sizeof(gpsData)) {
                            gpsDataLen = sizeof(gpsData) - 1;
                        }
                        memcpy(gpsData, dataStart, gpsDataLen);
                        gpsData[gpsDataLen] = '\0';
                        foundData = true;
                    }
                }
            }
            lineIdx = 0;
        } else if (c != '\r') {
            if (lineIdx == 0 && (c == ' ' || c == '\t')) {
                continue;
            }
            if (lineIdx < sizeof(curLine) - 1) {
                curLine[lineIdx++] = c;
            }
        }
        delay(1);
    }

    if (!foundData) return false;
    buildNmea();
    return true;
}

void buildNmea() {
    csvToArray(gpsData, ',', gpsFields, GPS_FIELDS_COUNT);

    if (gpsFields[0][0] == '\0' || strcmp(gpsFields[0], "0") == 0 ||
        gpsFields[5][0] == '\0' || gpsFields[7][0] == '\0') {
        
        int written = snprintf(nmeaSentence, sizeof(nmeaSentence), "$GPRMC,,V,,,,,,,,,,N,V");
        nmeaLen = (written > 0) ? static_cast<size_t>(written) : 0;
    } else {
        char lat[16];
        char lon[16];
        ddToDegMin(gpsFields[5], true, lat, sizeof(lat));
        ddToDegMin(gpsFields[7], false, lon, sizeof(lon));

        int written = snprintf(nmeaSentence, sizeof(nmeaSentence),
                               "$GPRMC,%s,A,%s,%s,%s,%s,%s,%s,%s,,,A,V",
                               gpsFields[10], lat, gpsFields[6], lon,
                               gpsFields[8], gpsFields[12], gpsFields[13], gpsFields[9]);
        nmeaLen = (written > 0) ? static_cast<size_t>(written) : 0;
    }

    if (nmeaLen >= sizeof(nmeaSentence)) {
        nmeaLen = sizeof(nmeaSentence) - 1;
    }

    Serial.println(nmeaSentence);
}

void ddToDegMin(const char* ddStr, bool isLat, char* outBuf, size_t outSize) {
  if (ddStr[0] == '\0') {
    outBuf[0] = '\0';
    return;
  }

  double dd = atof(ddStr);
  bool negative = dd < 0.0;
  if (negative) dd = -dd;

  int deg = (int)dd;
  double frac = dd - (double)deg;
  double minutes = frac * 60.0;

  long minFrac = (long)round((minutes - floor(minutes)) * 10000.0);
  int minWhole = (int)floor(minutes);
  if (minFrac >= 10000) {
    minFrac = 0;
    minWhole += 1;
    if (minWhole >= 60) {
      minWhole = 0;
      deg += 1;
    }
  }

  if (isLat) {
    snprintf(outBuf, outSize, "%02d%02d.%04ld", deg, minWhole, minFrac);
  } else {
    snprintf(outBuf, outSize, "%03d%02d.%04ld", deg, minWhole, minFrac);
  }
}

double calculateFlatDistance(double lat1, double lon1, double lat2, double lon2) {
  double latMid = (lat1 + lat2) * 0.017453292519943295 / 2.0; 
  double m_per_deg_lat = 111132.954 - 559.822 * cos(2 * latMid) + 1.175 * cos(4 * latMid);
  double m_per_deg_lon = 111412.84 * cos(latMid) - 93.5 * cos(3 * latMid);

  double deltaLat = (lat1 - lat2) * m_per_deg_lat;
  double deltaLon = (lon1 - lon2) * m_per_deg_lon;

  return sqrt(deltaLat * deltaLat + deltaLon * deltaLon); 
}

double distanceMeters(double lat1_dm, double lon1_dm, double lat2_dm, double lon2_dm) {
  auto dmToDec = [](double dm)->double {
    int deg = (int)(dm / 100.0);
    double minutes = dm - (double)deg * 100.0;
    return (double)deg + (minutes / 60.0);
  };

  double lat1 = dmToDec(lat1_dm);
  double lon1 = dmToDec(lon1_dm);
  double lat2 = dmToDec(lat2_dm);
  double lon2 = dmToDec(lon2_dm);

  return calculateFlatDistance(lat1, lon1, lat2, lon2);
}

// copies up to len chars of src into dst (max GPS_FIELD_MAX_LEN), skipping leading spaces
void copyField(char* dst, const char* src, size_t len) {
  while (len > 0 && (*src == ' ' || *src == '\t')) {
    src++;
    len--;
  }
  if (len > GPS_FIELD_MAX_LEN - 1) len = GPS_FIELD_MAX_LEN - 1;
  memcpy(dst, src, len);
  dst[len] = '\0';
}

int csvToArray(const char* data, char separator, char arrayOut[][GPS_FIELD_MAX_LEN], int maxItems) {
  int arrayIndex = 0;
  const char* from = data;
  const char* sep = nullptr;

  while (arrayIndex < maxItems - 1 && (sep = strchr(from, separator)) != nullptr) {
    copyField(arrayOut[arrayIndex++], from, (size_t)(sep - from));
    from = sep + 1;
  }
  if (arrayIndex < maxItems) {
    copyField(arrayOut[arrayIndex++], from, strlen(from));
  }
  // clear unused slots so stale data from a previous parse can't leak through
  for (int i = arrayIndex; i < maxItems; i++) {
    arrayOut[i][0] = '\0';
  }
  return arrayIndex; 
}

size_t appendChecksum(char* sentence, size_t currentLen, size_t maxLen) {
    uint8_t checksum = 0;
    size_t startIdx = (sentence[0] == '$') ? 1 : 0;

    for (size_t i = startIdx; i < currentLen; i++) {
        checksum ^= static_cast<uint8_t>(sentence[i]);
    }

    if (currentLen + 3 < maxLen) {
        snprintf(sentence + currentLen, maxLen - currentLen, "*%02X", checksum);
        return currentLen + 3; // New exact length
    }
    return currentLen;
}

// copies sentence into out and appends the checksum; out should be at least NMEA_MAX_LEN + 4 bytes
size_t addChecksum(const char* sentence, char* out, size_t outSize) {
  size_t len = snprintf(out, outSize, "%s", sentence);
  if (len >= outSize) len = outSize - 1;
  return appendChecksum(out, len, outSize);
}

void addNmeaToArray() {
  if (nmeaIndex >= NMEA_ARRAY_LENGTH) return;

  if (strcmp(nmeaSentence, "$GPRMC,,V,,,,,,,,,,N,V") == 0) return;

  if (nmeaIndex != 0) {
    char lastNmeaArray[14][GPS_FIELD_MAX_LEN];
    csvToArray(nmeaArray[nmeaIndex-1], ',', lastNmeaArray, 14);

    char curNmeaArray[14][GPS_FIELD_MAX_LEN];
    csvToArray(nmeaSentence, ',', curNmeaArray, 14);

    double lastLat = atof(lastNmeaArray[3]);
    if (strcmp(lastNmeaArray[4], "S") == 0) lastLat = -lastLat;
    double lastLon = atof(lastNmeaArray[5]);
    if (strcmp(lastNmeaArray[6], "W") == 0) lastLon = -lastLon;
    double lastDegrees = atof(lastNmeaArray[8]);

    double curLat = atof(curNmeaArray[3]);
    if (strcmp(curNmeaArray[4], "S") == 0) curLat = -curLat;
    double curLon = atof(curNmeaArray[5]);
    if (strcmp(curNmeaArray[6], "W") == 0) curLon = -curLon;
    double curDegrees = atof(curNmeaArray[8]);

    if (distanceMeters(lastLat, lastLon, curLat, curLon) < THRESH_DIST) return;
    if (fabs(curDegrees - lastDegrees) < THRESH_BEARING) return;
  }

  memcpy(nmeaArray[nmeaIndex], nmeaSentence, NMEA_MAX_LEN);
  nmeaArrayLens[nmeaIndex++] = nmeaLen;
  Serial.print("Saved offline point. Current index: ");
  Serial.println(nmeaIndex);
}

bool CIPSEND(const char* payload, size_t payloadLen, const char* channel){
  while (Serial2.available()){
    Serial.write(Serial2.read()); 
  }   
  
  char sendCmd[48];
  snprintf(sendCmd, sizeof(sendCmd), "AT+CIPSEND=%s,%u", channel, (unsigned)payloadLen);
  unsigned long startAll = millis();
  int tries = 0;
  bool dataSent = false;

  while (tries < 3 && (millis() - startAll) < TO_SOCKET && !dataSent) {
    while (Serial2.available()) {
      Serial.write(Serial2.read());
    }
    Serial2.println(sendCmd);
    char curLine[SERIAL_LINE_MAX];
    size_t lineLen = 0;
    while ((millis() - startAll) < TO_SOCKET/3) {
      while (Serial2.available() > 0) {
        char c = Serial2.read();
        Serial.write(c);

        if (c == '>') {
          Serial2.write((const uint8_t*)payload, payloadLen);
          dataSent = true;
          lineLen = 0;
          break;
        }
        else if (c == '\n') {
          curLine[lineLen] = '\0';
          if (trimLine(curLine) > 0 && strstr(curLine, "+CIPERROR:") != nullptr) {
              break;
          }
          lineLen = 0;
        }
        else if (c != '\r') {
          if (lineLen < sizeof(curLine) - 1) curLine[lineLen++] = c;
        }
      }
      if (dataSent) break;
      yield();
    }

    if (!dataSent) {
      char closeCmd[32];
      snprintf(closeCmd, sizeof(closeCmd), "AT+CIPCLOSE=%s", channel);
      sendAT(closeCmd, TO_LOCAL); 
      tries++;
      delay(200);
    }
  }

  char ipClose[24];
  snprintf(ipClose, sizeof(ipClose), "+IPCLOSE: %s,1", channel);
  char curLine[SERIAL_LINE_MAX];
  size_t lineLen = 0;
  bool remoteClosed = false;
  unsigned long waitAckStart = millis();
  char serverResponse[SERIAL_LINE_MAX];
  size_t respLen = 0;
  serverResponse[0] = '\0';

  while ((millis() - waitAckStart) < 5000) { 
    while (Serial2.available() > 0) {
      char c = Serial2.read();
      Serial.write(c);
      if (c == '\n') {
        curLine[lineLen] = '\0';
        size_t n = trimLine(curLine);
        if (n > 0) {
          if (respLen + n + 2 <= sizeof(serverResponse)) {
            memcpy(serverResponse + respLen, curLine, n);
            respLen += n;
            serverResponse[respLen++] = '\n';
            serverResponse[respLen] = '\0';
          }
          if (strstr(curLine, ipClose) != nullptr) {
            remoteClosed = true;
            break;
          }
        }
        lineLen = 0;
      } else if (c != '\r') {
        if (lineLen < sizeof(curLine) - 1) curLine[lineLen++] = c;
      }
    }
    if (remoteClosed) break;
    yield();
  }
  
  if (strcmp(channel, locChannel) == 0 && strstr(serverResponse, "000,") != nullptr && strstr(serverResponse, "999,Error en el formato de coordenadas") != nullptr) {
    return false; 
  }

  return dataSent;
}

void sendNmeaSentence(){
  startSocket();
  
  if (networkDown) {
    Serial.println("[SEND] Network is down. Redirecting payload to backup array.");
    addNmeaToArray();
    return;
  }

  char sentenceWithChecksum[NMEA_MAX_LEN + 4];
  addChecksum(nmeaSentence, sentenceWithChecksum, sizeof(sentenceWithChecksum));

  char payload[PAYLOAD_MAX_LEN];
  size_t payloadLen = snprintf(payload, sizeof(payload), ">IU=%s,+QGPSGNMEA: %s<\r\n", DEVICE_ID, sentenceWithChecksum);
  if (payloadLen >= sizeof(payload)) payloadLen = sizeof(payload) - 1;
  
  if (!CIPSEND(payload, payloadLen, locChannel)) {
    Serial.println("[SEND] CIPSEND failed! Flagging network as down.");
    networkDown = true;
    addNmeaToArray();
    addError(ERR_SOCKET_MSG_FAILURE);
  }
  else {
    Serial.println("[SEND] Current packet sent successfully!");
    if (nmeaIndex > 0) {
      startSocket();
      sendOldNmeaToSocket();
    }
  }
}

void sendOldNmeaToSocket(){
  int itemsToSend = (nmeaIndex < PACKAGE_SIZE) ? nmeaIndex : PACKAGE_SIZE;
  if (itemsToSend == 0) return; 

  static char payload[PACKAGE_SIZE * (NMEA_MAX_LEN + 8) + 40];
  size_t len = snprintf(payload, sizeof(payload), ">IH=%s,[", DEVICE_ID);
  size_t headerLen = len;

  char sentenceWithChecksum[NMEA_MAX_LEN + 4];
  for (int i = 0; i < itemsToSend; i++) {
    if (nmeaArray[i][0] != '\0') {
      addChecksum(nmeaArray[i], sentenceWithChecksum, sizeof(sentenceWithChecksum));
      len += snprintf(payload + len, sizeof(payload) - len, "{%s},", sentenceWithChecksum);
    }
  }

  if (len > headerLen && payload[len - 1] == ',') {
    len--;
  }
  len += snprintf(payload + len, sizeof(payload) - len, "]<\r\n");

  if (CIPSEND(payload, len, locChannel)) {    
    for (int i = 0; i < itemsToSend; i++) {
      nmeaArray[i][0] = '\0'; 
    }

    int writeIndex = 0;
    for (int i = 0; i < nmeaIndex; i++) {
      if (nmeaArray[i][0] != '\0') {
        if (writeIndex != i) {
          memcpy(nmeaArray[writeIndex], nmeaArray[i], NMEA_MAX_LEN);
          nmeaArrayLens[writeIndex] = nmeaArrayLens[i];
          nmeaArray[i][0] = '\0'; 
        }
        writeIndex++;
      }
    }    
    nmeaIndex = writeIndex;
  }
}

// INA219 I2C Helper functions
void INA219_writeRegister(uint8_t reg, uint16_t value) {
  Wire.beginTransmission(INA219_ADDR);
  Wire.write(reg);
  Wire.write((value >> 8) & 0xFF); // High byte
  Wire.write(value & 0xFF);        // Low byte
  Wire.endTransmission();
}

uint16_t INA219_readRegister(uint8_t reg) {
  Wire.beginTransmission(INA219_ADDR);
  Wire.write(reg);
  Wire.endTransmission();
  
  Wire.requestFrom(INA219_ADDR, (uint8_t)2);
  if (Wire.available() >= 2) {
    uint16_t value = Wire.read() << 8;
    value |= Wire.read();
    return value;
  }
  return 0;
}

void setupINA219() {
  uint16_t config = 0x0EEF; 
  
  INA219_writeRegister(_REG_CALIBRATION, INA219_CAL_VALUE);
  INA219_writeRegister(_REG_CONFIG, config);
  Serial.println("INA219 Initialized.");
}

float INA219_getBusVoltage_V() {
  INA219_writeRegister(_REG_CALIBRATION, INA219_CAL_VALUE);
  uint16_t value = INA219_readRegister(_REG_BUSVOLTAGE);
  return (int16_t)(value >> 3) * 0.004;
}

float INA219_getCurrent_mA() {
  int16_t value = (int16_t)INA219_readRegister(_REG_CURRENT);
  return value * INA219_CURRENT_LSB;
}

bool isActive(){
  float bus_voltage = INA219_getBusVoltage_V();
  float p = (bus_voltage - 3.0) / 1.2 * 100.0;
  if (p > 100.0) p = 100.0;
  if (p < 0.0) p = 0.0;
  return INA219_getCurrent_mA() < -15.0 || p >= 99; 
}