#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <MQTTClient.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include "esp_wifi.h"
#include <WebServer.h>
#include <EEPROM.h>
#include <PZEM004Tv30.h>
#include <Wire.h>
#include "PCF8575.h"
#include "reset.h"
#include <HTTPClient.h>

PCF8575 pcf(0x20), pcf1(0x22), pcf2(0x24);

resetPzem resetSensor(33, 10);
int callcount = 0;
#define TX_DATA 25
#define RX_DATA 26

#define TX_PZEM 17
#define RX_PZEM 16

PZEM004Tv30 phasePzem[] = {
  PZEM004Tv30(Serial2, RX_PZEM, TX_PZEM, 0x02),
  PZEM004Tv30(Serial2, RX_PZEM, TX_PZEM, 0x01),
  PZEM004Tv30(Serial2, RX_PZEM, TX_PZEM, 0x03),
  PZEM004Tv30(Serial2, RX_PZEM, TX_PZEM, 0x04)
};

PZEM004Tv30 loadPzem[] = {
  PZEM004Tv30(Serial2, RX_PZEM, TX_PZEM, 0x05),
  PZEM004Tv30(Serial2, RX_PZEM, TX_PZEM, 0x06),
  PZEM004Tv30(Serial2, RX_PZEM, TX_PZEM, 0x07),
  PZEM004Tv30(Serial2, RX_PZEM, TX_PZEM, 0x08),
  PZEM004Tv30(Serial2, RX_PZEM, TX_PZEM, 0x09),
  PZEM004Tv30(Serial2, RX_PZEM, TX_PZEM, 0x10),
  PZEM004Tv30(Serial2, RX_PZEM, TX_PZEM, 0x11),
  PZEM004Tv30(Serial2, RX_PZEM, TX_PZEM, 0x12),
  PZEM004Tv30(Serial2, RX_PZEM, TX_PZEM, 0x13),
  PZEM004Tv30(Serial2, RX_PZEM, TX_PZEM, 0x14),
  PZEM004Tv30(Serial2, RX_PZEM, TX_PZEM, 0x15),
  PZEM004Tv30(Serial2, RX_PZEM, TX_PZEM, 0x16)
};


float phaseAmps[4] = {0,0,0,0};
float loadAmps[12];
float lastPhaseAmps[4] = {0,0,0,0};
float lastLoadAmps[12];
float calcPhaseAmps[4] = {0,0,0,0};

unsigned long cekBalancing = 0;
unsigned long timersent,timersent1 = 0;

int a = 0;
int b = 0;
int tes = 1;
String WIFI_SSID = "";
String WIFI_PASSWORD = "";

bool wifiConnected = false;
bool apRunning = false;
bool provisioningMode = false;  
unsigned long lastReconnectAttempt = 0;
unsigned long wifiStartTime = 0;
bool connecting = false;
bool wifiledstate = false;
unsigned long timerledWifi = 0;

float lastValDev = 0;
unsigned long lastSent = 0;

const float LOAD_CURRENT_THRESHOLD = 0.05f;

unsigned long connectStartTime = 0;
const unsigned long connectTimeout = 15000; // 15 detik

struct phaseNow {
   char phase;
};

phaseNow currentState[12];

  bool initcutoff = true;
  struct load {
    int maxAmps = 0;
    bool cutoff = false;
    bool notif = false;
  };

  load loadParam[12];

  unsigned long notiftimer[12] = {0};
  const unsigned long cooldown = 20000; 

const char MQTT_BROKER_ADRRESS[] = "mqtt.vixmo.ai";
const int MQTT_PORT = 1885;
const char MQTT_CLIENT_ID[] = "esp32-hivemq-001";
const char MQTT_USERNAME[] = "vixmo";
const char MQTT_PASSWORD[] = "vixmo123098*";

const char SUBSCRIBE_PHASE[] = "dev/ai/vixmo/maa/SPDS/HWID0006/loadData";
const char PUBLISH_PHASE[]   = "dev/ai/vixmo/mcu/SPDS/HWID0006/loadData";
const char SUBSCRIBE_MODE[] = "dev/ai/vixmo/maa/SPDS/HWID0006/mode";
const char PUBLISH_MODE[] = "dev/ai/vixmo/mcu/SPDS/HWID0006/mode";
const char SUBSCRIBE_STATUS[] = "dev/ai/vixmo/maa/SPDS/HWID0006/status"; 
const char PUBLISH_STATUS[]   = "dev/ai/vixmo/mcu/SPDS/HWID0006/status";
const char PUBLISH_ARUS[]   = "dev/ai/vixmo/mcu/SPDS/HWID0006/currentData";
const char PUBLISH_BALANCEABLE[]   = "dev/ai/vixmo/mcu/SPDS/HWID0006/isBalance";
const char SUBSCRIBE_CONFIG[] = "dev/ai/vixmo/maa/SPDS/HWID0006/config"; 

WiFiClient mqttClient;
WiFiClientSecure httpClient;
MQTTClient mqtt(256);
WebServer server(80);
Preferences prefs;

const char* supabaseUrl = "https://rcvbwyvnnuurudizkuec.supabase.co/rest/v1/";
const char* supabaseFunc = "https://rcvbwyvnnuurudizkuec.supabase.co/functions/v1/";
const char* supabaseKey = "eyJhbGciOiJIUzI1NiIsInR5cCI6IkpXVCJ9.eyJpc3MiOiJzdXBhYmFzZSIsInJlZiI6InJjdmJ3eXZubnV1cnVkaXprdWVjIiwicm9sZSI6ImFub24iLCJpYXQiOjE3NTgxOTgzNDksImV4cCI6MjA3Mzc3NDM0OX0.YCXPxFi7IQvWKN16soE0-YA_mziN9uN2B1wYkOfuhrc";

uint8_t data[6];
// data[0] header
// data[1] flag counter
// data[2] relayraw
// data[3] relaystate
// data[4] state
// data[5] footer

int last_relay = -1;
int mode = 1;
int flagbuttonmode = -1;
int flag_counter = 0;

// indikator % mode
const int Wifiled = 18;
const int modeLed1 = 19;
const int modeLed2 = 5;
// const int modeButton = 32;

//MULTIPLEX 
#define MANUAL 1
#define AUTO 0
#define USED_CHANNEL 12

const int S0 = 14;
const int S1 = 12;
const int S2 = 13;
const int S3 = 15;
const int COM = 34;

int buttonLast[USED_CHANNEL];

const int ADC_RANGES[4][2] = {
  {3000, 4000},  
  {2450, 2850},  
  {1900, 2350},  
  {1400, 1850}   
};

void publishAllCurrent()
{
  StaticJsonDocument<512> doc;
  JsonArray phaseArr = doc.createNestedArray("phase");
  const char phaseNames[] = {'R', 'S', 'T', 'U'};

  for (int i = 0; i < 4; i++)
  {
    JsonObject obj = phaseArr.createNestedObject();
    obj["phase"] = String(phaseNames[i]);
    obj["arus"] = phaseAmps[i];
  }

  JsonArray loadArr = doc.createNestedArray("loads");

  for (int i = 0; i < 12; i++)
  {
    JsonObject obj = loadArr.createNestedObject();
    obj["load"] = i + 1;
    obj["arus"] = loadAmps[i];
  }

  char buffer[512];
  serializeJson(doc, buffer);

  mqtt.publish(PUBLISH_ARUS, buffer);
}


int selectLoadToMove(int heavy,int light){
  float total=phaseAmps[0]+phaseAmps[1]+phaseAmps[2];
  float avg=total/3.0f;
  int best=-1;
  float bestScore=1e9;

  for(int i=0;i<12;i++){
    if(currentState[i].phase!=chToPhase(heavy)) continue;
    float hNew=phaseAmps[heavy]-loadAmps[i];
    float lNew=phaseAmps[light]+loadAmps[i];
    float score=fabs(hNew-avg)+fabs(lNew-avg);
    if(score<bestScore){
      bestScore=score;
      best=i;
    }
  }
  return best;
}

float simulateStdDevAfterMove(int loadIdx,int to){
  char old=currentState[loadIdx].phase;
  currentState[loadIdx].phase=chToPhase(to);
  recalcPhaseAmps();
  float dev=stdrDeviasi();
  currentState[loadIdx].phase=old;
  recalcPhaseAmps();
  return dev;
}

int phaseIndex(char p){
  if(p=='R') return 0;
  if(p=='S') return 1;
  if(p=='T') return 2;
  if(p=='U') return 3;
  return -1;
}

char chToPhase(int ch)
{
  switch (ch)
  {
    case 0: return 'R';
    case 1: return 'S';
    case 2: return 'T';
    case 3: return 'U';
    default: return '-'; 
  }
}


float stdrDeviasi(){
  float mean=(calcPhaseAmps[0]+calcPhaseAmps[1]+calcPhaseAmps[2])/3.0f;
  float v=
    sq(calcPhaseAmps[0]-mean)+
    sq(calcPhaseAmps[1]-mean)+
    sq(calcPhaseAmps[2]-mean);
  return sqrt(v/3.0f);
}

float unbalancePct(){
  float maxv = max(phaseAmps[0], max(phaseAmps[1], phaseAmps[2]));
  float minv = min(phaseAmps[0], min(phaseAmps[1], phaseAmps[2]));
  float avg  = (phaseAmps[0]+phaseAmps[1]+phaseAmps[2]) / 3.0f;
  if (avg < 0.0001f) return 0.0f;
  return (maxv - minv) / avg * 100.0f;
}

float devLimit(){
  float mean=(calcPhaseAmps[0]+calcPhaseAmps[1]+calcPhaseAmps[2])/3.0f;
  return mean*0.05;
}

int getHeavyPhase(){
  if(phaseAmps[0]>=phaseAmps[1] && phaseAmps[0]>=phaseAmps[2]) return 0;
  if(phaseAmps[1]>=phaseAmps[0] && phaseAmps[1]>=phaseAmps[2]) return 1;
  return 2;
}

int getLightPhase(){
  if(phaseAmps[0]<=phaseAmps[1] && phaseAmps[0]<=phaseAmps[2]) return 0;
  if(phaseAmps[1]<=phaseAmps[0] && phaseAmps[1]<=phaseAmps[2]) return 1;
  return 2;
}


void recalcPhaseAmps(){
  calcPhaseAmps[0]=calcPhaseAmps[1]=calcPhaseAmps[2]=calcPhaseAmps[3]=0;
  for(int i=0;i<12;i++){
    int p=phaseIndex(currentState[i].phase);––
    if(p!=-1) calcPhaseAmps[p]+=loadAmps[i];
  }
}

void checkBalancing() {
    Serial.println("CEK BALANCE");

    recalcPhaseAmps();
    float currentDev = stdrDeviasi();

    int bestLoad = -1;
    int bestTo = -1;
    float bestDev = currentDev;

    for (int i = 0; i < 12; i++) {
        if (loadAmps[i] <= 0) continue;

        int fromPhase = phaseIndex(currentState[i].phase);
        if (fromPhase == -1 || fromPhase == 3) continue;

        for (int to = 0; to < 3; to++) {
            if (to == fromPhase) continue;

            float newDev = simulateStdDevAfterMove(i, to);

            if (newDev < bestDev) {
                bestDev = newDev;
                bestLoad = i;
                bestTo = to;
            }
        }
    }

    if (bestLoad != -1) {
        Serial.println("UNBALANCED");
        Serial.printf("Potential move : Load %d (%c -> %c) | Dev: %.2f -> %.2f\n",
                      bestLoad,
                      currentState[bestLoad].phase,
                      chToPhase(bestTo),
                      currentDev,
                      bestDev);

          // sentnotif(1, 0, 1);
          publishbalancing(true);
    
      
    } else {
      Serial.println("BALANCED");
          // sentnotif(1, 0, 0);
          publishbalancing(false);

    }
}

void autoBalance() {
  Serial.println("MASUK BALANCE");
    recalcPhaseAmps();
    float lastDev = stdrDeviasi();

    while (true) {


        if (lastDev <= devLimit()) {
            Serial.println("BALANCE OK");
            mode = 1;
            publishMode(MANUAL);
            delay(1000);
            break;
        }
        int bestLoad = -1;
        int bestTo = -1;
        float bestDev = lastDev;

        for (int i = 0; i < 12; i++) {
            int fromPhase = phaseIndex(currentState[i].phase);
            if (fromPhase == -1 || fromPhase == 3) continue;
            for (int to = 0; to < 3; to++) {
                if (to == fromPhase) continue; 
                float dev = simulateStdDevAfterMove(i, to);
                if (dev < bestDev) {
                    bestDev = dev;
                    bestLoad = i;
                    bestTo = to;
                }
            }
        }

        if (bestLoad == -1) {
            Serial.println("STOP: tidak bisa lebih seimbang");
            mode = 1;
            publishMode(MANUAL);
            delay(1000);
            break;
        }

        Serial.printf("MOVE LOAD %d : %c -> %c\n",
                      bestLoad,
                      currentState[bestLoad].phase,
                      chToPhase(bestTo));

        enRelay(bestLoad + 1, chToPhase(bestTo));
        lastDev = bestDev;
        recalcPhaseAmps();
    }
}

float getValidCurrent(PZEM004Tv30 &pzem, float &lastValue)
{
  float val = pzem.current();

  if (isnan(val)) {
    return lastValue;   
  } 
  else {
    lastValue = val;    
    return val;
  }
}


void getCurrentdata()
{
  for (int i = 0; i < 4; i++) {
    phaseAmps[i] = getValidCurrent(phasePzem[i], lastPhaseAmps[i]);
    // phaseAmps[0] = 2;
    // phaseAmps[1] = 3;
    // phaseAmps[2] = 1.3;
  }


  for (int i = 0; i < 12; i++) {
    float current = getValidCurrent(loadPzem[i], lastLoadAmps[i]);
    if (current < LOAD_CURRENT_THRESHOLD) {
      current = 0.0f;
      lastLoadAmps[i] = 0.0f;
    }
    loadAmps[i] = current;
  }

  resetSensor.check(loadAmps[0]);
  resetSensor.check(loadAmps[1]);
  resetSensor.check(loadAmps[2]);
  resetSensor.check(loadAmps[3]);
  resetSensor.check(loadAmps[4]);
  resetSensor.check(loadAmps[5]);
  resetSensor.check(loadAmps[6]);
  resetSensor.check(loadAmps[7]);
  resetSensor.check(loadAmps[8]);
  resetSensor.check(loadAmps[9]);
  resetSensor.check(loadAmps[10]);
  resetSensor.check(loadAmps[11]);
  resetSensor.check(phaseAmps[0]);
  resetSensor.check(phaseAmps[1]);
  resetSensor.check(phaseAmps[2]);
  resetSensor.check(phaseAmps[3]);

  resetSensor.resetHardware();
}



void messageHandler(String &topic, String &payload) {

  payload.trim();

  StaticJsonDocument<200> doc;
  DeserializationError error = deserializeJson(doc, payload);

  

  if (topic == SUBSCRIBE_STATUS) {
      // mqtt.publish(PUBLISH_STATUS, "CONNECTED");

      int status = doc["status"];
      Serial.print("status : ");
      Serial.println(status);
   
      if(status == 1)
      {
        publishStatus(1);
        publishMode(mode);
        for (int i = 0; i < 12; i++) {
          publishRelayState(i + 1, currentState[i].phase);
          delay(500);
        }
      }else{
        //  mqtt.publish(PUBLISH_STATUS, "DISCONNECT");
         delay(500);
      }
      return;
  }

  if(topic == SUBSCRIBE_PHASE)
  {
    int load = doc["load"];
    String phaseStr = doc["phase"];
    char phase = phaseStr.charAt(0);
    Serial.print("Load : ");
    Serial.print(load);
    Serial.print("  Phase : ");
    Serial.println(phase);
    enRelay(load, phase);

    return;
  }

  if(topic == SUBSCRIBE_MODE)
  {
    mode = doc["MODE"];
    Serial.print("MODE : ");
    Serial.println(mode);
    return;
  }

  if(topic == SUBSCRIBE_CONFIG)
  {
    for(int i = 0; i < 12; i++)
    {
      loadParam[i].cutoff = false;
      loadParam[i].notif = false;
      loadParam[i].maxAmps = 0;
      // Serial.println("masuk");

    }
    initcutoff = true;
    configinit();

    return;
  }

}

int adcToButton(int adc) {
  if (adc < 500) return -1;
  
  for (int i = 0; i < 4; i++) {
    if (adc >= ADC_RANGES[i][0] && adc <= ADC_RANGES[i][1]) {
      return i;
    }
  }
  
  return -1;
}

int readButtonFromChannel(uint8_t ch) {
  digitalWrite(S0, ch & 1);
  digitalWrite(S1, (ch >> 1) & 1);
  digitalWrite(S2, (ch >> 2) & 1);
  digitalWrite(S3, (ch >> 3) & 1);

  delayMicroseconds(10);
  int adc = analogRead(COM);
    // Serial.print(" adc : ");
    // Serial.println(adc);
  
  return adcToButton(adc);
}


void publishMode(int status)
{
    StaticJsonDocument<100> doc;
    doc["MODE"] = status;
    char buffer[128];
    serializeJson(doc, buffer);
    mqtt.publish(PUBLISH_MODE, buffer);
}

void publishStatus(int status)
{
    StaticJsonDocument<100> doc;
    doc["status"] = status;
    char buffer[128];
    serializeJson(doc, buffer);
    mqtt.publish(PUBLISH_STATUS, buffer);
}

void publishbalancing(bool status)
{
    StaticJsonDocument<100> doc;
    doc["isBalanceable"] = status;
    char buffer[128];
    serializeJson(doc, buffer);
    mqtt.publish(PUBLISH_BALANCEABLE, buffer);
}


void publishRelayState(int load, char phase) {
  StaticJsonDocument<100> doc;
  doc["load"] = load;
  doc["phase"] = String(phase);

  char buffer[128];
  serializeJson(doc, buffer);

  mqtt.publish(PUBLISH_PHASE, buffer);
}

void publishImbalance(int load, char phase) {
  StaticJsonDocument<100> doc;
  doc["load"] = load;
  doc["phase"] = String(phase);

  char buffer[128];
  serializeJson(doc, buffer);

  mqtt.publish(PUBLISH_PHASE, buffer);
}


void startSoftAP()
{
  if (apRunning) return;
  Serial.println("Starting SoftAP...");
  WiFi.softAP("VIXMO-SPDS-HWID0006");
  apRunning = true;
}

void reconnectWiFi()
{
  static unsigned long lastTry = 0;
  if (millis() - lastTry < 5000) return;
  lastTry = millis();

  if (WiFi.status() == WL_CONNECTED) return;

  Serial.println("Trying reconnect WiFi...");
  esp_wifi_disconnect();
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}

void chekConnect()
{
  prefs.begin("wifi", true);
  WIFI_SSID = prefs.getString("ssid", "");
  WIFI_PASSWORD = prefs.getString("pass", "");
  prefs.end();

  if (WIFI_SSID == "")
  {
    Serial.println("No SSID stored → Provisioning Mode");
    provisioningMode = true;
    startSoftAP();
    return;
  }

  provisioningMode = false;
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}

void saveCredential(String ssid, String pass)
{
  prefs.begin("wifi", false);
  prefs.putString("ssid", ssid);
  prefs.putString("pass", pass);
  prefs.end();
}

void connectToMQTT() {
  static unsigned long lastTry = 0;

  if (millis() - lastTry < 5000) return;
  lastTry = millis();

  if (mqtt.connected()) return;

  Serial.println("Try MQTT connect...");

  if (mqtt.connect(MQTT_CLIENT_ID, MQTT_USERNAME, MQTT_PASSWORD)) {
    mqtt.subscribe(SUBSCRIBE_MODE);
    mqtt.subscribe(SUBSCRIBE_PHASE);
    mqtt.subscribe(SUBSCRIBE_STATUS);
    mqtt.subscribe(SUBSCRIBE_CONFIG);
    // mqtt.publish(PUBLISH_STATUS, "CONNECTED");
    publishStatus(1);
    Serial.println("MQTT Connected");
  }
  else {
    Serial.print("MQTT err=");
    Serial.println(mqtt.lastError());
  }
}


void setupServer()
{
  server.on("/provision", HTTP_POST, []()
  {
    if (!server.hasArg("ssid") || !server.hasArg("password"))
    {
      server.send(400, "application/json", "{\"error\":\"Missing Data\"}");
      return;
    }

    String ssid = server.arg("ssid");
    String pass = server.arg("password");

    saveCredential(ssid, pass);

    WIFI_SSID = ssid;
    WIFI_PASSWORD = pass;

    provisioningMode = true;
    connecting = true;
    connectStartTime = millis();

    Serial.println("Start WiFi connect...");
    WiFi.begin(WIFI_SSID.c_str(), WIFI_PASSWORD.c_str());

    server.send(200, "application/json", "{\"status\":\"connecting\"}");
  });

  server.on("/status", HTTP_GET, []()
  {
    String state;

    wl_status_t wifiStat = WiFi.status();

    if (wifiStat == WL_CONNECTED)
    {
      state = "connected";
      connecting = false;
    }
    else if (connecting)
    {
      if (millis() - connectStartTime < connectTimeout)
      {
        state = "connecting";
      }
      else
      {
        state = "not_connected";
        connecting = false;
        Serial.println("WiFi connect timeout");
      }
    }
    else
    {
      state = "not_connected";
    }

    String json = "{\"state\":\"" + state + "\"}";
    Serial.println("STATUS: " + json);

    server.send(200, "application/json", json);
  });

  server.on("/confirm", HTTP_POST, []()
  {
    if (!server.hasArg("confirm"))
    {
      server.send(400, "application/json", "{\"error\":\"Missing confirm\"}");
      return;
    }

    if (WiFi.status() != WL_CONNECTED)
    {
      server.send(400, "application/json", "{\"error\":\"WiFi not connected\"}");
      return;
    }
    server.send(200, "application/json", "{\"status\":\"confirmed\"}");
    delay(500);
     b = 1;
  });

  server.begin();
}



void enRelay(int load, char phase) {

  int relay = (load - 1) * 4;
  char currentPhase = currentState[load - 1].phase;
  
  if (phase == 'N') {

    for (int i = relay; i < relay + 4; i++) {
      writeLoad(i, HIGH);
    }

    currentState[load - 1].phase = 'N';
    publishRelayState(load, 'N');
    last_relay = -1;

    return;
  }

  if (currentPhase == phase) {

    int currentRelay = relay;

    switch (currentPhase) {
      case 'R': currentRelay += 0; break;
      case 'S': currentRelay += 1; break;
      case 'T': currentRelay += 2; break;
      case 'U': currentRelay += 3; break;
    }

    writeLoad(currentRelay, HIGH);

    currentState[load - 1].phase = 'N';
    publishRelayState(load, 'N');

    last_relay = -1;

    return;
  }
  int newRelay = relay;

  switch (phase) {
    case 'R': newRelay += 0; break;
    case 'S': newRelay += 1; break;
    case 'T': newRelay += 2; break;
    case 'U': newRelay += 3; break;
  }

  int oldRelay = -1;

  switch (currentPhase) {
    case 'R': oldRelay = relay + 0; break;
    case 'S': oldRelay = relay + 1; break;
    case 'T': oldRelay = relay + 2; break;
    case 'U': oldRelay = relay + 3; break;
  }
  writeLoad(newRelay, LOW);

  delay(100);
  if (oldRelay != -1) {
    writeLoad(oldRelay, HIGH);
  }

  currentState[load - 1].phase = phase;

  publishRelayState(load, phase);

  Serial.print("Old Relay: ");
  Serial.println(oldRelay);

  Serial.print("New Relay: ");
  Serial.println(newRelay);

  last_relay = newRelay;
}

void writeLoad(int channel, int state)
{
  Serial.print("channel raw: ");
   Serial.print(channel);
  if(channel < 16)
  {
    
    pcf.digitalWrite(channel, state); 
  }
  else if(channel < 32)
  {
    channel -= 16;

    pcf1.digitalWrite(channel, state); 
  }
  else if(channel < 48)
  {
    channel -= 32;
    pcf2.digitalWrite(channel, state); 
  }
  //  else {
  //   channel -= 16;
  //   pcf1.digitalWrite(channel, state); 5
  // }
     Serial.print(" |  channel -: ");
   Serial.println(channel);
}



void modeHandler()
{
    static unsigned long pressStart = 0;
    static bool isPressing = false;

    int button = readButtonFromChannel(12);

    // Serial.print("button: ");
    // Serial.println(button);

    if (button == 2) {
    isPressing = false;
    pressStart = 0;
    if (mode != 1) {
        mode = 1;   // MANUAL
        publishMode(1);
        }
    }
    else if (button == 1) {
        isPressing = false;
        pressStart = 0;
        if (mode != 0) {
            mode = 0;   // AUTO
            publishMode(0);
        }
    }
    else if (button == 0) {
        if (WiFi.status() != WL_CONNECTED) {
            isPressing = false;
            pressStart = 0;
            return;
        }

        if (!isPressing) {
            pressStart = millis();
            isPressing = true;
        }

        if (millis() - pressStart >= 2000) {
            Serial.println("RESET REQUESTED (hold 2s)");

            bool deleted = resetHW();
            if (deleted) {
                Serial.println("RESET TRIGGERED");
            } else {
                Serial.println("RESET ABORTED: database delete not successful");
            }

            isPressing = false;
            pressStart = 0;
        }
    }
    else {
        isPressing = false;
        pressStart = 0;
    }
}

void modeTask(void * pvParameters)
{
  while (1)
  {
    modeHandler();
    vTaskDelay(pdMS_TO_TICKS(50));
  }
}

void mqttTask(void * pvParameters)
{
  while (1)
  {
    if (WiFi.status() == WL_CONNECTED)
    {
      if (!mqtt.connected())
      {
        connectToMQTT();
        digitalWrite(Wifiled, HIGH);
      }
      else
      {
        digitalWrite(Wifiled, LOW);
      }
    }
    vTaskDelay(pdMS_TO_TICKS(50));
  }
}

void sentnotif(int mode, int imbalance, bool isBlanacable)
{
    HTTPClient http;
    String url = String(supabaseUrl) + "notif?HWID=eq.HWID0006";

    if (!http.begin(httpClient, url)) {
    Serial.println("HTTP begin failed.");
    return;
  }
  http.addHeader("apikey", supabaseKey);
  http.addHeader("Authorization", String("Bearer ") + supabaseKey);
  http.addHeader("Content-Type", "application/json");
  http.addHeader("Content-Profile", "KP");
  http.addHeader("Prefer", "return=representation");

  StaticJsonDocument<128> bodyDoc;
  if (mode == 0)
    bodyDoc["imbalance"] = imbalance;
  else 
    bodyDoc["isBalanceable"] = isBlanacable;

  String jsonBody;
  serializeJson(bodyDoc, jsonBody);
  http.PATCH(jsonBody);
  http.end();
}

void autocutoffoverload()
{
  for (int i = 0; i < 12; i++)
  {
    if (!loadParam[i].cutoff)
      continue;

    float current = loadAmps[i];
    float maxA = loadParam[i].maxAmps;

    if (maxA <= 0)
      continue;

    if (current > maxA)
    {
      Serial.print("AUTO CUTOFF LOAD ");
      Serial.println(i + 1);

      enRelay(i + 1, 'N');
    }
  }
}

void notifoverload()
{
  for (int i = 0; i < 12; i++)
  {
    if (!loadParam[i].notif)
      continue;

    float current = loadAmps[i];
    float maxA = loadParam[i].maxAmps;

    if (maxA <= 0)
      continue;

    if (current > maxA)
    {
      unsigned long now = millis();
      if(now - notiftimer[i] > cooldown) {
      Serial.print("notif ");
      Serial.println(i + 1);
      notifindex(i+1);
      notiftimer[i] = now;
    }
    }
  }
}

void notifindex(int idx) {
  HTTPClient http;
String url = String(supabaseFunc) + "notif-overload";

http.begin(httpClient, url);

http.addHeader("Content-Type", "application/json");
http.addHeader("apikey", supabaseKey);
http.addHeader("Authorization", String("Bearer ") + supabaseKey);

StaticJsonDocument<128> doc;

doc["HWID"] = "HWID0006";
doc["loadIndex"] = idx;

String body;
serializeJson(doc, body);

int httpCode = http.POST(body);

Serial.println(httpCode);
Serial.println(http.getString());

http.end();
}

void configinit()
{
  if(!initcutoff) return;
  HTTPClient http;
  String url = String(supabaseUrl) + "loadAssets?select=loadIndex,maxAmps,cutoff,notif&HWID=eq.HWID0006&or=(cutoff.eq.true,notif.eq.true)";
  if (!http.begin(httpClient, url)) {
    Serial.println("HTTP begin failed.");
    return;
  }

  http.addHeader("apikey", supabaseKey);
  http.addHeader("Authorization", String("Bearer ") + supabaseKey);
  http.addHeader("Content-Type", "application/json");
  http.addHeader("Accept-Profile", "KP");
  http.addHeader("Content-Profile", "KP");
  http.addHeader("Prefer", "return=representation");


  int httpCode = http.GET();

  Serial.print("HTTP CODE: ");
  Serial.println(httpCode);

  if (httpCode > 0) {

    String payload = http.getString();

    Serial.println(payload);

    JsonDocument doc;

    DeserializationError error = deserializeJson(doc, payload);

    if (error) {
      Serial.println("JSON parse failed");
      http.end();
      return;
    }

    JsonArray arr = doc.as<JsonArray>();

    for (JsonObject obj : arr) {

      int idx = obj["loadIndex"];
      float maxA = obj["maxAmps"];
      bool cutoff = obj["cutoff"];
      bool notif = obj["notif"];

      loadParam[idx - 1].maxAmps = maxA;
      loadParam[idx - 1].cutoff = cutoff;
      loadParam[idx - 1].notif = notif;

      Serial.print("LOAD ");
      Serial.print(idx - 1);

      Serial.print(" MAX ");
      Serial.println(maxA);
    }
  }

  http.end();
  initcutoff = false;
}

bool resetHW()
{
    // if (WiFi.status() != WL_CONNECTED) {
    //     Serial.println("RESET CANCELLED: WiFi not connected");
    //     return false;
    // }

    // HTTPClient http;
    // String url = String(supabaseUrl) + "DeviceHW?HWID=eq.HWID0006";

    // if (!http.begin(httpClient, url)) {
    //     Serial.println("HTTP begin failed.");
    //     return false;
    // }

    // http.setTimeout(8000);
    // http.addHeader("apikey", supabaseKey);
    // http.addHeader("Authorization", String("Bearer ") + supabaseKey);
    // http.addHeader("Content-Type", "application/json");
    // http.addHeader("Content-Profile", "KP");
    // http.addHeader("Prefer", "return=representation");

    // int httpCode = http.sendRequest("DELETE");
    // String resp = http.getString();
    // http.end();

    // if (httpCode == 200 || httpCode == 204) {
   
    //     Serial.printf("DB delete success. HTTP: %d\n", httpCode);

        prefs.begin("wifi", false);
        prefs.clear();
        prefs.end();

        WiFi.disconnect(false, true);
        chekConnect();
        delay(100);
        return true;
    // }

    // Serial.printf("DB delete failed. HTTP: %d | resp: %s\n", httpCode, resp.c_str());
    // return false;
}

void sentImbalance()
{


  unsigned long now = millis();

  float dev = stdrDeviasi();
  bool isImbalance = (dev > 3.0);



  Serial.print("Dev: ");
  Serial.println(dev, 3);

  Serial.print("LastDev: ");
  Serial.println(lastValDev, 3);

  Serial.print("Selisih: ");
  Serial.println(fabs(dev - lastValDev), 3);

  if (!isImbalance) {
    Serial.println("Tidak emergency.");
  
    return;
  }
  if (fabs(dev - lastValDev) < 0.1) {
    Serial.println("Nilai hampir sama, tidak kirim notif.");
    return;
  }

  unsigned long elapsed = now - lastSent;

  if (elapsed < 300000) {
    float remaining = (300000 - elapsed) / 1000.0f;
    Serial.print("Cooldown aktif, sisa ");
    Serial.print(remaining, 1);
    Serial.println(" detik.");
    return;
  }
  sentnotif(0, dev, false);
  lastSent = now;
  lastValDev = dev;
  // callCount++;  

}

void buttonHandler(void * pvParameters)
{
  int lastMode = -1;

  while (1)
  {
    if (mode != lastMode)
    {
      if (mode == MANUAL)
      {
        digitalWrite(modeLed1, LOW);
        digitalWrite(modeLed2, HIGH);
        flagbuttonmode = 0;
      }
      else if (mode == AUTO)
      {
        digitalWrite(modeLed2, LOW);
        digitalWrite(modeLed1, HIGH);
        flagbuttonmode = 1;
      }

      lastMode = mode; 
    }

    if (mode == MANUAL)
    {
      for (int ch = 0; ch < 12; ch++) {
        int buttonPressed = readButtonFromChannel(ch);
        if (buttonPressed != buttonLast[ch]) {
          if (buttonPressed >= 0) {
            enRelay(ch + 1, chToPhase(buttonPressed));


            // Serial.print("LOAD | ");
            // Serial.print(ch);
            // Serial.print("  PHASE | ");
            // Serial.println(chToPhase(buttonPressed));
          }
          buttonLast[ch] = buttonPressed;
        }
      }
    }
    else if (mode == AUTO)
    {
      autoBalance();
    }

    vTaskDelay(pdMS_TO_TICKS(50));
  }
}

void setup() {

  for (uint8_t p=0; p<16; p++) {
    pcf.pinMode(p, OUTPUT);
    pcf.digitalWrite(p, HIGH);
  }
  for (uint8_t p=0; p<16; p++) {
    pcf1.pinMode(p, OUTPUT);
    pcf1.digitalWrite(p, HIGH);
  }
  for (uint8_t p=0; p<16; p++) {
    pcf2.pinMode(p, OUTPUT);
    pcf2.digitalWrite(p, HIGH);
  }
  
    pcf.begin();
    pcf1.begin();
    pcf2.begin();
    Wire.begin();

  resetSensor.begin();
  for (uint8_t p=0; p<12; p++) {
    currentState[p].phase = 'N';
  }

  Serial2.begin(9600, SERIAL_8N1, RX_PZEM, TX_PZEM);
  Serial1.begin(9600, SERIAL_8N1, RX_DATA, TX_DATA);

  Serial.begin(115200);
  pinMode(S0, OUTPUT);
  pinMode(S1, OUTPUT);
  pinMode(S2, OUTPUT);
  pinMode(S3, OUTPUT);
  pinMode(COM, INPUT);

  pinMode(Wifiled, OUTPUT);
  pinMode(modeLed1, OUTPUT);
  pinMode(modeLed2, OUTPUT);
  // pinMode(modeButton, INPUT);

  digitalWrite(modeLed1, HIGH);

  for (int i = 0; i < USED_CHANNEL; i++) {
    buttonLast[i] = -1;
  }

  WiFi.mode(WIFI_AP_STA);
  WiFi.setAutoReconnect(true);

  chekConnect();
  setupServer();

  httpClient.setInsecure();
  mqtt.begin(MQTT_BROKER_ADRRESS, MQTT_PORT, mqttClient);
  mqtt.onMessage(messageHandler);
  mqtt.setWill(PUBLISH_STATUS, "{\"status\" : 0}", false, 1);

  xTaskCreatePinnedToCore (
  buttonHandler,
  "buttonHandler",
  8192,
  NULL,
  1,
  NULL,
  1
  );

  xTaskCreatePinnedToCore (
  modeTask,
  "modeTask",
  4096,
  NULL,
  2,
  NULL,
  1
  );

  xTaskCreatePinnedToCore (
  mqttTask,
  "mqttTask",
  8192,
  NULL,
  1,
  NULL,
  1
  );


}

void loop()
{

  if (WiFi.status() != WL_CONNECTED)
  {
    unsigned long now = millis();
    if (now - timerledWifi >= 500)
    {
      timerledWifi = now;
      wifiledstate = !wifiledstate;
      digitalWrite(Wifiled, wifiledstate);
    }
  }

  if (WiFi.status() != WL_CONNECTED)
  {
    if (!apRunning)
    {
      Serial.println("WiFi Drop → Start AP");
      startSoftAP();
    }

    reconnectWiFi();
  }
  if (WiFi.status() == WL_CONNECTED)
  {
   
    if (provisioningMode)
    {
      if (b == 1 && apRunning)
      {
        Serial.println("Provision Confirmed → Stop AP");
        WiFi.softAPdisconnect(true);
        apRunning = false;
        provisioningMode = false;
        b = 0;
      }
    }
    else
    {
      if (apRunning)
      {
        Serial.println("WiFi Reconnected → Stop AP");
        WiFi.softAPdisconnect(true);
        apRunning = false;
      }
    }
  }
  
  server.handleClient();
  if(WiFi.status() == WL_CONNECTED)
  {
    configinit();
    if (millis() - cekBalancing >= 10000) { 
      sentImbalance();
      cekBalancing = millis();
    }

    if (millis() - timersent >= 1000) { 
      getCurrentdata();
      autocutoffoverload();
      notifoverload();
      checkBalancing();  
      publishAllCurrent();  
      timersent = millis();
    }
  }

  if(mqtt.connected())
  {
       mqtt.loop();
  }
    
  delay(50);
}