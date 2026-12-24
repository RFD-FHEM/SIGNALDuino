#pragma once

#if defined (ESP32) || defined(ESP8266)
#include "compile_config.h"

#define PROGNAME               " SIGNALESP "
#define VERSION_1              0x33
#define VERSION_2              0x1d
#define BAUDRATE               115200
#define FIFO_LENGTH            255

#define ETHERNET_PRINT
//#define WIFI_MANAGER_OVERRIDE_STRINGS

// EEPROM addresses
#define EE_MAGIC_OFFSET        0
#define EE_FEATURES            0xFF  // 1 byte for features ms, mu, mc, afc, wmbus (ESP32 EE_FEATURES - radioNr)
#define EE_IP                  0x100 // 4 byte for IP address
#define EE_GW                  0x104 // 4 byte for gateway address
#define EE_SNM                 0x108 // 4 byte for subnet mask
#define EE_WM_THEME            0x110 // 1 byte for theme dark/light
#define MAX_SRV_CLIENTS        2

void serialEvent();
int freeRam();
inline void ethernetEvent();
size_t writeCallback(const uint8_t *buf, uint8_t len = 1);

#if defined(ESP8266)
  extern "C" {
    #include "user_interface.h"
  }

  #include <ESP8266WiFi.h>
  #include <ESP8266WebServer.h>   // Local WebServer used to serve the configuration portal
#endif

#if defined(ESP32)
  #include "esp_timer.h"
  #include "esp_task_wdt.h"
  #include <WiFi.h>
  #include <WiFiType.h>
#endif

#include <FS.h>
#include <EEPROM.h>
//#include <DNSServer.h>             // Local DNS Server used for redirecting all requests to the configuration portal

#include "output.h"
#include "bitstore.h"              // Die wird aus irgend einem Grund zum Compilieren benoetigt.
#include "SimpleFIFO.h"

#ifdef CMP_CC1101
  #include "cc1101.h"
  #include <SPI.h>                 // prevent travis errors
  #include "mbus.h"
#endif

SimpleFIFO<int, FIFO_LENGTH> FiFo;  //store FIFO_LENGTH # ints
#ifdef ESP32
  SimpleFIFO<int, FIFO_LENGTH> FiFo1; //store FIFO_LENGTH # ints
#endif
#include "signalDecoder.h"
#include "commands.h"
#include "functions.h"
#include "send.h"

#ifdef ESP32
  #define esp32autoreconnect // 2026-05-29 https://github.com/tzapu/WiFiManager/issues/1861
#endif
//#define WIFI_MANAGER_OVERRIDE_STRINGS
#include "WiFiManager.h"           // https://github.com/tzapu/WiFiManager
WiFiManager wifiManager;
WiFiManagerParameter custom_field; // global param ( for non blocking w params )
#include "wifi-config.h"

WiFiServer Server(23);             //  port 23 = telnet
#ifdef ESP32
  WiFiServer Server1(231);
  WiFiServer Server2(232);
  WiFiServer Server3(233);
  WiFiClient serverClient[4]; // 4 clients should be able to telnet to this ESP32
#else
  WiFiClient serverClient;
#endif

SignalDetectorClass musterDec;
#ifdef ESP32
  SignalDetectorClass musterDec1;
#endif

#define pulseMin  90
volatile bool blinkLED = false;
String cmdstring = "";
volatile unsigned long lastTime = micros();
#ifdef ESP32
  volatile unsigned long lastTime1 = micros();
#endif

/*
#define digitalLow(P) digitalWrite(P,LOW)
#define digitalHigh(P) digitalWrite(P,HIGH)
#define isHigh(P) (digitalRead(P) == HIGH)
#define isLow(P) (digitalRead(P) == LOW)
#define digitalState(P)((uint8_t)isHigh(P))
*/

#ifdef ESP32
  esp_timer_create_args_t cronTimer_args;
  esp_timer_create_args_t blinksos_args;
  esp_timer_handle_t cronTimer_handle;
  esp_timer_handle_t blinksos_handle;
#elif defined(ESP8266)
  os_timer_t cronTimer;
  os_timer_t blinksos;
#endif

#ifdef ESP32
  uint8_t radioNr;
  bool AfcEnabled[4] = {1, 1, 1, 1};
  bool hasCC1101[4] = {0, 0, 0, 0};
  #ifdef CMP_CC1101
    bool wmbus[4] = {0, 0, 0, 0};
    bool wmbus_t[4] = {0, 0, 0, 0};
  #endif
#else
  bool AfcEnabled = true;
  bool hasCC1101 = false;
  #ifdef CMP_CC1101
    bool wmbus = false;
    bool wmbus_t = false;
  #endif
#endif

char IB_1[15]; // Input Buffer one - capture commands, 14 characters + '\0' (always null terminated)

const char sos_sequence[] = "0101010001110001110001110001010100000000";
const char boot_sequence[] = "00010100111";


void IRAM_ATTR sosBlink (void *pArg) {
  static uint8_t pos = 0;
  const char* pChar;
  pChar = (const char*)pArg;      //OK in both C and C++

  digitalWrite(PIN_LED, pChar[pos] == '1' ? HIGH : LOW);
  pos++;
  if (pos == sizeof(pChar) * sizeof(pChar[1]))
    pos = 0;
}

#ifdef ESP8266
  WiFiEventHandler gotIpEventHandler, disconnectedEventHandler;
#endif

void restart(){
  ESP.restart();
}


void IRAM_ATTR cronjob(__attribute__((unused)) void *pArg) {
  cli();
  static uint16_t cnt = 0; // approximately every 35 minutes

  const unsigned long  duration = micros() - lastTime;

  if (duration > maxPulse) {       // Auf Maximalwert pruefen.
    int sDuration = maxPulse;
    if (isLow(PIN_RECEIVE)) {      // Wenn jetzt low ist, ist auch weiterhin low
      sDuration = -sDuration;
    }
    FiFo.enqueue(sDuration);
    lastTime = micros();
  }

#ifdef ESP32
  const unsigned long  duration1 = micros() - lastTime1;
  if (duration1 > maxPulse) {       // Auf Maximalwert pruefen.
    lastTime1 = micros();
    int sDuration = maxPulse;
    if (isLow(PIN_RECEIVE_1)) {      // Wenn jetzt low ist, ist auch weiterhin low
      sDuration = -sDuration;
    }
    FiFo1.enqueue(sDuration);
  }
#endif

#ifdef PIN_LED_INVERSE
  digitalWrite(PIN_LED, !blinkLED);
#else
  digitalWrite(PIN_LED, blinkLED);
#endif
  blinkLED = false;

  // Infrequent time uncritical jobs
  if (cnt == 0 || cnt == 32768) { // approximately every 17,5 minutes
    getUptime();
    musterDec.reset();
    FiFo.flush();
    #ifdef ESP32
      musterDec1.reset();
      FiFo1.flush();
    #endif
  }
  cnt++;
  sei();
}


void setup() {
  Serial.begin(BAUDRATE);
  while (!Serial) {
    delay(90); // wait for serial port to connect. Needed for native USB
  }
  
#if defined(ESP8266)
  gotIpEventHandler = WiFi.onStationModeGotIP([](__attribute__((unused)) const WiFiEventStationModeGotIP& event)
  {
    Server.begin();  // start telnet server
    Server.setNoDelay(true); // With nodelay set to true, this function will to disable Nagle algorithm (https://en.wikipedia.org/wiki/Nagle%27s_algorithm).
  });

  disconnectedEventHandler = WiFi.onStationModeDisconnected([](const WiFiEventStationModeDisconnected & event)
  {
    Server.stop();
    Serial.print(F("WiFi lost connection. Reason: "));
    Serial.println(event.reason);
  });
#elif defined(ESP32)
  WiFi.onEvent([](WiFiEvent_t event, WiFiEventInfo_t info) {
    Server.begin();   // start telnet server 1
    Server.setNoDelay(true);
    Server1.begin();  // start telnet server 2
    Server1.setNoDelay(true);
    Server2.begin();  // start telnet server 3
    Server2.setNoDelay(true);
    Server3.begin();  // start telnet server 4
    Server3.setNoDelay(true);
    Serial.print(F("WiFi connectected. Reason: "));
    Serial.println(event);
  }, WiFiEvent_t::ARDUINO_EVENT_WIFI_STA_CONNECTED);

  WiFi.onEvent([](WiFiEvent_t event, WiFiEventInfo_t info) {
    Server.stop();   // end telnet server 1
    Server1.stop();  // end telnet server 2
    Server2.stop();  // end telnet server 3
    Server3.stop();  // end telnet server 4
    Serial.print(F("WiFi lost connection. Reason: "));
    Serial.println(event);
  }, WiFiEvent_t::ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
#endif

//ESP.wdtEnable(2000);
#ifdef ESP32
  blinksos_args.callback = sosBlink;
  blinksos_args.dispatch_method = ESP_TIMER_TASK;
  blinksos_args.name = "blinkSOS";
  blinksos_args.arg = (void *)boot_sequence;
  esp_timer_create(&blinksos_args, &blinksos_handle);
  esp_timer_start_periodic(blinksos_handle, 300000);
#elif defined(ESP8266)
  os_timer_setfn(&blinksos, &sosBlink, (void *)boot_sequence);
  os_timer_arm(&blinksos, 300, true);
#endif

  WiFi.disconnect();
  WiFi.mode(WIFI_STA);
#ifdef ESP32
  WiFi.setMinSecurity(WIFI_AUTH_WPA_PSK);        // Set the minimum security for AP to be considered connectable. Default is WIFI_AUTH_WPA2_PSK.
  WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);     // Scan all channels (slower, but thorough). Default is WIFI_FAST_SCAN.
  WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL); // Sort by signal strength (RSSI)
#endif

  pinMode(PIN_LED, OUTPUT);
#ifdef CMP_CC1101
  cc1101::setup(); // set pins for input/output, init SPI
#else
  #ifdef ESP32
    for (uint8_t i = 0; i < 4; i++) {
      pinMode(pinReceive[i], INPUT);
    }
  #else
    pinMode(PIN_RECEIVE, INPUT);
  #endif
#endif

  initEEPROM();

#ifdef CMP_CC1101
  #ifdef ESP32
    for (radioNr = 0; radioNr < 4; radioNr++) {
      cc1101::CCpor();                             // power-on reset CC110x
    }
  #else
    cc1101::CCpor();                               // power-on reset CC110x
  #endif
  #ifdef ESP32
    for (radioNr = 0; radioNr < 4; radioNr++) {
      hasCC1101[radioNr] = cc1101::checkCC1101();  // Check for cc1101
    }
    musterDec.hasCC1101 = hasCC1101[0];
    musterDec1.hasCC1101 = hasCC1101[1];
  #else
    hasCC1101 = cc1101::checkCC1101();             // Check for cc1101
    musterDec.hasCC1101 = hasCC1101;
  #endif
  #ifdef ESP32
    for (radioNr = 0; radioNr < 4; radioNr++) {
      if (hasCC1101[radioNr]) {
        cc1101::CCinit();                          // CC1101 init
      }
    }
  #else
    cc1101::CCinit();                              // CC1101 init
  #endif
  #ifdef ESP32
    if (hasCC1101[0]) // Radio 0
  #else
    if (hasCC1101)
  #endif
    {
      DBG_PRINT(FPSTR(TXT_CC1101));
      DBG_PRINTLN(FPSTR(TXT_FOUND));
      musterDec.setCallback(&cc1101::getRSSI);   // Provide the RSSI Callback
    }
  #ifdef ESP32
    if (hasCC1101[1]) // Radio 1
    {
      DBG_PRINT(FPSTR(TXT_CC1101));
      DBG_PRINTLN(FPSTR(TXT_FOUND));
      musterDec1.setCallback(&cc1101::getRSSI);   // Provide the RSSI Callback
    }
  #endif
#endif // Ende ifdef CMP_CC1101

  wifiManager.setAPCallback(configModeCallback);
  wifiManager.setConfigPortalTimeout(120);
  wifiManager.setConfigPortalTimeoutCallback(restart);
  wifiManager.setConnectTimeout(60); // sets timeout for which to attempt connecting, useful if you get a lot of failed connects
  wifiManager.setConnectRetries(3);  // default 1
  wifiManager.setWiFiAutoReconnect(true); // Test 2026-02-07: ESP32 no reconnection after connection loss.
  String hostName = F("SIGNAL-");
  hostName += WiFi.getHostname();
  hostName.toUpperCase(); // SIGNAL-ESP32-B06CD4, SIGNAL-ESP-DB7D13
  wifiManager.setHostname(hostName); // set a custom hostname, sets sta and ap dhcp client id for esp32, and sta for esp8266
  wifiManager.setTitle(hostName); // set the webapp title, default WiFiManager
  wifiManager.setRemoveDuplicateAPs(false); // You can also remove or show duplicate networks (default is remove). Use this function to show (or hide) all networks.
  wifiManager.setSaveConfigCallback(saveConfigCallback); // called when wifi settings have been changed and connection was successful ( or setBreakAfterConfig(true) )

  // set static ip
  if (EEPROM.read(EE_IP) != 0 && EEPROM.read(EE_IP) != 255) {
    IPAddress ip = EEPROM_read_ipaddress(EE_IP);
    IPAddress gateway = EEPROM_read_ipaddress(EE_GW);
    IPAddress subnet = EEPROM_read_ipaddress(EE_SNM);
    wifiManager.setSTAStaticIPConfig(ip, gateway, subnet); // set static ip, gw, sn
  }
  wifiManager.setShowStaticFields(true);

  // set custom html menu content, inside menu item custom
  std::vector<const char *> menu = {"wifi", "info", "custom", "param", "sep", "update", "restart"};
  wifiManager.setMenu(menu);
  const char* menuhtml = "<form action='/custom' method='get'><button>SIGNAL-ESP</button></form><br/>";
  wifiManager.setCustomMenuHTML(menuhtml);
  wifiManager.setWebServerCallback(bindServerCallback);

  if (EEPROM.read(EE_WM_THEME)) { // set dark theme
    wifiManager.setClass("invert");
    new (&custom_field) WiFiManagerParameter(THEME_STR[1]);
  } else { // set light theme
    wifiManager.setClass("");
    new (&custom_field) WiFiManagerParameter(THEME_STR[0]);
  }
  wifiManager.addParameter(&custom_field);
  wifiManager.setSaveParamsCallback(saveParamCallback);

  wifiManager.autoConnect(hostName.c_str(),"signalesp"); // hostname, password
  // wm:AccessPoint set password is INVALID or <8 chars
  // 2025-02-13 - Arduino Release v3.1.2 based on ESP-IDF v5.3 (seit dem AP nicht mehr ohne Passwort, ohne PW Neustart)
  // wifiManager.autoConnect(hostName.c_str()); // if you just want an unsecured access point

  wifiManager.setConfigPortalBlocking(false);
  wifiManager.startWebPortal();

#ifdef ESP32
  cronTimer_args.callback = cronjob;
  cronTimer_args.name = "cronTimer";
  cronTimer_args.dispatch_method = ESP_TIMER_TASK;
  esp_timer_create(&cronTimer_args, &cronTimer_handle);
#elif defined(ESP8266)
  os_timer_disarm(&cronTimer);
  os_timer_setfn(&cronTimer, &cronjob, NULL);
#endif

musterDec.setCallback(writeCallback);
#ifdef ESP32
  musterDec1.setCallback(writeCallback);
#endif
#ifdef ESP32
  for (radioNr = 0; radioNr < 2; radioNr++) {   // ASK/OOK nur bei Radio 0 und 1
    #ifdef CMP_CC1101
      if (!hasCC1101[radioNr]) {                // nur wenn kein CC110x erkannt wurde
    #endif
        enableReceive();                        // wird schon in cc1101::CCinit() ausgeführt
        DBG_PRINTLN(FPSTR(TXT_RECENA));         // "receiver enabled"
    #ifdef CMP_CC1101
      }
    #endif
    }
#else
  #ifdef CMP_CC1101
    if (!hasCC1101 || cc1101::regCheck()) { // regCheck -> set for ASK/OOK
  #endif
      enableReceive();
      DBG_PRINTLN(FPSTR(TXT_RECENA)); // "receiver enabled"
  #ifdef CMP_CC1101
    }
  #endif
#endif

#ifdef ESP32
  for (uint8_t i = 0; i < 4; i++) {
    serverClient[i].setTimeout(400);
  }
#else
  MSG_PRINTER.setTimeout(400);
#endif

#ifdef ESP32
  esp_timer_start_periodic(cronTimer_handle, 32001);
  esp_timer_stop(blinksos_handle);
#elif defined(ESP8266)
  os_timer_arm(&cronTimer, 32, true);
  os_timer_disarm(&blinksos);
#endif

#ifdef ESP32
  for (radioNr = 0; radioNr < 4; radioNr++) {
    pinAsOutput(pinSend[radioNr]);
  }
#else
  pinAsOutput(PIN_SEND);
#endif

digitalLow(PIN_LED);

#ifdef CMP_CC1101
  #ifdef ESP32
    for (radioNr = 0; radioNr < 4; radioNr++) {
      if (wmbus[radioNr] == 1) { // WMBus
        mbus_init((uint8_t)wmbus_t[radioNr] + 1); // WMBus mode S or T
      }
    }
  #else
    if (wmbus == 1) { // WMBus
      mbus_init((uint8_t)wmbus_t + 1); // WMBus mode S or T
    }
  #endif
#endif
}



void loop() {
  wifiManager.process();

  static int aktVal = 0;
  bool state;
  serialEvent();   // serial or telnet
  ethernetEvent(); // telnet

#ifdef ESP32
  for (radioNr = 0; radioNr < 4; radioNr++) {
    #ifdef CMP_CC1101
      uint8_t modulation = cc1101::ccmode[radioNr];
    #endif
    if (radioNr == 0) {
      #ifdef CMP_CC1101
        if (modulation == 3) {   // ASK/OOK = 3 (default)
      #endif
          while (FiFo.count()>0) {                // Puffer auslesen und an Dekoder uebergeben
            aktVal = FiFo.dequeue();
            state = musterDec.decode(&aktVal);
            if (state) blinkLED = true;           // LED blinken, wenn Meldung dekodiert
          }
      #ifdef CMP_CC1101
        }
      #endif
    } else if (radioNr == 1) {
      #ifdef CMP_CC1101
        if (modulation == 3) {    // ASK/OOK = 3 (default)
      #endif
          while (FiFo1.count()>0) {                // Puffer auslesen und an Dekoder uebergeben
            aktVal = FiFo1.dequeue();
            state = musterDec1.decode(&aktVal);
            if (state) blinkLED = true;            // LED blinken, wenn Meldung dekodiert
          }
      #ifdef CMP_CC1101
        }
      #endif
    }
  #ifdef CMP_CC1101
    if (hasCC1101[radioNr] && modulation != 3) { // FSK
      if (wmbus[radioNr] == 0) {
        cc1101::getRxFifo();
      } else {
        mbus_task();
      }
    }
  #endif
  }
#else // end ifdef ESP32

  #ifdef CMP_CC1101
    if (cc1101::ccmode == 3) {                // ASK/OOK = 3 (default)
  #endif
      while (FiFo.count()>0) {                // Puffer auslesen und an Dekoder uebergeben
        aktVal = FiFo.dequeue();
        state = musterDec.decode(&aktVal);
        if (state) blinkLED = true;           // LED blinken, wenn Meldung dekodiert
        if (FiFo.count()<120) yield();
      }
  #ifdef CMP_CC1101
    } else {
      if (wmbus == 0) {
        cc1101::getRxFifo();                   // xFSK = 0
      } else {
        mbus_task();
      }
    }
  #endif
#endif
#ifdef ESP8266
  yield();
#endif
}



//============================== Write callback =========================================

#define _USE_WRITE_BUFFER

#ifdef _USE_WRITE_BUFFER
  const size_t writeBufferSize = 512;
  #ifdef ESP32
    size_t writeBufferCurrent[2] = {0,0};
    uint8_t writeBuffer[2][writeBufferSize];
  #else
    size_t writeBufferCurrent = 0;
    uint8_t writeBuffer[writeBufferSize];
  #endif
#endif

#ifdef ESP32
size_t writeCallback(const uint8_t *buf, uint8_t len)
{
#ifdef _USE_WRITE_BUFFER
  if (!serverClient[radioNr] || !serverClient[radioNr].connected())
    return 0;

  size_t result = 0;

  while (len > 0) {
    size_t copy = (len > writeBufferSize - writeBufferCurrent[radioNr] ? writeBufferSize - writeBufferCurrent[radioNr] : len);
    if (copy > 0)
    {
      memcpy(writeBuffer[radioNr] + writeBufferCurrent[radioNr], buf, copy);
      writeBufferCurrent[radioNr] = writeBufferCurrent[radioNr] + copy;
    }
    // Buffer full or \n detected - force send
    if ((len == 1 && *buf == char(0xA)) || (writeBufferCurrent[radioNr] == writeBufferSize))
    {
      size_t byteswritten = 0;
      if (serverClient[radioNr] && serverClient[radioNr].connected()) {
        byteswritten = serverClient[radioNr].write(writeBuffer[radioNr], writeBufferCurrent[radioNr]);
      }

      if (byteswritten < writeBufferCurrent[radioNr]) {
        memmove(writeBuffer[radioNr], writeBuffer[radioNr] + byteswritten, writeBufferCurrent[radioNr] - byteswritten);
        writeBufferCurrent[radioNr] -= byteswritten;
      } else {
        writeBufferCurrent[radioNr] = 0;
      }
      result += byteswritten;
    }

    // buffer full
    len = len - copy;
    if (len > 0)
    {
      memmove((void*)buf, buf + copy, len);
    }
  }
  return len;

#else // End _USE_WRITE_BUFFER

  while (!serverClient[radioNr].accept()) {
    yield();
    if (!serverClient[radioNr].connected()) return 0;
  }
  DBG_PRINTLN("Called writeCallback");

  memccpy()

  return serverClient[radioNr].write(buf, len);
  //serverClient.write("test");
#endif
}

#else // End ESP32

size_t writeCallback(const uint8_t *buf, uint8_t len)
{
#ifdef _USE_WRITE_BUFFER
  if (!serverClient || !serverClient.connected())
    return 0;

  size_t result = 0;

  while (len > 0) {
    size_t copy = (len > writeBufferSize - writeBufferCurrent ? writeBufferSize - writeBufferCurrent : len);
    if (copy > 0)
    {
      memcpy(writeBuffer + writeBufferCurrent, buf, copy);
      writeBufferCurrent = writeBufferCurrent + copy;
    }
    // Buffer full or \n detected - force send
    if ((len == 1 && *buf == char(0xA)) || (writeBufferCurrent == writeBufferSize))
    {
      size_t byteswritten = 0;
      if (serverClient && serverClient.connected()) {
        byteswritten = serverClient.write(writeBuffer, writeBufferCurrent);
      }

      if (byteswritten < writeBufferCurrent) {
        memmove(writeBuffer, writeBuffer + byteswritten, writeBufferCurrent - byteswritten);
        writeBufferCurrent -= byteswritten;
      } else {
        writeBufferCurrent = 0;
      }
      result += byteswritten;
    }

    // buffer full
    len = len - copy;
    if (len > 0)
    {
      memmove((void*)buf, buf + copy, len);
    }
  }
  return len;

#else // End _USE_WRITE_BUFFER

  while (!serverClient.accept()) {
    yield();
    if (!serverClient.connected()) return 0;
  }
  DBG_PRINTLN("Called writeCallback");

  memccpy()

  return serverClient.write(buf, len);
  //serverClient.write("test");
#endif
}
#endif

#ifdef ESP32
inline void ethernetEvent()
{
  //check if there are any new clients
  if (Server.hasClient()) { // Port 23
    if (!serverClient[0] || !serverClient[0].connected()) {
      if (serverClient[0]) serverClient[0].stop();
      serverClient[0] = Server.accept();
      #if ESP_IDF_VERSION_MAJOR < 5 // PLATFORMIO
        serverClient[0].flush(); // Platformio 'class WiFiClient' has no member named 'clear'
      #else
        serverClient[0].clear(); // Arduino warning: 'virtual void NetworkClient::flush()' is deprecated: Use clear() instead. [-Wdeprecated-declarations]
      #endif
    } else {
      WiFiClient rejectClient = Server.accept();
      rejectClient.stop();
    }
  }
  if(serverClient[0] && !serverClient[0].connected())
  {
    serverClient[0].stop();
  }
  if (Server1.hasClient()) { // Port 231
    if (!serverClient[1] || !serverClient[1].connected()) {
      if (serverClient[1]) serverClient[1].stop();
      serverClient[1] = Server1.accept();
      #if ESP_IDF_VERSION_MAJOR < 5 // PLATFORMIO
        serverClient[1].flush(); // Platformio 'class WiFiClient' has no member named 'clear'
      #else
        serverClient[1].clear(); // Arduino warning: 'virtual void NetworkClient::flush()' is deprecated: Use clear() instead. [-Wdeprecated-declarations]
      #endif
    } else {
      WiFiClient rejectClient = Server1.accept();
      rejectClient.stop();
    }
  }
  if(serverClient[1] && !serverClient[1].connected())
  {
    serverClient[1].stop();
  }
  if (Server2.hasClient()) { // Port 232
    if (!serverClient[2] || !serverClient[2].connected()) {
      if (serverClient[2]) serverClient[2].stop();
      serverClient[2] = Server2.accept();
      #if ESP_IDF_VERSION_MAJOR < 5 // PLATFORMIO
        serverClient[2].flush(); // Platformio 'class WiFiClient' has no member named 'clear'
      #else
        serverClient[2].clear(); // Arduino warning: 'virtual void NetworkClient::flush()' is deprecated: Use clear() instead. [-Wdeprecated-declarations]
      #endif
    } else {
      WiFiClient rejectClient = Server2.accept();
      rejectClient.stop();
    }
  }
  if(serverClient[2] && !serverClient[2].connected())
  {
    serverClient[2].stop();
  }
  if (Server3.hasClient()) { // Port 233
    if (!serverClient[3] || !serverClient[3].connected()) {
      if (serverClient[3]) serverClient[3].stop();
      serverClient[3] = Server3.accept();
      #if ESP_IDF_VERSION_MAJOR < 5 // PLATFORMIO
        serverClient[3].flush(); // Platformio 'class WiFiClient' has no member named 'clear'
      #else
        serverClient[3].clear(); // Arduino warning: 'virtual void NetworkClient::flush()' is deprecated: Use clear() instead. [-Wdeprecated-declarations]
      #endif
    } else {
      WiFiClient rejectClient = Server3.accept();
      rejectClient.stop();
    }
  }
  if(serverClient[3] && !serverClient[3].connected())
  {
    serverClient[3].stop();
  }
}
#elif defined(ESP8266)
inline void ethernetEvent()
{
  //check if there are any new clients
  if (Server.hasClient()) {
    if (!serverClient || !serverClient.connected()) {
      if (serverClient) serverClient.stop();
      serverClient = Server.accept();
      serverClient.flush();
    } else {
      WiFiClient rejectClient = Server.accept();
      rejectClient.stop();
    }
  }

  if(serverClient && !serverClient.connected())
  {
    serverClient.stop();
  }
}
#endif

//================================= Serielle verarbeitung ======================================
void serialEvent()
{
  #ifdef ESP32
    for (radioNr = 0; radioNr < 4; radioNr++) {
  #endif
  static uint8_t idx = 0;
  while (MSG_PRINTER.connected() > 0 && MSG_PRINTER.available())
  {
    if (idx == 14) {
      // Short buffer is now full
      MSG_PRINT(F("Command to long: "));
      MSG_PRINTLN(IB_1);
      idx = 0;
      return;
    } else {
      IB_1[idx] = (char)MSG_PRINTER.read();
      IB_1[idx + 1] = '\0';  // idx <= 13, IB_1 has room for the terminator
      // DBG_PRINTLN(idx);
      // DBG_PRINT(IB_1[idx]);

      switch (IB_1[idx])
      {
        case '\n':
        case '\r':
        case '\0':
        case '#':

          #if defined(ESP32)
            //esp_task_wdt_reset(); // 13:25:39.758 -> E (87388) task_wdt: esp_task_wdt_reset(705): task not found
            //yield();
          #elif defined(ESP8266)
            wdt_reset();
          #endif

          if (idx > 0) {
            // DBG_PRINT("HSC");
            commands::HandleShortCommand();  // Short command received and can be processed now
          }
          idx = 0;
          return; //Exit function
        case ';':
          DBG_PRINT("send cmd detected ");
          // DBG_PRINTLN(idx);
          if (idx > 0)
            send_cmd();
          idx = 0; // increments to 1
          return; //Exit function
      }
      idx++;
    }
    #ifdef ESP8266
      yield();
    #endif
  }
#ifdef ESP32
  }
#endif
}



int freeRam() {
  #ifdef ESP32
    return ESP.getFreeHeap();
  #elif defined(ESP8266)
    return system_get_free_heap_size();
  #endif
}



#endif  // END, defined (ESP32) || defined(ESP8266)
