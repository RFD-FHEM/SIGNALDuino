#pragma once

#ifndef _COMPILE_CONFIG_h
#define _COMPILE_CONFIG_h

#include <stdint.h> // without: error: 'uint8_t' does not name a type

/*
 * Config flags for compiling correct options / boards Define only one!
 * ********************************************************************
 * nothing to define                                             // boards without CC1101 (example, ESP8266, ESP32, nano, ...)
*/
//#define CMP_CC1101
//#define ARDUINO_ATMEGA328P_MINICUL 1                           // minicul with CC1101
//#define ARDUINO_AVR_ICT_BOARDS_ICT_BOARDS_AVR_RADINOCC1101 1;  // radino with CC1101
//#define OTHER_BOARD_WITH_CC1101  1                             // boards with CC1101 (example: ESP8266, ESP32, Maple Mini ...)


/*
 * compiling notes
 * ***************
  Platform IO
  radino_CC1101@debug  - size (29942 bytes) is greater than maximum allowed (28672 bytes)
  Arduino-IDE - ESP32
  2025-02-13 - Arduino Release v3.1.2 based on ESP-IDF v5.3 (seit dem Neustart wenn WiFi-SSID nicht gefunden wurde, offensichtlich muss AP mit Passwort erstellt werden)
  2025-02-23 - Arduino Release v3.1.3 based on ESP-IDF v5.3
  2025-04-02 - Arduino Release v3.2.0 based on ESP-IDF v5.4.1
  2025-07-06 - Arduino Release v3.2.1 based on ESP-IDF v5.4.2
  2025-08-16 - Arduino Release v3.3.0 based on ESP-IDF v5.5.0
	2025-09-18 - Arduino Release v3.3.1 based on ESP-IDF v5.5.1
	2025-10-10 - Arduino Release v3.3.2 based on ESP-IDF v5.5.1
  2025-11-07 - Arduino Release v3.3.3 based on ESP-IDF v5.5.1+
  2025-11-19 - Arduino Release v3.3.4 based on ESP-IDF v5.5.1+
  2025-12-23 - Arduino Release v3.3.5 based on ESP-IDF v5.5.1+
  2026-01-22 - Arduino Release v3.3.6 based on ESP-IDF v5.5.2 (freeram ca. 35 kB weniger, stark schwankende RSSI-Werte)
  2026-02-12 - Arduino Release v3.3.7 based on ESP-IDF v5.5.2
  2026-04-12 - Arduino Release v3.3.8 based on ESP-IDF v5.5.4
  2026-06-05 - Arduino Release v3.3.10 based on ESP-IDF v5.5.4
  2026-07-24 - Arduino Release v3.3.11 based on ESP-IDF v5.5.5 (Firmware ca. 18 kB kleiner)
  2026-09-19 - Arduino Release v3.3.12 based on ESP-IDF v5.5.5
  2026-11-17 - Arduino Release v3.3.13 based on ESP-IDF v5.5.6+
  2026-11-19 - Arduino Release v4.0.0 based on ESP-IDF v6.1.1 (nicht verwendet, braucht viel mehr Flash)
*/


/*
 * enable debug option here
 * ************************
 */
//#define DEBUG


/*
 * ONLY for STM32F103CBT6 - MAPLE MINI
 * enabled ARDUINO_MAPLEMINI_F103CB Watchdog option
 */
#ifdef ARDUINO_MAPLEMINI_F103CB
  //#define WATCHDOG_STM32 1
#endif


/*
 * do NOT change anything below this line !
 * ****************************************
*/

#ifndef PROGVERS
  #define PROGVERS               "4.1.0+20261204"   // platformio will set this to the correct value (latest tag with commits since latest tag)
#endif

#ifdef OTHER_BOARD_WITH_CC1101
  #define CMP_CC1101
#endif

#ifdef ARDUINO_ATMEGA328P_MINICUL
  #define CMP_CC1101
#endif

#ifdef ARDUINO_RADINOCC1101
  #define CMP_CC1101
#endif

#ifdef CMP_CC1101
  #ifdef ARDUINO_RADINOCC1101
    #define PIN_LED               13
    #define PIN_SEND              9   // GDO0 Pin TX out
    #define PIN_RECEIVE           7
    #define digitalPinToInterrupt(p) ((p) == 0 ? 2 : ((p) == 1 ? 3 : ((p) == 2 ? 1 : ((p) == 3 ? 0 : ((p) == 7 ? 4 : NOT_AN_INTERRUPT)))))
    #define PIN_MARK433           4
    #define SS                    8  
  #elif ARDUINO_ATMEGA328P_MINICUL    // 8Mhz
    #define PIN_LED               4
    #define PIN_SEND              2   // GDO0 Pin TX out
    #define PIN_RECEIVE           3
    #define PIN_MARK433           A0
  #elif ARDUINO_MAPLEMINI_F103CB
    // https://wiki.fhem.de/wiki/Maple-SignalDuino - CC1101_1 (B) - 433 MHz für OOK/ASK
    #define PIN_LED              33
    #define PIN_SEND             17   // GD00  (send)
    #define PIN_RECEIVE          18   // GD02 (Receive)
    #define PIN_WIZ_RST          27   // for LAN
  #elif defined(ESP8266)
    #define PIN_LED              16   // some boards have no LED or this LED has a different PIN defined
    #define PIN_SEND             4    // D2  // GDO0 Pin TX out
    #define PIN_RECEIVE          5    // D1  // GDO2 Pin RX in
    #define ETHERNET_PRINT
    //#define PIN_LED_INVERSE           // use this setting for the LED_BUILTIN on WEMOS boards
  #elif defined(ESP32)
    #define PIN_LED              2    // D2  | G2 (depending on type / clone / seller)
    const uint8_t pinSend[]    = { 4, 26, 21, 16}; // -> CC1101 GDO0 Pins TX out
    const uint8_t pinReceive[] = {13, 25, 22, 33}; // -> CC1101 GDO2 Pins RX in
    #define PIN_RECEIVE          pinReceive[0]
    #define PIN_RECEIVE_1        pinReceive[1]
    #define ETHERNET_PRINT
  #else
    #define PIN_LED              9
    #define PIN_SEND             3    // GDO0 Pin TX out
    #define PIN_RECEIVE          2    // GDO2 Pin RX in
  #endif
#else
  #ifdef ESP8266
    #define PIN_LED              16   // some boards have no LED or this LED has a different PIN defined
    #define PIN_SEND             4    // D2 TX out
    #define PIN_RECEIVE          5    // D1 RX in
    #define ETHERNET_PRINT
    //#define PIN_LED_INVERSE           // use this setting for the LED_BUILTIN on WEMOS boards
  #elif defined(ESP32)
    #define PIN_LED              2    // D2  | G2 (depending on type / clone / seller)
    const uint8_t pinSend[]    = { 4, 26, 21, 16}; // Pins TX out
    const uint8_t pinReceive[] = {13, 25, 22, 33}; // Pins RX in
    #define PIN_RECEIVE          pinReceive[0]
    #define PIN_RECEIVE_1        pinReceive[1]
    #define ETHERNET_PRINT
  #elif ARDUINO_MAPLEMINI_F103CB
    #define PIN_LED              33
    #define PIN_SEND             17   // gdo0 Pin TX out
    #define PIN_RECEIVE          18   // gdo2
    #define PIN_WIZ_RST          27   // for LAN
  #else
    #define PIN_LED              13   // Message-LED
    #define PIN_SEND             11
    #define PIN_RECEIVE          2
  #endif
#endif


#endif  /* END _COMPILE_CONFIG_h */
