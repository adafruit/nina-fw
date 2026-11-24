#ifndef BOARD_H
#define BOARD_H

// Adafruit Metro ESP32-P4: the ESP32-C6-MINI-1 is wired to the P4 for SDIO
// (ESP-Hosted, its factory firmware). AirLift runs SPI over the same traces:
//
//   signal  C6 pin  SDIO line  P4 pin
//   SCK     IO19    CLK        GPIO34  (a P4 strapping pin: the C6 only reads it)
//   MOSI    IO18    CMD        GPIO36  (a P4 strapping pin: the C6 only reads it)
//   MISO    IO20    D0         GPIO31
//   BUSY    IO21    D1         GPIO30  aka ready; also the BLE HCI UART's RTS
//   CS      IO23    D3         GPIO28  low at reset: Bluetooth mode
//
// Reset is C6 EN on P4 GPIO47, boot is C6 IO9 on P4 GPIO46 (the BLE UART's
// CTS), and the BLE HCI UART is the C6's TXD0/RXD0 on P4 GPIO26/27.

// SPIS for WiFi
#define AIRLIFT_MOSI  18
#define AIRLIFT_MISO  20
#define AIRLIFT_SCK   19
#define AIRLIFT_CS    23
#define AIRLIFT_BUSY  CONFIG_BT_LE_HCI_UART_RTS_PIN // 21, aka ready

// Join the strongest access point of a network, not the first heard (mesh
// networks: one name, several access points). Costs ~1 s more per join.
#define AIRLIFT_JOIN_STRONGEST 1

#endif
