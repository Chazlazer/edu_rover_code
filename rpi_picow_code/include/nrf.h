#ifndef NRF_H
#define NRF_H

#include "nRF24L01.h"
#include "RF24.h"
#include "SPI.h"
#include "hardware_configs.h"
// Placeholder for class that will allow data accces from nrf24l01 module on the controller board
// Connected to the pico
// This file will contain methods to extract
// Position:
// Velocity:
// Acceleration:
// Rotation:
// Battery Voltage Level in %:
// Commands from Transmitter to the NRF module
// And Send Data out 
// I want this File to translate All commands into a Rotation Vector for the wheels to turn to

// Instanciate nrf object
// RF24 radio(CE,CSN);

// // Create Unique Address for nrf sensor
// const byte address[][6] = {"00001","00002"};

// #define PAYLOAD_SIZE 32

// Commands struct now lives in commands.h (shared with the Wi-Fi link)
#include "commands.h"

float mapfloat(float x, float in_min, float in_max, float out_min, float out_max);
void init_spi_bus();

#endif
