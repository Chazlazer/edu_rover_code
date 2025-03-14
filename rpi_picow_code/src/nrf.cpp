#include "nrf.h"

void init_spi_bus(){
    SPI1.setRX(MISO);
    SPI1.setTX(MOSI);
    SPI1.setSCK(SCK);
    SPI1.begin();
}

float mapfloat(float x, float in_min, float in_max, float out_min, float out_max){
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}