#ifndef ENCODER_LIB_H
#define ENCODER_LIB_H

#include "Arduino.h"
#include "foc_utils.h"
#include "time_utils.h"
#include "Sensor.h"

#include "hardware/pio.h"
#include "quadrature.pio.h"

/**
 *  Quadrature mode configuration structure
 */
enum Quadrature : uint8_t {
  ON    = 0x00, //!<  Enable quadrature mode CPR = 4xPPR
  OFF   = 0x01  //!<  Disable quadrature mode / CPR = PPR
};

class Encoder: public Sensor{
 public:
    /**
    Encoder class constructor
    @param pio    state machine
    @param encAB  encoder A pin
    @param ppr    impulses per rotation  (cpr=ppr*4)
    */
    Encoder(PIO pio, uint sm, uint encA , float ppr);

    /** encoder initialise pins */
    void init() override;
    // PIO machine
    // Encoder configuration
    Pullup pullup; //!< Configuration parameter internal or external pullups
    Quadrature quadrature;//!< Configuration parameter enable or disable quadrature mode
    float cpr;//!< encoder cpr number

    // Abstract functions of the Sensor class implementation
    /** get current angle (rad) */
    float getSensorAngle() override;
    virtual void update() override;

  private:
    PIO m_pio;
    uint m_sm;
    uint m_pinA; //encoder hardware pin A
    volatile long pulse_counter;//!< current pulse counter
    volatile long pulse_timestamp;//!< last impulse timestamp in us
    int32_t quadrature_encoder_get_count(PIO pio, uint sm);


    // velocity calculation variables
    float prev_Th, pulse_per_second;
    volatile long prev_pulse_counter, prev_timestamp_us;

    static bool init_pio_block;
};


#endif