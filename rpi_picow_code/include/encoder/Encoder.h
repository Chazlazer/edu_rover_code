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
    @param encAB  encoder B pin
    @param ppr    impulses per rotation  (cpr=ppr*4)
    @param pio    state machine
    */
    Encoder(PIO pio, int encAB , float ppr);

    /** encoder initialise pins */
    void init() override;
    /**
     *  function enabling hardware interrupts for the encoder channels with provided callback functions
     *  if callback is not provided then the interrupt is not enabled
     * 
     * @param doA pointer to the A channel interrupt handler function
     * @param doB pointer to the B channel interrupt handler function
     * @param doIndex pointer to the Index channel interrupt handler function
     * 
     */
    // PIO machine
    PIO machine;

    // pins A and B
    int pinAB; //!< encoder hardware pin A

    // Encoder configuration
    Pullup pullup; //!< Configuration parameter internal or external pullups
    Quadrature quadrature;//!< Configuration parameter enable or disable quadrature mode
    float cpr;//!< encoder cpr number

    // Abstract functions of the Sensor class implementation
    /** get current angle (rad) */
    float getSensorAngle() override;
    /**  get current angular velocity (rad/s) */
    float getVelocity() override;
    virtual void update() override;

  private:
    const uint state_machine;
    volatile long pulse_counter;//!< current pulse counter
    volatile long pulse_timestamp;//!< last impulse timestamp in us

    // velocity calculation variables
    float prev_Th, pulse_per_second;
    volatile long prev_pulse_counter, prev_timestamp_us;
};


#endif