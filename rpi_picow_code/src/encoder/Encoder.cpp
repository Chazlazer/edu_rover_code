#include "Encoder.h"
// #include "pico/stdlib.h"
#include "hardware/pio.h"
#include "hardware/clocks.h"


/*
  Encoder(int encA, int encB , int cpr, int index)
  - Base pin to connect the A phase of the encoder.
  - The B phase must be connected to the next pin.
  - cpr           - counts per rotation number (cpm=ppm*4)
  - index pin     - (optional input)
*/

Encoder::Encoder(PIO pio, uint sm, uint encA , float ppr){

  // Encoder measurement structure init
  // hardware pins
  m_pinA = encA;
  m_pio = pio;
  m_sm = sm;

  if(!init_pio_block){
    // Run only Once in Program
    pio_add_program(m_pio, &quadrature_encoder_program);
    init_pio_block = true;
  }
  // quadrature_encoder_program_init(m_pio, sm, m_pinA, 0);


  // counter setup
  pulse_counter = 0;
  pulse_timestamp = 0;

  cpr = ppr;

  // velocity calculation variables
  prev_Th = 0;
  pulse_per_second = 0;
  prev_pulse_counter = 0;
  prev_timestamp_us = _micros();

  // extern pullup as default
  pullup = Pullup::USE_EXTERN;
  // enable quadrature encoder by default
  quadrature = Quadrature::ON;
}

// Sensor update function. Safely copy volatile interrupt variables into Sensor base class state variables.
void Encoder::update() {
  // Copy volatile variables in minimal-duration blocking section to ensure no interrupts are missed
  pulse_counter = quadrature_encoder_get_count(m_pio,m_sm);
  // angle_prev_ts = pulse_timestamp;
  angle_prev_ts = _micros();
  long copy_pulse_counter = pulse_counter;
  // TODO: numerical precision issue here if the pulse_counter overflows the angle will be lost
  full_rotations = copy_pulse_counter / (int)cpr;
  angle_prev = _2PI * ((copy_pulse_counter) % ((int)cpr)) / ((float)cpr);
}

/*
	Shaft angle calculation
*/
float Encoder::getSensorAngle(){
  // pulse_counter = quadrature_encoder_get_count(m_pio,m_sm);
  return _2PI * (pulse_counter) / ((float)cpr);
}


int32_t Encoder::quadrature_encoder_get_count(PIO pio, uint sm)
{
    uint ret;
    int n;
    // if the FIFO has N entries, we fetch them to drain the FIFO,
    // plus one entry which will be guaranteed to not be stale
    n = pio_sm_get_rx_fifo_level(pio, sm) + 1;
    while (n > 0) {
        ret = pio_sm_get_blocking(pio, sm);
        n--;
    }
    return ret;
}


// encoder initialisation of the hardware pins
// and calculation variables
void Encoder::init(){
  // Reserve this state machine so other PIO users (e.g. the Pico W's Wi-Fi
  // driver or the Servo library) can't take it.
  if(pio_sm_is_claimed(m_pio, m_sm)){
    Serial.printf("Encoder: PIO%d SM%d already in use by something else!\n", pio_get_index(m_pio), m_sm);
  }else{
    pio_sm_claim(m_pio, m_sm);
  }
  pio_sm_set_consecutive_pindirs(m_pio, m_sm, m_pinA, 2, false);
  // pinMode(m_pinA, INPUT_PULLUP);
  // pinMode(m_pinA + 1, INPUT_PULLUP);
  pio_sm_config c = quadrature_encoder_program_get_default_config(0);    
  sm_config_set_in_pins(&c, m_pinA); // for WAIT, IN
  sm_config_set_jmp_pin(&c, m_pinA); // for JMP

  // shift to left, autopull disabled
  sm_config_set_in_shift(&c, false, false, 32);
  // don't join FIFO's
  sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_NONE);
  // Set Frequency to Max
  sm_config_set_clkdiv(&c, 1.0);
  pio_sm_init(m_pio, m_sm, 0, &c);
  pio_sm_set_enabled(m_pio, m_sm, true);



  // counter setup
  pulse_counter = 0;
  pulse_timestamp = _micros();
  // velocity calculation variables
  prev_Th = 0;
  pulse_per_second = 0;
  prev_pulse_counter = 0;
  prev_timestamp_us = _micros();

  // initial cpr = PPR
  // change it if the mode is quadrature
  if(quadrature == Quadrature::ON) cpr = 4*cpr;

  // we don't call Sensor::init() here because init is handled in Encoder class.
}