#include "battery.h"
#include "hardware_configs.h"
#include "software_configs.h"

static float smoothed_v = 0.0f;
static uint32_t prev_ms = 0;

// Average several raw readings to beat down ADC noise
static float read_pack_voltage(){
    uint32_t sum = 0;
    for(int i = 0; i < BATTERY_SAMPLES; i++){
        sum += analogRead(BATTERY_PIN);
    }
    float adc_v = (sum / (float)BATTERY_SAMPLES) * BATTERY_ADC_REF_V / 4095.0f;
    return adc_v * BATTERY_DIVIDER_RATIO * BATTERY_CALIBRATION;
}

void battery_init(){
    analogReadResolution(12);
    smoothed_v = read_pack_voltage();   // start from a real reading, not 0
    prev_ms = millis();
}

void battery_update(){
    uint32_t now = millis();
    float dt = (now - prev_ms) * 1e-3f;
    prev_ms = now;

    // Low-pass filter (time constant BATTERY_FILTER_S) so the reading doesn't
    // jump around with motor load
    float alpha = dt / (BATTERY_FILTER_S + dt);
    smoothed_v += alpha * (read_pack_voltage() - smoothed_v);
}

float battery_voltage(){
    return smoothed_v;
}

float battery_percent(){
    // Resting LiPo voltage per cell -> state of charge (approximate curve)
    static const float cell_v[]  = {3.30f, 3.50f, 3.60f, 3.70f, 3.75f, 3.80f, 3.85f, 3.95f, 4.05f, 4.20f};
    static const float percent[] = {0.0f,  5.0f,  10.0f, 20.0f, 35.0f, 50.0f, 60.0f, 75.0f, 90.0f, 100.0f};
    const int n = sizeof(cell_v) / sizeof(cell_v[0]);

    float v = smoothed_v / BATTERY_CELLS;
    if(v <= cell_v[0]) return 0.0f;
    if(v >= cell_v[n - 1]) return 100.0f;
    for(int i = 1; i < n; i++){
        if(v < cell_v[i]){
            float t = (v - cell_v[i - 1]) / (cell_v[i] - cell_v[i - 1]);
            return percent[i - 1] + t * (percent[i] - percent[i - 1]);
        }
    }
    return 100.0f;
}

bool battery_low(){
    return smoothed_v < BATTERY_LOW_V;
}
