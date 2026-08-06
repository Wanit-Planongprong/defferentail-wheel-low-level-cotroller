#include "INA226CUSTUM.h"


INA226CUSTUM::INA226CUSTUM(const uint8_t address, TwoWire *wire = &Wire)
    :_ina(address),
    _address(address),
    _wire(wire)
{}
INA226CUSTUM::~INA226CUSTUM(){}

bool INA226CUSTUM::begin(){
    _wire->begin();
    _wire->setClock(400000);
    if (!_ina.begin()){
        Serial.println("could not connect. Fix and Reboot");
        // while (1) delay(1000);
        return false;
    }
    Serial.println("INA226 connected!");
    

    // int r = _ina.setMaxCurrentShunt(50.0, 0.0015,false);
    // int r = _ina.setMaxCurrentShunt(30.0, 0.0025,false);
    // int r = _ina.configure(0.0015, 1.5258,2423.0);
    int r = _ina.configure(0.0015, 1.5258,2700.0);
    if (r != 0) {
        Serial.printf("Calibration FAILED, error code: 0x%04X\n", r);
        // 0x8000 = shuntVoltage too high (maxCurrent * shunt > 81.9mV)
        // 0x8001 = maxCurrent < 0.001A
    } else {
        Serial.println("Calibration OK");
    }
    _ina.setAverage(INA226_512_SAMPLES); 
    return true;
}

void INA226CUSTUM::update(){
    float v, i, p, vP, imaxabs, vshunt,current,c_lsb,cal;
    v = _ina.getBusVoltage();
    i = _ina.getCurrent();
    p = _ina.getPower();
    vP = getBatteryPercent();
    // imaxabs = _ina.getCurrent_uA();
    // vshunt = _ina.getShuntVoltage_mV();
    // //  current = vshunt / 0.0015;
    //  c_lsb = 50 / 2^15;
    //  cal = 0.00512/(c_lsb * 0.0015);
    //  current = (vshunt / 0.0015)*c_lsb;

    BatteryState::set(v, i, p, vP);
    // printf("V=%.3fV I=%.3fA P=%.3fW Batt%=%.3f iabs=%.3f\n",
    //               v, i, p, vP, imaxabs);
    // printf("vshunt: %.3f mV, cal: %.3f \n", 
    //     vshunt, current/1000);
}
float INA226CUSTUM::getBatteryPercent(){
    float voltage = _ina.getBusVoltage();
    float current = _ina.getCurrent();
   

    // Structure matching Voltage to SOC Capacity
    struct VoltageMap {
        float V;
        uint8_t P;
    };

    if (current < -0.2f){
        if (voltage >= 28.8f) return 100.0f;
        // Lower boundary floor
        if (voltage <= 25.2f) return 0.0f;

        // 8S LiFePO4 Charging Voltage Map for 29.2V Bulk Charger
        static const VoltageMap chargeLut[] = {
            {28.8f, 100}, // Top Absorption Zone (3.60V/cell+)
            {28.0f, 95},  // Upper Knee
            {27.6f, 85},  // Constant Current Bulk Phase
            {27.2f, 70},  // Mid-High Plateau
            {26.8f, 50},  // Nominal Center Plateau
            {26.0f, 25},  // Low Charge Zone
            {25.2f, 0}    // Start of Charge
        };

        const size_t cLutSize = sizeof(chargeLut) / sizeof(chargeLut[0]);

        for (size_t i = 0; i < cLutSize - 1; i++) {
            if (voltage >= chargeLut[i+1].V && voltage <= chargeLut[i].V) {
                float vHigh = chargeLut[i].V;
                float vLow = chargeLut[i+1].V;
                uint8_t pHigh = chargeLut[i].P;
                uint8_t pLow = chargeLut[i+1].P;
                return pLow + ((voltage - vLow) / (vHigh - vLow) * (pHigh - pLow));
            }
    }
    }

    if (voltage >= 27.2f) return 100.0f;
    if (voltage <= 24.0f) return 0.0f;

    static const VoltageMap dischargeLut[] = {
        {27.2f, 100},
        {26.8f, 90},
        {26.6f, 70},
        {26.4f, 50},
        {26.0f, 30},
        {25.6f, 20},
        {25.0f, 10},
        {24.0f, 0}
    };

    const size_t dLutSize = sizeof(dischargeLut) / sizeof(dischargeLut[0]);

    for (size_t i = 0; i < dLutSize - 1; i++) {
        if (voltage >= dischargeLut[i+1].V && voltage <= dischargeLut[i].V) {
            float vHigh = dischargeLut[i].V;
            float vLow = dischargeLut[i+1].V;
            uint8_t pHigh = dischargeLut[i].P;
            uint8_t pLow = dischargeLut[i+1].P;
            return pLow + ((voltage - vLow) / (vHigh - vLow) * (pHigh - pLow));
        }
    }

    // return 0;
}