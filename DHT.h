#ifndef MBED_DHT_H
#define MBED_DHT_H

#include "mbed.h"
#include <cmath>

// -------------------------------------------------
// Supported sensor types
// -------------------------------------------------
enum class DHTType {
    DHT11,
    DHT22
};

// -------------------------------------------------
// Error codes
// -------------------------------------------------
enum class DHTError {
    ERROR_NONE = 0,
    BUS_BUSY,
    ERROR_NOT_PRESENT,
    ERROR_SYNC_TIMEOUT,
    ERROR_DATA_TIMEOUT,
    ERROR_CHECKSUM,
    ERROR_NO_PATIENCE
};

// -------------------------------------------------
// Temperature scale
// -------------------------------------------------
enum class DHTScale {
    CELSIUS,
    FAHRENHEIT,
    KELVIN
};

class DHT {
public:
    DHT(PinName pin, DHTType type);
    ~DHT();

    DHTError readData();

    float ReadTemperature(DHTScale scale = DHTScale::CELSIUS) const;
    float ReadHumidity() const;

    float CalcdewPoint(float celsius, float humidity) const;
    float CalcdewPointFast(float celsius, float humidity) const;

private:
    PinName _pin;
    DHTType _type;

    uint8_t _data[5] = {0};

    float _lastTemperature = 0.0f;
    float _lastHumidity    = 0.0f;

    DHTError stall(DigitalInOut &io, int level, int max_time) const;

    float calcTemperature() const;
    float calcHumidity() const;
};

#endif
