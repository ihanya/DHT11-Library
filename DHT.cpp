#include "DHT.h"

#define DHT_BITS 40

DHT::DHT(PinName pin, DHTType type)
    : _pin(pin), _type(type) {}

DHT::~DHT() = default;

// -------------------------------------------------
// Stall until pin changes level or timeout
// -------------------------------------------------
DHTError DHT::stall(DigitalInOut &io, int level, int max_time) const {
    int count = 0;
    while (io.read() == level) {
        if (count++ > max_time) {
            return DHTError::ERROR_NO_PATIENCE;
        }
        wait_us(1);
    }
    return DHTError::ERROR_NONE;
}

// -------------------------------------------------
// Read raw data from sensor
// -------------------------------------------------
DHTError DHT::readData() {
    DigitalInOut io(_pin);

    uint32_t bits[DHT_BITS] = {0};

    // Bus idle check
    if (stall(io, 0, 250) != DHTError::ERROR_NONE)
        return DHTError::BUS_BUSY;

    // Start signal
    io.output();
    io = 0;
    ThisThread::sleep_for(18ms);
    io = 1;
    wait_us(30);
    io.input();

    // Sensor response
    if (stall(io, 1, 100) != DHTError::ERROR_NONE)
        return DHTError::ERROR_NOT_PRESENT;

    if (stall(io, 0, 100) != DHTError::ERROR_NONE)
        return DHTError::ERROR_SYNC_TIMEOUT;

    if (stall(io, 1, 100) != DHTError::ERROR_NONE)
        return DHTError::ERROR_NO_PATIENCE;

    // Read 40 bits
    for (int i = 0; i < 5; i++) {
        for (int j = 0; j < 8; j++) {

            if (stall(io, 0, 75) != DHTError::ERROR_NONE)
                return DHTError::ERROR_DATA_TIMEOUT;

            wait_us(40);
            bits[i * 8 + j] = io.read();

            if (stall(io, 1, 50) != DHTError::ERROR_NONE)
                return DHTError::ERROR_DATA_TIMEOUT;
        }
    }

    // Assemble bytes
    for (int i = 0; i < 5; i++) {
        _data[i] = 0;
        for (int j = 0; j < 8; j++) {
            if (bits[i * 8 + j]) {
                _data[i] |= (1 << (7 - j));
            }
        }
    }

    // Checksum
    uint8_t checksum = _data[0] + _data[1] + _data[2] + _data[3];
    if (_data[4] != checksum)
        return DHTError::ERROR_CHECKSUM;

    _lastTemperature = calcTemperature();
    _lastHumidity    = calcHumidity();

    return DHTError::ERROR_NONE;
}

// -------------------------------------------------
// Temperature calculation
// -------------------------------------------------
float DHT::calcTemperature() const {
    if (_type == DHTType::DHT11) {
        return static_cast<float>(_data[2]);
    }

    int value = ((_data[2] & 0x7F) << 8) | _data[3];
    float temp = value / 10.0f;
    if (_data[2] & 0x80)
        temp = -temp;

    return temp;
}

// -------------------------------------------------
// Humidity calculation
// -------------------------------------------------
float DHT::calcHumidity() const {
    if (_type == DHTType::DHT11) {
        return static_cast<float>(_data[0]);
    }

    int value = (_data[0] << 8) | _data[1];
    return value / 10.0f;
}

// -------------------------------------------------
// Public accessors
// -------------------------------------------------
float DHT::ReadTemperature(DHTScale scale) const {
    if (scale == DHTScale::FAHRENHEIT)
        return (_lastTemperature * 9.0f / 5.0f) + 32.0f;
    if (scale == DHTScale::KELVIN)
        return _lastTemperature + 273.15f;
    return _lastTemperature;
}

float DHT::ReadHumidity() const {
    return _lastHumidity;
}

// -------------------------------------------------
// Dew point calculations
// -------------------------------------------------
float DHT::CalcdewPoint(float celsius, float humidity) const {
    float a = 17.27f;
    float b = 237.7f;
    float alpha = ((a * celsius) / (b + celsius)) + log(humidity / 100.0f);
    return (b * alpha) / (a - alpha);
}

float DHT::CalcdewPointFast(float celsius, float humidity) const {
    return CalcdewPoint(celsius, humidity);
}
