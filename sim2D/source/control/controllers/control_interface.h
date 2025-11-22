#pragma once
#include <stdint.h>
#include <memory>


namespace DroneSim2D {

class ControlInterface 
{
public:
    void SetValue(int64_t value);
    int64_t GetValue();

    void SetMinADC(int64_t min) { _min_adc = min; }
    void SetMaxADC(int64_t max) { _max_adc = max; }

    void SetMinFloat(float min) { _min = min; }
    void SetMaxFloat(float max) { _max = max; }

    int64_t GetMinADC() { return _min_adc; }
    int64_t GetMaxADC() { return _max_adc; }

    float GetMinFloat() { return _min; }
    float GetMaxFloat() { return _max; }

    static std::shared_ptr<ControlInterface> CreateControlInterface();

private:
    ControlInterface()=default;

private:
    int64_t _value;
    int64_t _min_adc;
    int64_t _max_adc;

    float _min;
    float _max;
};

}