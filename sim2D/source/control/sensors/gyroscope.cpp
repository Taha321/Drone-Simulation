#include "sensors.h"


namespace DroneSim2D {

Gyroscope::Gyroscope(uint64_t maxADC, float max_rps,unsigned samplingRate_hz)
    :
    _probe_wx(ControlInterface::CreateControlInterface()),
    _probe_wy(ControlInterface::CreateControlInterface()),
    _probe_wz(ControlInterface::CreateControlInterface()),
    _sample_interval_s(1.0/samplingRate_hz),
    _time_elapsed_s(0),
    _max_adc((int64_t)maxADC),
    _max(max_rps)
{
    _probe_wx->SetValue(0);
    _probe_wx->SetMinADC(-_max_adc);
    _probe_wx->SetMaxADC(_max_adc);
    _probe_wx->SetMinFloat(-max_rps);
    _probe_wx->SetMaxFloat(max_rps);

    _probe_wy->SetValue(0);
    _probe_wy->SetMinADC(-_max_adc);
    _probe_wy->SetMaxADC(_max_adc);
    _probe_wy->SetMinFloat(-max_rps);
    _probe_wy->SetMaxFloat(max_rps);

    _probe_wz->SetValue(0);
    _probe_wz->SetMinADC(-_max_adc);
    _probe_wz->SetMaxADC(_max_adc);
    _probe_wz->SetMinFloat(-max_rps);
    _probe_wz->SetMaxFloat(max_rps);
}

const std::weak_ptr<ControlInterface> Gyroscope::GetProbeWx() const {
    return _probe_wx;
}

const std::weak_ptr<ControlInterface> Gyroscope::GetProbeWy() const {
    return _probe_wy;
}

const std::weak_ptr<ControlInterface> Gyroscope::GetProbeWz() const {
    return _probe_wz;
}

void Gyroscope::derivedStep(float timestep_s) {
    _time_elapsed_s += timestep_s;
    if(_time_elapsed_s >= _sample_interval_s) {
        _time_elapsed_s = 0;
        // update measurements
        if(auto host = _host.lock()) {
            float wz = host->GetAngularVelocity();

            int64_t wzADC = static_cast<int64_t>((wz/_max)*_max_adc);
            wzADC = wzADC > _max_adc ? _max_adc : (wzADC < -_max_adc ? -_max_adc : wzADC);

            // set probe values
            _probe_wx->SetValue(0);
            _probe_wy->SetValue(0);
            _probe_wz->SetValue(wzADC);

            //printf("Gyro Wz: %f rad/s, ADC: %lld\n", wz, wzADC);
        }
    }
}

}