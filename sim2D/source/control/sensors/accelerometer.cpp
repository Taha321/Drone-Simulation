#include "sensors.h"

using namespace MathUtil;

namespace DroneSim2D {

Accelerometer::Accelerometer(uint64_t maxADC, float max_mps2,unsigned samplingRate_hz)
    :
    _probe_ax(ControlInterface::CreateControlInterface()),
    _probe_ay(ControlInterface::CreateControlInterface()),
    _probe_az(ControlInterface::CreateControlInterface()),
    _sample_interval_s(1.0/samplingRate_hz),
    _time_elapsed_s(0),
    _max_adc((int64_t)maxADC),
    _max(max_mps2),
    _last_vel(0)
{
    _probe_ax->SetValue(0);
    _probe_ax->SetMinADC(-_max_adc);
    _probe_ax->SetMaxADC(_max_adc);
    _probe_ax->SetMinFloat(-max_mps2);
    _probe_ax->SetMaxFloat(max_mps2);

    _probe_ay->SetValue(0);
    _probe_ay->SetMinADC(-_max_adc);
    _probe_ay->SetMaxADC(_max_adc);
    _probe_ay->SetMinFloat(-max_mps2);
    _probe_ay->SetMaxFloat(max_mps2);

    _probe_az->SetValue(0);
    _probe_az->SetMinADC(-_max_adc);
    _probe_az->SetMaxADC(_max_adc);
    _probe_az->SetMinFloat(-max_mps2);
    _probe_az->SetMaxFloat(max_mps2);
}

const std::weak_ptr<ControlInterface> Accelerometer::GetProbeAx() const {
    return _probe_ax;
}

const std::weak_ptr<ControlInterface> Accelerometer::GetProbeAy() const {
    return _probe_ay;
}

const std::weak_ptr<ControlInterface> Accelerometer::GetProbeAz() const {
    return _probe_az;
}

void Accelerometer::derivedStep(float timestep_s) {
    _time_elapsed_s += timestep_s;
    if(_time_elapsed_s >= _sample_interval_s) {
        _time_elapsed_s = 0;
        // update measurements
        if(auto host = _host.lock()) {
            Vec<2> a = (host->GetVelocity() - _last_vel) / _sample_interval_s;
            _last_vel = host->GetVelocity();

            int64_t axADC = static_cast<int64_t>((a(0)/_max)*_max_adc);
            axADC = axADC > _max_adc ? _max_adc : (axADC < -_max_adc ? -_max_adc : axADC);

            int64_t ayADC = static_cast<int64_t>((a(1)/_max)*_max_adc);
            ayADC = ayADC > _max_adc ? _max_adc : (ayADC < -_max_adc ? -_max_adc : ayADC);

            // set probe values
            _probe_ax->SetValue(axADC);
            _probe_ay->SetValue(ayADC);
            _probe_az->SetValue(0);

            //printf("vel %f, Acc Ax: %f m/s2, ADC: %lld\n",_last_vel(0), a(0), axADC);
            //printf("vel %f, Acc Ay: %f m/s2, ADC: %lld\n",_last_vel(1), a(1), ayADC);
        }
    }
}

}