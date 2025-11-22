#include "matrix.h"
#include "actuators.h"

using namespace MathUtil;
using namespace RenderingFramework3D;

namespace DroneSim2D {

Propeller::Propeller(int64_t maxADC, float max, const PropellerProperties& properties)
    :
    _control_value(ControlInterface::CreateControlInterface()),
    _max(max),
    _max_adc((maxADC)-1),
    _properties(properties)
{
    _control_value->SetValue(0);
    _control_value->SetMinADC(0);
    _control_value->SetMaxADC(_max_adc);
    _control_value->SetMinFloat(0);
    _control_value->SetMaxFloat(_max);
}
        
const std::weak_ptr<ControlInterface> Propeller::GetControl() const {
    return _control_value;
}

void Propeller::derivedStep(float timestep_s) {
    if(auto host = _host.lock()) {
        float J = _properties.J;
        float R = _properties.R;
        float Kt = _properties.Kt;
        float Ke = _properties.Ke;
        float b = _properties.b;
        float kT = _properties.kT;
        float kQ = _properties.kQ;

        //printf("j: %f, r: %f, kt: %f, ke: %f, b: %f, ct: %f, cq: %f\n", j, r, kt, ke, b, ct, cq);

        float v = (_control_value->GetValue())*_max/_max_adc;
        v = std::max(0.0f, v);
        
        _dw_dt = (Kt*v/R - (b + (Ke*Kt)/R)*_w - kQ*_w*_w)/J;
        _w += _dw_dt * timestep_s;
        _force = kT*_w*_w;
        //printf("f %f, _w %f _dw_dt %f, v %f\n", _force, _w, _dw_dt, v);
        
        Vec<2> up({_rot_matrix(0,1), _rot_matrix(1,1)});

        auto force = _force * up;
        host->AddForce(force,_position);
    }
}

}