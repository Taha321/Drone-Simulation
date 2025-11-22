#include "matrix.h"
#include "actuators.h"

using namespace MathUtil;
using namespace RenderingFramework3D;

namespace DroneSim2D {

Thruster::Thruster(unsigned precision_bits, float max)
    :
    _control_value(ControlInterface::CreateControlInterface()),
    _max(max),
    _mask((1<<precision_bits)-1)
{
    _control_value->SetValue(0);
}
        
const std::weak_ptr<ControlInterface> Thruster::GetControl() const {
    return _control_value;
}

void Thruster::derivedStep(float timestep_s) {
    if(auto host = _host.lock()) {
        Vec<2> up({_rot_matrix(0,1), _rot_matrix(1,1)});
        float force = (_control_value->GetValue()&_mask)*_max/_mask;
        host->AddForce(force*up,_position);
    }
}

}