#include "filters.h"

namespace DroneSim2D {

DroneControllerInputFilter::DroneControllerInputFilter() :
    _last(0)
{}

void DroneControllerInputFilter::Process(const std::weak_ptr<ControlInterface> probes[NUM_DRONE_INPUTS][1], MathUtil::Vec<NUM_DRONE_INPUTS>& filterOutput) {
    for(int i=0; i < NUM_DRONE_INPUTS; i++) {
        if(auto probe = probes[i][0].lock()) {
            _last(i) += ((float)probe->GetValue() / probe->GetMaxADC() * probe->GetMaxFloat()) * _update_interval_s;
        }
    }
    filterOutput = _last;
    float rotVel = (float)probes[0][0].lock()->GetValue() / probes[0][0].lock()->GetMaxADC() * probes[0][0].lock()->GetMaxFloat();
}

DroneControllerOutputFilter::DroneControllerOutputFilter() {}

void DroneControllerOutputFilter::Process(MathUtil::Vec<NUM_DRONE_OUTPUTS>& filterInputs, const std::weak_ptr<ControlInterface> actuators[NUM_DRONE_OUTPUTS]) {
    for(int i=0; i < NUM_DRONE_OUTPUTS; i++) {
        if(auto actuator = actuators[i].lock()) {
            int64_t outADC = (int64_t)(filterInputs(i) / actuator->GetMaxFloat() * actuator->GetMaxADC());
            actuator->SetValue(outADC);
        }
    }
}


};