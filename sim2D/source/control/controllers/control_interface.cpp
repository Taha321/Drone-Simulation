#include "control_interface.h"



namespace DroneSim2D {

void ControlInterface::SetValue(int64_t value) {
    _value = value > _max_adc ? _max_adc : (value < _min_adc ? _min_adc : value);
}
int64_t ControlInterface::GetValue() {
    return _value;
}

std::shared_ptr<ControlInterface> ControlInterface::CreateControlInterface() {
    return std::shared_ptr<ControlInterface>(new ControlInterface);
}

}