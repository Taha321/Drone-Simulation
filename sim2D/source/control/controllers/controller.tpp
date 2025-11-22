#include "controller.h"


namespace DroneSim2D {

template <unsigned inputs, unsigned outputs, unsigned probesPerInput>
Controller<inputs, outputs, probesPerInput>::Controller(float updateInterval_s)
    :
    _update_interval_s(updateInterval_s),
    _targets(0)
{}

template <unsigned inputs, unsigned outputs, unsigned probesPerInput>
void Controller<inputs, outputs, probesPerInput>::SetUpdateInterval(float interval_s) {
    _update_interval_s = interval_s;
}


template <unsigned inputs, unsigned outputs, unsigned probesPerInput>
void Controller<inputs, outputs, probesPerInput>::SetTarget(const MathUtil::Vec<inputs>& target) {
    _targets = target;
}
template <unsigned inputs, unsigned outputs, unsigned probesPerInput>
bool Controller<inputs, outputs, probesPerInput>::SetTarget(unsigned idx, float target) {
    if(idx >= inputs) {
        return false;
    }

    _targets(idx) = target;
    return true;
}

template <unsigned inputs, unsigned outputs, unsigned probesPerInput>
bool Controller<inputs, outputs, probesPerInput>::ConnectActuator(unsigned idx, const std::weak_ptr<ControlInterface>& ifce) {
    if(idx >= outputs) {
        return false;
    }

    _actuators[idx] = ifce;
    return true;
}

template <unsigned inputs, unsigned outputs, unsigned probesPerInput>
bool Controller<inputs, outputs, probesPerInput>::ConnectProbe(unsigned input, unsigned idx, const std::weak_ptr<ControlInterface>& ifce) {
    if(input >= inputs) {
        return false;
    }
    if(idx >= probesPerInput) {
        return false;
    }

    _probes[input][idx] = ifce;
    return true;
}
template <unsigned inputs, unsigned outputs, unsigned probesPerInput>
void Controller<inputs, outputs, probesPerInput>::AttachInputFilter(const std::shared_ptr<ControllerInputFilter<inputs, probesPerInput>>& filter) {
    _input_filter = filter;
    _input_filter->SetUpdateInterval(_update_interval_s);
}

template <unsigned inputs, unsigned outputs, unsigned probesPerInput>
void Controller<inputs, outputs, probesPerInput>::AttachOutputFilter(const std::shared_ptr<ControllerOutputFilter<outputs>>& filter) {
    _output_filter = filter;
    _output_filter->SetUpdateInterval(_update_interval_s);
}

template <unsigned inputs, unsigned outputs, unsigned probesPerInput>
void Controller<inputs, outputs, probesPerInput>::derivedStep(float timestep_s) {
    _time_elapsed_s += timestep_s;
    if(_time_elapsed_s >= _update_interval_s) {
        _time_elapsed_s = 0.0f;

        if(_input_filter) {
            _input_filter->Process(_probes, _inputs);
        } 

        update(_inputs, _outputs);

        if(_output_filter) {
            _output_filter->Process(_outputs, _actuators);
        } 
    }   
}

template <unsigned inputs, unsigned outputs, unsigned probesPerInput>
float Controller<inputs,outputs, probesPerInput>::GetUpdateInterval() {
    return _update_interval_s;
}
template <unsigned inputs, unsigned outputs, unsigned probesPerInput>
const MathUtil::Vec<inputs>& Controller<inputs,outputs, probesPerInput>::GetTargets() const {
    return _targets;
}

}