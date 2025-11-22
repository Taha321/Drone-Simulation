#include "controller.h"


namespace DroneSim2D {

template <unsigned inputs, unsigned outputs, unsigned probesPerInput>
ControllerPID<inputs,outputs,probesPerInput>::ControllerPID(float updateInterval_s) 
    :
    Controller(updateInterval_s),
    _kp(0),
    _ki(0),
    _kd(0),
    _derr(0),
    _err(0),
    _ierr(0)
{}

template <unsigned inputs, unsigned outputs, unsigned probesPerInput>
void ControllerPID<inputs,outputs,probesPerInput>::SetKp(const MathUtil::Matrix<outputs,inputs>& kp) {
    _kp = kp;
}
template <unsigned inputs, unsigned outputs, unsigned probesPerInput>
bool ControllerPID<inputs,outputs,probesPerInput>::SetKp(unsigned row, unsigned column, float value) {
    if(row > inputs || column > outputs) {
        return false;
    }
    _kp(row, column) = value;
    return true;
}
template <unsigned inputs, unsigned outputs, unsigned probesPerInput>
void ControllerPID<inputs,outputs,probesPerInput>::SetKi(const MathUtil::Matrix<outputs,inputs>& ki) {
    _ki = ki;
}
template <unsigned inputs, unsigned outputs, unsigned probesPerInput>
bool ControllerPID<inputs,outputs,probesPerInput>::SetKi(unsigned row, unsigned column, float value) {
    if(row > inputs || column > outputs) {
        return false;
    }
    _ki(row, column) = value;
    return true;
}
template <unsigned inputs, unsigned outputs, unsigned probesPerInput>
void ControllerPID<inputs,outputs,probesPerInput>::SetKd(const MathUtil::Matrix<outputs,inputs>& kd) {
    _kd = kd;
}
template <unsigned inputs, unsigned outputs, unsigned probesPerInput>
bool ControllerPID<inputs,outputs,probesPerInput>::SetKd(unsigned row, unsigned column, float value) {
    if(row > inputs || column > outputs) {
        return false;
    }
    _kd(row, column) = value;
    return true;
}

template <unsigned inputs, unsigned outputs, unsigned probesPerInput>
void ControllerPID<inputs,outputs,probesPerInput>::update(const MathUtil::Vec<inputs>& inputs, MathUtil::Vec<outputs>& outputs) {
    _err = GetTargets() - inputs;
    _derr = (_err - _last_err) / GetUpdateInterval();
    _ierr += _err * GetUpdateInterval();
    _last_err = _err;

    //printf("inputs: ");
    //inputs.Print();
//
    //printf("targets: ");
    //GetTargets().Print();

    //_err.Print();

    outputs = _kp * _err + _ki * _ierr + _kd * _derr;
}

}