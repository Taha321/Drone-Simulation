#pragma once
#include <vector>
#include <matrix.h>
#include "control_interface.h"
#include "control_obj.h"


namespace DroneSim2D {

template <unsigned inputs, unsigned probesPerInput>
class ControllerInputFilter {
public:
    void SetUpdateInterval(float updateInterval_s) { _update_interval_s = updateInterval_s; }
    virtual void Process(const std::weak_ptr<ControlInterface> probes[inputs][probesPerInput], MathUtil::Vec<inputs>& filterInput)=0;
protected:
    float _update_interval_s;
};


template <unsigned inputs>
class ControllerOutputFilter { 
public:
    void SetUpdateInterval(float updateInterval_s) { _update_interval_s = updateInterval_s; }
    virtual void Process(MathUtil::Vec<inputs>& filterInputs, const std::weak_ptr<ControlInterface> actuators[inputs])=0;
private:
    float _update_interval_s;
};


template <unsigned inputs, unsigned outputs, unsigned probesPerInput>
class Controller : public ControlObject{
public:
    Controller(float updateInterval_s);
    virtual ~Controller() = default;

    void SetUpdateInterval(float interval_s);

    bool SetTarget(unsigned idx, float target);
    void SetTarget(const MathUtil::Vec<inputs>& target);

    bool ConnectActuator(unsigned output, const std::weak_ptr<ControlInterface>& ifce);
    bool ConnectProbe(unsigned input, unsigned idx, const std::weak_ptr<ControlInterface>& ifce);
    
    void AttachInputFilter(const std::shared_ptr<ControllerInputFilter<inputs, probesPerInput>>& filter);
    void AttachOutputFilter(const std::shared_ptr<ControllerOutputFilter<outputs>>& filter);

protected:
    virtual void derivedStep(float timestep_s) final;
    virtual void update(const MathUtil::Vec<inputs>& inputs, MathUtil::Vec<outputs>& outputs)=0;

    float GetUpdateInterval();
    const MathUtil::Vec<inputs>& GetTargets() const;

private:
    std::weak_ptr<ControlInterface> _actuators[outputs];
    std::weak_ptr<ControlInterface> _probes[inputs][probesPerInput];

    MathUtil::Vec<inputs> _inputs;
    MathUtil::Vec<outputs> _outputs;

    MathUtil::Vec<inputs> _targets;

    float _time_elapsed_s = 0.0f;
    float _update_interval_s;

    std::shared_ptr<ControllerInputFilter<inputs, probesPerInput>> _input_filter;
    std::shared_ptr<ControllerOutputFilter<outputs>> _output_filter;
};

template <unsigned inputs, unsigned outputs, unsigned probesPerInput>
class ControllerPID : public Controller<inputs, outputs, probesPerInput> {

public:
    ControllerPID(float updateInterval_s=0.005);
    virtual ~ControllerPID() = default;

    void SetKp(const MathUtil::Matrix<outputs,inputs>& kp);
    bool SetKp(unsigned row, unsigned column, float value);

    void SetKi(const MathUtil::Matrix<outputs,inputs>& ki);
    bool SetKi(unsigned row, unsigned column, float value);

    void SetKd(const MathUtil::Matrix<outputs,inputs>& kd);
    bool SetKd(unsigned row, unsigned column, float value);

protected:
    virtual void update(const MathUtil::Vec<inputs>& inputs, MathUtil::Vec<outputs>& outputs) final;

private:
    MathUtil::Matrix<outputs, inputs> _kp;
    MathUtil::Matrix<outputs, inputs> _ki;
    MathUtil::Matrix<outputs, inputs> _kd;
    
    MathUtil::Vec<inputs> _err;
    MathUtil::Vec<inputs> _derr;
    MathUtil::Vec<inputs> _ierr;
    MathUtil::Vec<inputs> _last_err;

    //float _derr;
    //float _err;
    //float _interr;
//
    //float _vel;
};

}

#include "controller.tpp"
#include "controller_pid.tpp"