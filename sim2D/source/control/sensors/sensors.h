#pragma once 
#include <memory>
#include "define.h"
#include "control_obj.h"
#include "control_interface.h"
#include "worldobj.h"
#include "matrix.h"
#include "timeprofiler.h"   


namespace DroneSim2D {

class Gyroscope : public ControlObject {
public:
    Gyroscope(uint64_t maxADC, float max_radps, unsigned samplingRate_hz=500);
    virtual ~Gyroscope() {}

    const std::weak_ptr<ControlInterface> GetProbeWx() const;
    const std::weak_ptr<ControlInterface> GetProbeWy() const;
    const std::weak_ptr<ControlInterface> GetProbeWz() const;

    virtual void derivedStep(float timestep_s) override;

private:
    std::shared_ptr<ControlInterface> _probe_wx;
    std::shared_ptr<ControlInterface> _probe_wy;
    std::shared_ptr<ControlInterface> _probe_wz;

    float _time_elapsed_s;
    float _sample_interval_s;

    float _max;
    int64_t _max_adc;
};

class Accelerometer : public ControlObject {
public:
    Accelerometer(uint64_t maxADC, float max_mps2, unsigned samplingRate_hz=500);
    virtual ~Accelerometer() {}

    const std::weak_ptr<ControlInterface> GetProbeAx() const;
    const std::weak_ptr<ControlInterface> GetProbeAy() const;
    const std::weak_ptr<ControlInterface> GetProbeAz() const;

    virtual void derivedStep(float timestep_s) override;

private:
    std::shared_ptr<ControlInterface> _probe_ax;
    std::shared_ptr<ControlInterface> _probe_ay;
    std::shared_ptr<ControlInterface> _probe_az;

    float _time_elapsed_s;
    float _sample_interval_s;

    float _max;
    int64_t _max_adc;

    MathUtil::Vec<2> _last_vel;
};

}