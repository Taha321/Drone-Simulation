#pragma once 
#include <memory>
#include "define.h"
#include "control_obj.h"
#include "worldobj.h"
#include "rigidbody.h"
#include "control_interface.h"

namespace DroneSim2D {

class Thruster :  public RenderedControlObject 
{
public:
    Thruster(unsigned precision_bits, float max);
    ~Thruster() {}
    
    const std::weak_ptr<ControlInterface> GetControl() const;

private:
    virtual void derivedStep(float timestep_s) override;

private:
    std::shared_ptr<ControlInterface> _control_value;

    float _max;
    unsigned _mask;
};

class Propeller :  public RenderedControlObject 
{
public:
    struct PropellerProperties {
        float J;
        float R;
        float Kt;
        float Ke;
        float b;
        float kT;
        float kQ;
    };

public:
    Propeller(int64_t maxADC, float maxV, const PropellerProperties& properties);
    ~Propeller() {}
    
    const std::weak_ptr<ControlInterface> GetControl() const;

private:
    virtual void derivedStep(float timestep_s) override;

private:
    std::shared_ptr<ControlInterface> _control_value;
    RenderingFramework3D::WorldObject _render_obj;

    float _max;
    int64_t _max_adc;

    float _w = 0.0f;
    float _dw_dt = 0.0f;

    float _force = 0.0f;

    PropellerProperties _properties;
};


}