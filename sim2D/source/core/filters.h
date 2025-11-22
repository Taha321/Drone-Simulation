#pragma once
#include "define.h"
#include "controller.h"

namespace DroneSim2D {

class DroneControllerInputFilter : public ControllerInputFilter<NUM_DRONE_INPUTS,1> {
public:
    DroneControllerInputFilter();
    virtual ~DroneControllerInputFilter() {}

    virtual void Process(const std::weak_ptr<ControlInterface> probes[NUM_DRONE_INPUTS][1], MathUtil::Vec<NUM_DRONE_INPUTS>& filterOutput);

private:
    MathUtil::Vec<NUM_DRONE_INPUTS> _last; 
};

class DroneControllerOutputFilter : public ControllerOutputFilter<NUM_DRONE_OUTPUTS> {
public:
    DroneControllerOutputFilter();
    virtual ~DroneControllerOutputFilter() {}

    virtual void Process(MathUtil::Vec<NUM_DRONE_OUTPUTS>&filterInputs, const std::weak_ptr<ControlInterface> actuators[NUM_DRONE_OUTPUTS]);

};

}