#pragma once

#define BACKPLANE_Z -0.0f
#define NUM_DRONE_INPUTS 3
#define NUM_DRONE_OUTPUTS 2

namespace DroneSim2D {

static float metersToWorldUnits = 30.0f;

struct SimulationSettings {
    float physTimeStep_s = 0.001f;
    unsigned simSlowFactor = 1;
    float renderTimeStep_s = 0.017f;
    unsigned loggerInterval_f=1000;
    unsigned screenWidth = 1080;
    unsigned screenHeight = 720;
    float gravity_mps2 = 9.81f;
    float groundBounceDamping = 0.3f;
    float groundLevel_m = 1.0f;
    bool fullscreen = false;
};

}