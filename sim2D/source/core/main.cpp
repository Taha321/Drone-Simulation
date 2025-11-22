#include <chrono>
#include <thread>
#include <stdio.h>
#include <stdlib.h>

#include "simulation.h"



using namespace DroneSim2D;

int main(int argc, char** args) {

    SimulationSettings settings;

    Simulation sim;
    sim.Initialize(settings);

    sim.Run();

    sim.Cleanup();

    return 0;
}
