#pragma once
#include <memory>
#include <stdio.h>
#include <stdlib.h>
#include "physics/rigidbody.h"
#include "renderer.h"
#include "timeprofiler.h"
#include "actuators.h"
#include "sensors.h"
#include "controller.h"

namespace DroneSim2D {

class Simulation{
public:
    Simulation();
    virtual ~Simulation();

    void Initialize(const SimulationSettings& settings);
    void Cleanup();
    
    void Run();

private:
    void step();
    void render();

    bool handleInput();
    void handlDroneControl();
    void handleCameraControl();

private:
    std::vector<std::shared_ptr<ControlObject>> _control_objects;
    std::vector<std::shared_ptr<RenderedControlObject>> _rendered_control_objects;
    std::vector<std::shared_ptr<RigidBody>> _rigid_bodies;
    std::shared_ptr<Controller<NUM_DRONE_INPUTS,NUM_DRONE_OUTPUTS,1>> _controller;

    std::vector<RenderingFramework3D::Mesh> _meshes;
    RenderingFramework3D::Renderer _renderer;
    RenderingFramework3D::Window _window;
    RenderingFramework3D::Camera _maincamera;
    RenderingFramework3D::WorldObject _ground_plane;
    RenderingFramework3D::TimeProfiler _profiler;

    SimulationSettings _settings;

    unsigned _render_frame_counter;
    unsigned _render_interval_f;

    unsigned _phys_frame_counter;

    bool _fast_fwd;
    bool _step_mode;
    bool _step_next;

    static float _max_cam_rot_cosx;
};

}