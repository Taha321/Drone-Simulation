#include <thread>
#include "util.h"
#include "simulation.h"
#include "sensors.h"
#include "filters.h"
#include "controller.h"

using namespace MathUtil;
using namespace RenderingFramework3D;

namespace DroneSim2D {

    float Simulation::_max_cam_rot_cosx = std::cos(PI/2);

    Simulation::Simulation()
        :
        _maincamera({0,0,0,0})
    {}
    Simulation::~Simulation() {}

    void Simulation::Initialize(const SimulationSettings& settings) {

        _step_mode = false;
        _step_next = false;
        _settings = settings;
        _render_frame_counter = 0;
        _render_interval_f = settings.renderTimeStep_s / settings.physTimeStep_s;

        _maincamera.SetViewPort({0,0,_settings.screenWidth, _settings.screenHeight});
        _maincamera.SetProjectionMode(ProjectionMode::PROJ_MODE_ISOMETRIC);

        _window.Initialize(_settings.fullscreen, _settings.screenWidth, _settings.screenHeight, "Drone Simulation 2D");
        _renderer.Initialize(_window);
        
        _window.SetMouseVisibility(true);

    //  set default global uniform shader inputs including directional and ambient lights
        _renderer.SetLightDirection(Vec<3>({0,0,-1}));
        _renderer.SetLightColour(Vec<4>({1,1,1,1}));
        _renderer.SetLightIntensity(0.2);
        _renderer.SetAmbientLightIntensity(0.06);

    //  Create Camera
        _maincamera.Move(Vec<3>({0, 2.0f * metersToWorldUnits, -400}));

    //  Cube Mesh for rigidbodies
        Mesh quad = Mesh::Quad(_renderer);
        quad.LoadMesh();
        _meshes.push_back(quad);

        _ground_plane.SetMesh(quad);
        _ground_plane.SetScale(100.0f * metersToWorldUnits, 0.5f * metersToWorldUnits, 1);
        _ground_plane.SetPosition(Vec<3>({0, (_settings.groundLevel_m - 0.25f) * metersToWorldUnits, BACKPLANE_Z}));
        _ground_plane.GetMaterial().colour = Vec<4>({0.2f,0.8f,0.2f,1.0f});

        float droneHeight = 0.05f;
        float droneWidth = 0.5f;

        _rigid_bodies.push_back(std::make_shared<RigidBodyRect>(quad, 0.6f, droneWidth, droneHeight));
        _rigid_bodies[0]->SetPosition(Vec<2> ({0.0f,2.0f}));
        _rigid_bodies[0]->GetRenderObject().GetMaterial().colour = Vec<4>({1.0f,1.0f,1.0f,1.0f});
        _rigid_bodies[0]->GetRenderObject().GetMaterial().specularConstant = 1;
        _rigid_bodies[0]->GetRenderObject().GetMaterial().shininess = 10;

        //_rigid_bodies[0]->SetAngularPosition(0.2f);
        //_rigid_bodies[0]->SetAngularVelocity(0.9f);

        Propeller::PropellerProperties properties;
        properties.J = 2e-5f;
        properties.R = 0.05f;
        properties.Kt = 0.0045f;
        properties.Ke = 0.0045f;
        properties.b = 2e-6f;
        properties.kQ = 2.5e-7f;
        properties.kT = 4e-5f;
        
        auto propellerRight = std::make_shared<Propeller>(0xffff/2, 5.0f, properties);
        propellerRight->SetMesh(quad);
        propellerRight->SetColour(Vec<4>({1.0f,0.0f,0.0f,1.0f}));
        propellerRight->SetSize(0.02,0.02);
        propellerRight->SetLocalPosition(Vec<2>({droneWidth/2.0f-0.01f, droneHeight/2.0f+0.01f}));
        propellerRight->AttachRigidBody(_rigid_bodies[0]);
        propellerRight->GetControl().lock()->SetValue(0);

        _control_objects.push_back(propellerRight);
        _rendered_control_objects.push_back(propellerRight);
        
        auto propellerLeft = std::make_shared<Propeller>(0xffff/2, 5.0f, properties);
        propellerLeft->SetMesh(quad);
        propellerLeft->SetColour(Vec<4>({1.0f,0.0f,0.0f,1.0f}));
        propellerLeft->SetSize(0.02,0.02);
        propellerLeft->SetLocalPosition(Vec<2>({-droneWidth/2.0f+0.01f, droneHeight/2.0f+0.01f}));
        propellerLeft->AttachRigidBody(_rigid_bodies[0]);
        propellerLeft->GetControl().lock()->SetValue(0);

        _control_objects.push_back(propellerLeft);
        _rendered_control_objects.push_back(propellerLeft);

        auto gyro = std::make_shared<Gyroscope>(0xffff, 9.0f);
        gyro->AttachRigidBody(_rigid_bodies[0]);
        _control_objects.push_back(gyro);

        auto accel = std::make_shared<Accelerometer>(0xffff, 20.0f);
        accel->AttachRigidBody(_rigid_bodies[0]);
        _control_objects.push_back(accel);

        auto inputFilter = std::make_shared<DroneControllerInputFilter>();
        auto outputFilter = std::make_shared<DroneControllerOutputFilter>();

        auto pidController = std::make_shared<ControllerPID<NUM_DRONE_INPUTS,NUM_DRONE_OUTPUTS,1>>();

        auto kp = Matrix<NUM_DRONE_OUTPUTS, NUM_DRONE_INPUTS>(
                                    {-8.0f,20.0f,9.0f,
                                      8.0f,20.0f,-9.0f });
        auto ki = Matrix<NUM_DRONE_OUTPUTS, NUM_DRONE_INPUTS>(
                                    {-15.0f,15.0f,15.0f,
                                      15.0f,15.0f,-15.0f });
        auto kd = Matrix<NUM_DRONE_OUTPUTS, NUM_DRONE_INPUTS>(
                                    {-1.0f,1.0f,0.1f,
                                      1.0f,1.0f,-0.1f });


        pidController->SetKp(kp);
        pidController->SetKi(ki);
        pidController->SetKd(kd);
        pidController->ConnectActuator(0, propellerLeft->GetControl());
        pidController->ConnectActuator(1, propellerRight->GetControl());
        pidController->ConnectProbe(0, 0, gyro->GetProbeWz());
        pidController->ConnectProbe(1, 0, accel->GetProbeAy());
        pidController->ConnectProbe(2, 0, accel->GetProbeAx());
        pidController->AttachInputFilter(inputFilter);
        pidController->AttachOutputFilter(outputFilter);

        _controller = pidController;
        _control_objects.push_back(_controller);
    }

    void Simulation::Cleanup() {
        _renderer.Cleanup();
        _window.Cleanup();
    }

    void Simulation::Run() {
        while (true) {

        //  process inputs
            if(handleInput()==false) {
                return;
            }

        //  physics stepping
            _phys_frame_counter %= _settings.simSlowFactor;
            if(_step_mode) {
                if(_step_next) {
                    step();
                    _step_next = false;
                }
            } else if(_phys_frame_counter==0) {
                step();
            }
            _phys_frame_counter++;

        //  rendering
            _render_frame_counter %= _render_interval_f;
            if(_render_frame_counter == 0 && _fast_fwd==false) {
                render();
            }
            _render_frame_counter++;

            static unsigned frameCounter=0;
            frameCounter %= _settings.loggerInterval_f;
            if (frameCounter == 0) {
                _profiler.Check("Frame Time", _settings.loggerInterval_f);
                _profiler.Start();
            }
            frameCounter++;

        //  limit CPU usage
            if(_fast_fwd == false) preciseSleep(_settings.physTimeStep_s);
        }
    }

    void Simulation::step() {
        for(const auto& obj : _rigid_bodies) {
            obj->AddForce(_settings.gravity_mps2 * obj->GetMass() * Vec<2>({0,-1}), obj->GetPosition());
            obj->Step(_settings.physTimeStep_s);
            
            if(obj->GetPosition()(1) < _settings.groundLevel_m) {
                Vec<2> vel = obj->GetVelocity();
                vel(1) = -vel(1)*_settings.groundBounceDamping;
                obj->SetVelocity(vel);
                obj->SetPosition(Vec<2>({obj->GetPosition()(0), _settings.groundLevel_m}));
            }

            float screenWidth_m = _settings.screenWidth/10/metersToWorldUnits;
            float screenHeight_m = _settings.screenHeight/10/metersToWorldUnits;
            auto pos = obj->GetPosition();

            if(pos(0) > screenWidth_m/2) {
                pos(0) = -screenWidth_m/2;
                obj->SetPosition(pos);
            } else if (pos(0) < -screenWidth_m/2) {
                pos(0) = screenWidth_m/2;
                obj->SetPosition(pos);
            }
        }
        for(const auto& obj : _control_objects) {
            obj->Step(_settings.physTimeStep_s);
        }
    }

    void Simulation::render() {
        for(const auto& obj : _rigid_bodies) {
            obj->Render(_renderer,_maincamera);
        }
        for(const auto& obj : _rendered_control_objects) {
            obj->Render(_renderer, _maincamera);
        }     
        _renderer.DrawObject(_ground_plane, _maincamera); 
        _renderer.PresentFrame();
    }

    bool Simulation::handleInput() {

        handleCameraControl();
        handlDroneControl();
        
        if (_window.IsKeyPressed(Window::KEY_F)) {
            _fast_fwd = true;
        }

        if(_window.CheckKeyPressEvent(Window::KEY_M)) {
            _step_mode = !_step_mode;
        }
        if(_window.CheckKeyPressEvent(Window::KEY_N)) {
            _step_next = true;
        }

        if(_window.CheckExit()) {
            return false;
        }

        return true;
    }

    void Simulation::handlDroneControl() {
        if(_controller == nullptr) return;
       // std::shared_ptr<Propeller> propellerRight = std::dynamic_pointer_cast<Propeller>(_rendered_control_objects[0]);
       // std::shared_ptr<Propeller> propellerLeft = std::dynamic_pointer_cast<Propeller>(_rendered_control_objects[1]);
        
        float speed = 0.5f;

       if(_window.IsKeyPressed(Window::KEY_UP)) {
            _controller->SetTarget(1,speed);
         //int64_t val = propellerRight->GetControl().lock()->GetValue()+50;
            //propellerRight->GetControl().lock()->SetValue(val);
            //propellerLeft->GetControl().lock()->SetValue(val);
            //printf("Propeller Value: %llu\n", propellerRight->GetControl().lock()->GetValue());
        } else if (_window.IsKeyPressed(Window::KEY_DOWN)) {
            
            _controller->SetTarget(1, -speed);
            //int64_t val = propellerRight->GetControl().lock()->GetValue()-50;
            //propellerRight->GetControl().lock()->SetValue(val);
            //propellerLeft->GetControl().lock()->SetValue(val);
            //printf("Propeller Value: %llu\n", propellerRight->GetControl().lock()->GetValue());
        } else {
            _controller->SetTarget(1, 0.0f);
        }
        if(_window.IsKeyPressed(Window::KEY_RIGHT)) {
            _controller->SetTarget(2,speed);

        } else if (_window.IsKeyPressed(Window::KEY_LEFT)) {
            
            _controller->SetTarget(2, -speed);
        } else {
            _controller->SetTarget(2, 0.0f);
        }

        
    }
    
    void Simulation::handleCameraControl() {
        
        static bool pointerMode=true;
        _fast_fwd = false;
        _window.Update();

        auto disp = _window.GetMouseDisplacement();
        if (_window.IsResized()) {
            _maincamera.SetViewPort({ 0,0,_window.GetWidth(), _window.GetHeight() });
        }

        float scale = 0.01;
        if (_window.CheckKeyPressEvent(Window::KEY_LCTRL)) {
            pointerMode = !pointerMode;
            _window.SetMouseVisibility(pointerMode);
        }
/*        
        scale = 0.1;
        if (_window.IsKeyPressed(Window::KEY_W)) {
            _maincamera.Move(scale * _maincamera.GetCameraAxisY());
        }
        if (_window.IsKeyPressed(Window::KEY_S)) {
            _maincamera.Move(-scale * _maincamera.GetCameraAxisY());
        }
        if (_window.IsKeyPressed(Window::KEY_A)) {
            _maincamera.Move(-scale * _maincamera.GetCameraAxisX());
        }
        if (_window.IsKeyPressed(Window::KEY_D)) {
            _maincamera.Move(scale * _maincamera.GetCameraAxisX());
        }
*/
    }
}