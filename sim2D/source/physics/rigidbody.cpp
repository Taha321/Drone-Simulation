#include <cmath>
#include <limits>
#include "rigidbody.h"

using namespace MathUtil;
using namespace RenderingFramework3D;

namespace DroneSim2D {

RigidBody::RigidBody(RenderingFramework3D::Mesh& mesh)
    :
    _render_data(mesh),
    _position(0),
    _velocity(0),
    _angular_position(0),
    _momentum(0),
    _angular_velocity(0),
    _angular_momentum(0),
    _rot_energy(0),
    _mass(50),
    _rot_inertia(50),
    _rot_matrix(GetIdentity<2>()),
    _net_force(0),
    _net_torque(0)
{}

RigidBody::RigidBody(RenderingFramework3D::Mesh& mesh, float mass, float rotInertia)
    :
    _render_data(mesh),   
    _position(0),
    _velocity(0),
    _angular_position(0),
    _momentum(0),
    _angular_velocity(0),
    _angular_momentum(0),
    _rot_energy(0),
    _mass(mass),
    _rot_inertia(rotInertia),
    _rot_matrix(GetIdentity<2>()),
    _net_force(0),
    _net_torque(0)
{}

float RigidBody::GetMass() const { return _mass; }
float RigidBody::GetRotationalInertia() const { return _rot_inertia; }

const Vec<2>& RigidBody::GetVelocity() const {
    return _velocity;
}
const MathUtil::Vec<2>& RigidBody::GetAcceleration() const {
    return _acceleration;
}
const Vec<2>& RigidBody::GetMomentum() const {
    return _momentum;
}
float RigidBody::GetAngularVelocity() const {
    return _angular_velocity;
}
float RigidBody::GetAngularMomentum() const {
    return _angular_momentum;
}

float RigidBody::GetRotationalKineticEnergy() const {
    return _rot_energy;
}

void RigidBody::SetPosition(const MathUtil::Vec<2>& position) {
    _position = position;
    _render_data.SetPosition(MathUtil::Vec<3>({position(0), position(1), BACKPLANE_Z}));
}

void RigidBody::SetVelocity(const Vec<2>& velocity_mps){
    _velocity = velocity_mps;
}

void RigidBody::SetAngularVelocity(float velocity_radps) {
    _angular_velocity = velocity_radps;
}

void RigidBody::SetAngularPosition(float radians) {
    _angular_position = radians;
}

const MathUtil::Matrix<2,2>& RigidBody::GetRotationMatrix() const {
    return _rot_matrix;
}

const MathUtil::Vec<2>& RigidBody::GetPosition() const {
    return _position;
}

void RigidBody::AddForce(const Vec<2>& force, const Vec<2> pointOfImpact ){
    _net_force += force;
    auto r = (pointOfImpact - _position);
    _net_torque += r(0)*force(1) - r(1)*force(0);
}

void RigidBody::SetSize(float width, float height) {
    _render_data.SetScale(width * metersToWorldUnits, height * metersToWorldUnits, 1);
}

void RigidBody::Step(float interval_s) {
    RotationStep(interval_s);
    TranslationStep(interval_s);

    _net_force = Vec<2>(0);
    _net_torque = 0;
}

void RigidBody::Render(Renderer& renderer, Camera& camera) {
    _render_data.SetPosition(MathUtil::Vec<3>({_position(0) * metersToWorldUnits, _position(1) * metersToWorldUnits, BACKPLANE_Z}));

    MathUtil::Matrix<3,3> rot3D;
    rot3D(0,0) = _rot_matrix(0,0); rot3D(0,1) = _rot_matrix(0,1); rot3D(0,2) = 0;
    rot3D(1,0) = _rot_matrix(1,0); rot3D(1,1) = _rot_matrix(1,1); rot3D(1,2) = 0;
    rot3D(2,0) = 0;                rot3D(2,1) = 0;                rot3D(2,2) = 0;
    _render_data.SetRotationMatrix(rot3D);

    renderer.DrawObject(_render_data, camera);
}

void RigidBody::RotationStep(float interval_s) {
    ////rotation
    float dt = interval_s;
    float a = _net_torque / _rot_inertia;
    _angular_position += _angular_velocity * dt + 0.5f * a * dt * dt;
    _angular_velocity += a * dt;
    _angular_momentum = _rot_inertia * _angular_velocity;

    _rot_energy = 0.5 * _rot_inertia * _angular_velocity * _angular_velocity;

    float costheta = std::cos(_angular_position);
    float sintheta = std::sin(_angular_position);

    _rot_matrix(0, 0) = costheta;
    _rot_matrix(1, 0) = sintheta;

    _rot_matrix(0, 1) = -sintheta;
    _rot_matrix(1, 1) = costheta;
}

void RigidBody::TranslationStep(float timestep_s) {
    float dt = timestep_s;
    _acceleration = _net_force / _mass;

    _position += _velocity * dt + _acceleration * (0.5f * dt * dt);
    _velocity += _acceleration * dt;
    _momentum = _mass * _velocity;
}

RenderingFramework3D::WorldObject& RigidBody::GetRenderObject() {
    return _render_data;
}

RigidBodyRect::RigidBodyRect(RenderingFramework3D::Mesh& mesh, float mass, float width, float height) 
    :
    RigidBody(mesh, mass, mass*(width*width + height*height)/12.0f)
{
    _render_data.SetScale(width * metersToWorldUnits, height * metersToWorldUnits, 1.0f);
}

}