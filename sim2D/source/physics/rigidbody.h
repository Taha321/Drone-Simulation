#pragma once

#include <queue>
#include "define.h"
#include "matrix.h"
#include "renderer.h"

namespace DroneSim2D {

class RigidBody {
public:

    RigidBody(RenderingFramework3D::Mesh& mesh);
    RigidBody(RenderingFramework3D::Mesh& mesh, float mass, float rotInertia);
    virtual ~RigidBody() {}

    float GetMass() const;
    float GetRotationalInertia() const;

    const MathUtil::Vec<2>& GetVelocity() const;
    const MathUtil::Vec<2>& GetAcceleration() const;
    const MathUtil::Vec<2>& GetMomentum() const;
        
    float GetAngularVelocity() const;
    float GetAngularMomentum() const;
    float GetRotationalKineticEnergy() const;

    void SetPosition(const MathUtil::Vec<2>& position);
    void SetVelocity(const MathUtil::Vec<2>& velocity_mps);
    void SetAngularVelocity(float velocity_radps);
    void SetAngularPosition(float radians);

    const MathUtil::Matrix<2,2>& GetRotationMatrix() const;
    const MathUtil::Vec<2>& GetPosition() const;

    void AddForce(const MathUtil::Vec<2>& force, const MathUtil::Vec<2> pointOfImpact);

    void SetSize(float width, float height);

    void Step(float interval_s);
    void Render(RenderingFramework3D::Renderer& renderer, RenderingFramework3D::Camera& camera);

    RenderingFramework3D::WorldObject& GetRenderObject();

protected:
    void RotationStep(float timestep_s);
    void TranslationStep(float timestep_s);

    MathUtil::Matrix<2,2>& GetRotationMatrixInverse();

protected:
    MathUtil::Vec<2> _position;
    MathUtil::Vec<2> _velocity;
    MathUtil::Vec<2> _momentum;
    MathUtil::Vec<2> _acceleration;
    
    float _angular_position;
    float _angular_velocity;
    float _angular_momentum;
    float _rot_energy;
    MathUtil::Matrix<2,2> _rot_matrix;

    MathUtil::Vec<2> _net_force;
    float _net_torque;

    float _mass;
    float _rot_inertia;

    RenderingFramework3D::WorldObject _render_data;
};

class RigidBodyRect : public RigidBody {
public:
    RigidBodyRect(RenderingFramework3D::Mesh& mesh, float mass, float width, float height);
};
}