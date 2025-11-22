#pragma once
#include "renderer.h"
#include "rigidbody.h"

namespace DroneSim2D {

class ControlObject {
public:
    ControlObject();
    virtual ~ControlObject() {}

    void AttachRigidBody(const std::shared_ptr<RigidBody>& rigidbody);
    
    void SetLocalOrientation(float radians);
    void SetLocalPosition(const  MathUtil::Vec<2>& position);

    void Step(float timestep_s);

protected:
    virtual void derivedStep(float timestep_s)=0;

protected:
    MathUtil::Matrix<2,2> _rot_matrix;
    MathUtil::Matrix<2,2> _local_rot_matrix;
    MathUtil::Vec<2> _local_position;
    MathUtil::Vec<2> _position;
    
    std::weak_ptr<RigidBody> _host;
};


class RenderedControlObject : public ControlObject {
public:
    RenderedControlObject() = default;
    virtual ~RenderedControlObject() {}
    
    void SetMesh(RenderingFramework3D::Mesh& mesh);
    void SetColour(const MathUtil::Vec<4>& colour);
    void SetSize(float width, float height);
    
    
    void Render(RenderingFramework3D::Renderer& renderer, RenderingFramework3D::Camera& camera);
private:
    RenderingFramework3D::WorldObject _render_obj;
};

}