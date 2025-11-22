#include "control_obj.h"
#include "matrix.h"

using namespace MathUtil;
using namespace RenderingFramework3D;

namespace DroneSim2D {

ControlObject::ControlObject()
    :
    _rot_matrix(GetIdentity<2>()),
    _position(0),
    _local_rot_matrix(GetIdentity<2>()),
    _local_position(0)
{}


void ControlObject::AttachRigidBody(const std::shared_ptr<RigidBody>& rigidbody) {
    _host = rigidbody;
}

void ControlObject::SetLocalOrientation(float radians) {
    float c = std::cos(radians);
    float s = std::sin(radians);

    _local_rot_matrix(0,0) = c;
    _local_rot_matrix(0,1) = s;

    _local_rot_matrix(1,0) = -s;
    _local_rot_matrix(1,1) = c;

    if(_host.lock()==nullptr) {
        _rot_matrix = _local_rot_matrix;
    }
}

void ControlObject::SetLocalPosition(const  MathUtil::Vec<2>& position) {
    _local_position = position;
    if(_host.lock()==nullptr) {
        _position = position;
    }
}
   
void ControlObject::Step(float timestep_s) {
    if(auto host = _host.lock()) {
        _rot_matrix = host->GetRotationMatrix() * _local_rot_matrix;
        _position = host->GetRotationMatrix() * _local_position + host->GetPosition();
    } else {
        _local_rot_matrix = _rot_matrix;
        _local_position = _position;
    }

    derivedStep(timestep_s);
}

void RenderedControlObject::SetMesh(RenderingFramework3D::Mesh& mesh) {
    _render_obj.SetMesh(mesh);
}

void RenderedControlObject::SetColour(const Vec<4>& colour) {
    _render_obj.GetMaterial().colour = colour;
}

void RenderedControlObject::SetSize(float width, float height) {
    _render_obj.SetScale(width * metersToWorldUnits, height * metersToWorldUnits, 1);
}

void RenderedControlObject::Render(Renderer& renderer, Camera& camera) {                
    _render_obj.SetPosition(Vec<3>({_position(0) * metersToWorldUnits, _position(1) * metersToWorldUnits, BACKPLANE_Z}));

    Matrix<3,3> rot3D;
    rot3D(0,0) = _rot_matrix(0,0); rot3D(0,1) = _rot_matrix(0,1); rot3D(0,2) = 0;
    rot3D(1,0) = _rot_matrix(1,0); rot3D(1,1) = _rot_matrix(1,1); rot3D(1,2) = 0;
    rot3D(2,0) = 0;                rot3D(2,1) = 0;                rot3D(2,2) = 0;

    _render_obj.SetRotationMatrix(rot3D);
    renderer.DrawObject(_render_obj, camera);
}

}

