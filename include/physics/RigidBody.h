// collision/force acts on cereal piece
// torque is calculated using cross prod of lever arm and force
// angular acceleration calced via obj's moment of inertia
// angular velocitty updated to integrate angular acceleration over the timestep
// orientation updated with use of quaternion to rotate cereal piece

#pragma once

#define GLM_ENABLE_EXPERIMENTAL
#include "math/Vector3.h"
#include "collision/AABB.h"
#include <glm/gtc/quaternion.hpp> //quat storing obj orientation
#include <glm/gtx/quaternion.hpp> //quat-to-matrix conversino funct

// utilizes encapsulation
class RigidBody
{
private:
    // physics properties
    double mass;
    double collisionRadius; // for collision detection

    // linear motion
    Vector3 position;
    Vector3 velocity;
    Vector3 acceleration;
    Vector3 halfExtents; // half extents of bounding box for collision detection

    // Forces acting on body to process together
    Vector3 accumForce;

    // rotational state
    Vector3 angularVelocity;
    Vector3 angularAcceleration;

    // orientation
    glm::dquat orientation; // quaternions for 3D space; stores obj's orientation

    // accumulated rotational force
    Vector3 accumTorque;

    // inverse inertia tensor in obj local coord sys; avoids calcing inverse matrix every time.
    glm::dmat3 inverseInertiaTensor;

public:
    void translate(const Vector3 &displacement); // function to allow physics world to move body by specified displacement vector. This is used to resolve collisions by moving bodies apart.

    // Constructor
    RigidBody(double mass, const Vector3 &initialPosition);

    double getCollisionRadius() const;      // getter for collision radius
    void setCollisionRadius(double radius); // setter for collision radius

    // apply force to body
    void applyForce(const Vector3 &force);

    // update velocity and pos
    void integrate(double deltaTime);

    void applyImpulse(const Vector3 &impulse); // impulse function

    void applyImpulseAtPoint(const Vector3 &impulse, const Vector3 &point); // apply impulse at a specific point on the body

    void integrateAngular(double deltaTime); // update angular velocity

    void integrateOrientation(double deltaTime); // update body's rotation and orientation based on angular velocity

    // accessor getter
    double getMass() const;
    const Vector3 &getPosition() const; // passing vec by reference w/out copying. prevents caller function from modifying rigid body
    const Vector3 &getVelocity() const;
    const Vector3 &getAcceleration() const;

    // getter for collision detection
    AABB getAABB() const;                            // returns bounding box of rigid body for collision detection
    void setHalfExtents(const Vector3 &halfExtents); // set half extents of bounding box for collision detection

    void applyForceAtPoint(
        const Vector3 &force,
        const Vector3 &point);

    void updateInertiaTensor();

    // getters to test applied forces away from center of mass causing rotation
    const Vector3 &getAngularVelocity() const;
    const glm::dquat &getOrientation() const;

    Vector3 getVelocityAtPoint(const Vector3 &point) const; // get velocity at a specific point on the body

    glm::dmat3 getInverseInertiaTensorWorld() const;
};
