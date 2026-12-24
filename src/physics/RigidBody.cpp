
// integration of acceleration,velocity,position vectors
#include "physics/RigidBody.h"

#include <stdexcept>
#define GLM_ENABLE_EXPERIMENTAL
#include <glm/gtx/quaternion.hpp>

// constructor/initailizers
RigidBody::RigidBody(double mass, const Vector3 &initialPosition)
    : mass(mass),
      position(initialPosition),
      velocity(0.0),
      acceleration(0.0),
      accumForce(0.0),
      halfExtents(0.01, 0.01, 0.01),
      collisionRadius(0.01),
      angularVelocity(0.0),
      angularAcceleration(0.0),
      orientation(1.0, 0.0, 0.0, 0.0),
      accumTorque(0.0),
      inverseInertiaTensor(0.0)
{
    updateInertiaTensor();
    if (mass <= 0.0)
    {
        throw std::invalid_argument("RigidBody mass must be positive.");
    }
}

// apply force to body
void RigidBody::applyForce(const Vector3 &force)
{
    accumForce += force;
}

// update the body's motion
void RigidBody::integrate(double deltaTime) // calc new pos and vel based on accumulated forces; semi-implicit for numerical stability
{
    if (deltaTime <= 0.0)
    {
        throw std::invalid_argument("delta Time step must be positive.");
    }

    // Newton's Second Law: calculate acceleration from net accumulated forces
    acceleration = accumForce / mass;

    // semi-implicit Euler integration
    velocity += acceleration * deltaTime;
    position += velocity * deltaTime;

    // reset forces for the next simulation step
    accumForce = Vector3(0.0);
}

// getters
double RigidBody::getMass() const
{
    return mass;
}

const Vector3 &RigidBody::getPosition() const
{
    return position;
}

const Vector3 &RigidBody::getVelocity() const
{
    return velocity;
}

const Vector3 &RigidBody::getAcceleration() const
{
    return acceleration;
}

// generate bounding box from current pos
AABB RigidBody::getAABB() const
{
    return AABB(position, halfExtents);
}

// setting bounding box dimensions
void RigidBody::setHalfExtents(const Vector3 &halfExtents)
{
    if (halfExtents.x < 0.0 || halfExtents.y < 0.0 || halfExtents.z < 0.0)
    {
        throw std::invalid_argument("Half extents can not be negative.");
    }
    this->halfExtents = halfExtents;

    // dimenstions changes, recaculate inertia
    updateInertiaTensor();
}

// get collision sphere radius; lets PhysicsWorld retrieve radius.
double RigidBody::getCollisionRadius() const
{
    return collisionRadius;
}

// set collision sphere radius; adjust this for variously sized objs later
void RigidBody::setCollisionRadius(double radius) // sphere based collision
{
    if (radius < 0.0)
    {
        throw std::invalid_argument("Collision radius can not be negative.");
    }
    collisionRadius = radius;
}

void RigidBody::applyImpulse(const Vector3 &impulse)
{
    velocity += impulse / mass;
} // implementing impulse function to change velocity of rigid body based on impulse applied.

void RigidBody::translate(const Vector3 &displacement)
{
    position += displacement; // implementing translate function to allow PhysicsWorld to move body by specified displacement vector without exposing private variable. used to resolve collisions by moving bodies apart.
}

void RigidBody::applyForceAtPoint(
    const Vector3 &force,
    const Vector3 &point)
{
    // calculate displacement from center of mass to force application point
    Vector3 r = point - position; // lever arm calculation; pos reps center of mass

    // calc torque using cross prod
    Vector3 torque = glm::cross(r, force); // t = r X F

    // accumulate linear force
    accumForce += force;

    // accumulate rotational force (torque)
    accumTorque += torque;
}

void RigidBody::updateInertiaTensor() // assuming all halfextents are positive and mass > 0
{
    // calcing diagonal moments of inertia in relation to a solid box
    double Ixx = (1.0 / 3.0) * mass *
                 (halfExtents.y * halfExtents.y +
                  halfExtents.z * halfExtents.z);

    double Iyy = (1.0 / 3.0) * mass *
                 (halfExtents.x * halfExtents.x +
                  halfExtents.z * halfExtents.z);

    double Izz = (1.0 / 3.0) * mass *
                 (halfExtents.x * halfExtents.x +
                  halfExtents.y * halfExtents.y);

    // reset inverse inertia tensor
    inverseInertiaTensor = glm::dmat3(0.0);

    // Store the inverse of each diagonal value
    inverseInertiaTensor[0][0] = 1.0 / Ixx;
    inverseInertiaTensor[1][1] = 1.0 / Iyy;
    inverseInertiaTensor[2][2] = 1.0 / Izz;
}

void RigidBody::integrateAngular(double deltaTime)
{
    if (deltaTime <= 0.0)
    {
        throw std::invalid_argument("Delta time must be positive.");
    }
    // transform inverse inertia tensor into world space
    glm::dmat3 inverseInertiaWorld = getInverseInertiaTensorWorld();

    // calculate angular acceleration from accumulated torque
    angularAcceleration = inverseInertiaWorld * accumTorque;

    // update angular velocity
    angularVelocity += angularAcceleration * deltaTime;

    // clear accumulated torque for next timestep
    accumTorque = Vector3(0.0);
}

void RigidBody::integrateOrientation(double deltaTime)
{
    if (deltaTime <= 0.0)
    {
        throw std::invalid_argument("Delta time must be positive.");
    }

    // calculate magnitude of angular velocity
    double angularSpeed = glm::length(angularVelocity);

    // avoid dividing by zero when there is no rotation
    if (angularSpeed > 1e-8) // epsilon / tolerance for small angular speeds
    {
        Vector3 rotationAxis = angularVelocity / angularSpeed; // get axis of rotation
        double rotationAngle = angularSpeed * deltaTime;       // calculate rotation angle based on angular speed and time step

        glm::dquat deltaRotation = glm::angleAxis(rotationAngle, rotationAxis); // create quaternion representing the delta rotation

        orientation = glm::normalize(deltaRotation * orientation); // update orientation by applying delta rotation
    }
}

const Vector3 &RigidBody::getAngularVelocity() const
{
    return angularVelocity;
}

const glm::dquat &RigidBody::getOrientation() const
{
    return orientation;
}

glm::dmat3 RigidBody::getInverseInertiaTensorWorld() const
{
    // convert objs oreientation quat into rotation matrix
    glm::dmat3 rotation = glm::mat3_cast(orientation);

    // transform local inverse inertia tensor into world space
    return rotation *
           inverseInertiaTensor *
           glm::transpose(rotation);
}