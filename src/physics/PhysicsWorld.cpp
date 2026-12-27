// Application of physics engine; applying gravity and coordinating simulation steps, handles collision detection and applies impulse response
#include "physics/PhysicsWorld.h"
#include <algorithm>
#include <cmath>

// broad phase AABB
std::vector<std::pair<std::size_t, std::size_t>> PhysicsWorld::detectCollisions() const
{
    std::vector<std::pair<std::size_t, std::size_t>> collidingPairs;
    // compare every unique pair of rigid bodies in the world to see if their AABBs overlap
    for (std::size_t i = 0; i < bodies.size(); ++i)
    {
        for (std::size_t j = i + 1; j < bodies.size(); ++j) // avoid checking same pair twice
        {
            AABB boxA = bodies[i].getAABB();
            AABB boxB = bodies[j].getAABB();

            if (boxA.overlaps(boxB))
            {
                collidingPairs.emplace_back(i, j); // emplace: construct pair in place
            }
        }
    }

    return collidingPairs;
}

// Constructor
PhysicsWorld::PhysicsWorld(const Vector3 &gravity)
    : gravity(gravity)
{
}

// adding rigid body to sim
void PhysicsWorld::addBody(double mass, const Vector3 &initialPosition)
{
    bodies.emplace_back(mass, initialPosition); // construct RigidBody inside vector
}

// Advance sim by one timestep
void PhysicsWorld::step(double deltaTime) // loop
{
    for (RigidBody &body : bodies) // sim loop; access by reference
    {
        // calc gravitational force: F=m*g
        Vector3 gravityForce = gravity * body.getMass();
        body.applyForce(gravityForce);
        body.integrate(deltaTime);
        body.integrateAngular(deltaTime);
        body.integrateOrientation(deltaTime);
    }
    resolveCollisions(); // resolve collisions after all bodies have been updated
}

// access body by its index
RigidBody &PhysicsWorld::getBody(std::size_t index)
{
    return bodies.at(index); // using at() for bounds checking
}

const RigidBody &PhysicsWorld::getBody(std::size_t index) const
{
    return bodies.at(index); // using at() for bounds checking
}

// return num of bodies
std::size_t PhysicsWorld::getBodyCount() const
{
    return bodies.size();
}

// narrow phase: sphere collision detection for cereal torus

std::vector<CollisionInfo> PhysicsWorld::detectNarrowPhaseCollisions() const
{
    // getting all potentially colliding pairs of bodies in the physics world from broad phase
    auto potentialCollisions = detectCollisions();

    // storing confirmed collision information from collision.h
    std::vector<CollisionInfo> confirmedCollisions;

    for (const auto &pair : potentialCollisions)
    {
        const RigidBody &bodyA = bodies[pair.first];
        const RigidBody &bodyB = bodies[pair.second];

        // Calculate the distance between the two bodies
        Vector3 delta = bodyB.getPosition() - bodyA.getPosition(); // calcs vector from bodyA to bodyBs

        double distance = glm::length(delta);

        // Calculate the sum of their collision radii
        double combinedRadius = bodyA.getCollisionRadius() + bodyB.getCollisionRadius();

        // collision detect if sphere overlap
        if (distance < combinedRadius)
        {
            // calculate collision normal
            Vector3 normal;

            if (distance > 1e-8) // avoid division by zero
            {
                normal = delta / distance; // normalize center-to-center displacement to perserve dirction
            }
            else
            {
                // If the distance is zero, we can choose an arbitrary normal (e.g., along the x-axis)
                normal = Vector3(1.0, 0.0, 0.0);
            }

            // calculate penetration depth
            double penetration = combinedRadius - distance;

            // calculate approx contact points on each sphere
            Vector3 contactPointA = bodyA.getPosition() + normal * bodyA.getCollisionRadius();
            Vector3 contactPointB = bodyB.getPosition() - normal * bodyB.getCollisionRadius();

            // Average the two surface contact points to get an approx single contact point
            Vector3 contactPoint = (contactPointA + contactPointB) * 0.5;

            // store collision information
            confirmedCollisions.push_back({pair.first, pair.second, normal, contactPoint, penetration});
        }
    }

    return confirmedCollisions;
}
// Collision response: Impulse solver
void PhysicsWorld::resolveCollisions(double restitution)
{
    auto collisions = detectNarrowPhaseCollisions(); // getting all confirmed collisions from narrow phase

    // adding friction coefficients
    const double staticFriction = 0.5;
    const double dynamicFriction = 0.3; // tuning values

    for (const CollisionInfo &collision : collisions)
    {
        RigidBody &bodyA = bodies[collision.bodyAIndex];
        RigidBody &bodyB = bodies[collision.bodyBIndex];

        // Calculate relative velocity
        Vector3 velcoityA = bodyA.getVelocityAtPoint(collision.contactPoint);
        Vector3 velcoityB = bodyB.getVelocityAtPoint(collision.contactPoint);
        Vector3 relativeVelocity = velcoityB - velcoityA;

        // Calculate impulse scalar/inverse massess
        double inverseMassA = 1.0 / bodyA.getMass();
        double inverseMassB = 1.0 / bodyB.getMass();

        double inverseMassSum = inverseMassA + inverseMassB;

        // project relative velocity onto the unit collision normal.
        // result is a scalar representing relative speed along the normal.
        double velocityAlongNormal = glm::dot(relativeVelocity, collision.normal);

        if (velocityAlongNormal < 0.0) // impulse calculation only if bodies are moving towards each other; want positional correction even if they are moving apart to prevent sinking due to numerical errors
        {
            // calculate lever arms from center of mass to contact point
            Vector3 rA = collision.contactPoint - bodyA.getPosition();
            Vector3 rB = collision.contactPoint - bodyB.getPosition();

            // get each body's inverse inertia tensor in world space
            glm::dmat3 inverseInertiaA = bodyA.getInverseInertiaTensorWorld();
            glm::dmat3 inverseInertiaB = bodyB.getInverseInertiaTensorWorld();

            // calc rotatinal resistence for each body
            Vector3 rotationalA = glm::cross(inverseInertiaA * glm::cross(rA, collision.normal), rA);
            Vector3 rotationalB = glm::cross(inverseInertiaB * glm::cross(rB, collision.normal), rB);
            // cross cals angular effect of an impulse along collision normal

            // combine linear and rotational effects on resistence
            double effectiveMass = inverseMassSum + glm::dot(collision.normal, rotationalA + rotationalB);

            // calc impulse magnitude
            double normalImpulseMagnitude = -(1.0 + restitution) * velocityAlongNormal / effectiveMass;

            // convert scalar impulse into a vector
            //  Apply impulse to both bodies
            Vector3 normalImpulse = normalImpulseMagnitude * collision.normal;

            // apply equal and opposite impulses to the two bodies
            bodyA.applyImpulseAtPoint(-normalImpulse, collision.contactPoint);
            bodyB.applyImpulseAtPoint(normalImpulse, collision.contactPoint);

            // end of normal impulse application
            //  recalculating relative velocity after normal impulse to apply friction impulse
            Vector3 velocityA = bodyA.getVelocityAtPoint(collision.contactPoint);
            Vector3 velocityB = bodyB.getVelocityAtPoint(collision.contactPoint);
            relativeVelocity = velocityB - velocityA;

            // calculating tangential velocity for friction impulse; vector projection subtraction. Removes normal component of relative velocity to leave only tangential sliding.
            Vector3 tangentVelocity = relativeVelocity - glm::dot(relativeVelocity, collision.normal) * collision.normal;

            // isolating tangential motion to calculate how much friction should oppose it. Converts tangetial velocity into unit direction vector.
            double tangentLength = glm::length(tangentVelocity);

            if (tangentLength > 1e-8) // avoid division by zero
            {
                tangentVelocity /= tangentLength; // normalize to get tangent direction

                // Calculate unconstrained friction impulse needed to eliminate relative tangential velcoity.
                double frictionImpulseMagnitude = -glm::dot(relativeVelocity, tangentVelocity) / inverseMassSum;

                Vector3 frictionImpulse;

                // static friction: if friction impulse is less than normal impulse * static friction coefficient, use static friction; otherwise, use dynamic friction
                if (std::abs(frictionImpulseMagnitude) < normalImpulseMagnitude * staticFriction)
                {
                    frictionImpulse = frictionImpulseMagnitude * tangentVelocity; // static friction
                }
                else
                {
                    frictionImpulse = -normalImpulseMagnitude * dynamicFriction * tangentVelocity; // dynamic friction
                }

                // Apply equal and opposite friction impulses to the two bodies
                bodyA.applyImpulseAtPoint(-frictionImpulse, collision.contactPoint);
                bodyB.applyImpulseAtPoint(frictionImpulse, collision.contactPoint);
            }
        }

        // Positional correction to prevent sinking due to numerical errors, moves bodies apart along the collision normal based on penetration depth and inverse masses
        const double percent = 0.8; // correcting 80% overlap
        const double slop = 0.001;  // small value to tolerate some overlap to reduce jittering

        double correctionMagnitude = std::max(collision.penetration - slop, 0.0) / inverseMassSum;

        correctionMagnitude *= percent;
        Vector3 correction = correctionMagnitude * collision.normal;

        bodyA.translate(-inverseMassA * correction);
        bodyB.translate(inverseMassB * correction); // inverse masses determine how much each body is moved based on their mass; heavier bodies move less than lighter ones
    }
}