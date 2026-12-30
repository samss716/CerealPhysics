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
    // detect all contacts for this simulation step
    std::vector<CollisionInfo> collisions = detectNarrowPhaseCollisions(); // getting all confirmed collisions from narrow phase

    // adding friction coefficients
    const double staticFriction = 0.5;
    const double dynamicFriction = 0.3; // tuning values

    // store target restitution velocity for each collision
    std::vector<double> restitutionTargets(collisions.size(), 0.0);

    // calculate restitution targets for each collision before applying impulses
    for (std::size_t i = 0; i < collisions.size(); ++i)
    {
        const CollisionInfo &collision = collisions[i];

        RigidBody &bodyA = bodies[collision.bodyAIndex];
        RigidBody &bodyB = bodies[collision.bodyBIndex];

        // Calculate relative velocity
        Vector3 relativeVelocity =
            bodyB.getVelocityAtPoint(collision.contactPoint) -
            bodyA.getVelocityAtPoint(collision.contactPoint);

        double initalVelocityAlongNormal =
            glm::dot(relativeVelocity, collision.normal);

        if (initalVelocityAlongNormal < 0.0)
        {
            restitutionTargets[i] =
                -restitution * initalVelocityAlongNormal;
        }
    }

    // repeatdly resolve contacts
    for (int iteration = 0;
         iteration < solverIterations;
         ++iteration)
    {
        for (std::size_t i = 0; i < collisions.size(); ++i)
        {
            CollisionInfo &collision = collisions[i];

            RigidBody &bodyA = bodies[collision.bodyAIndex];
            RigidBody &bodyB = bodies[collision.bodyBIndex];

            // Calculate inverse masses
            double inverseMassA = 1.0 / bodyA.getMass();
            double inverseMassB = 1.0 / bodyB.getMass();

            double inverseMassSum = inverseMassA + inverseMassB;

            // calculate lever arms from center of mass to contact point
            Vector3 rA = collision.contactPoint - bodyA.getPosition();
            Vector3 rB = collision.contactPoint - bodyB.getPosition();

            // get each body's inverse inertia tensor in world space
            glm::dmat3 inverseInertiaA = bodyA.getInverseInertiaTensorWorld();
            glm::dmat3 inverseInertiaB = bodyB.getInverseInertiaTensorWorld();

            // calc effective mass along specified direction
            auto calculateEffectiveMass = [&](const Vector3 &direction)
            {
                // calc rotatinal resistence for each body
                Vector3 rotationalA = glm::cross(inverseInertiaA * glm::cross(rA, direction), rA);
                Vector3 rotationalB = glm::cross(inverseInertiaB * glm::cross(rB, direction), rB);
                // cross cals angular effect of an impulse along collision normal

                return inverseMassSum + glm::dot(direction, rotationalA + rotationalB);
            };

            // NORMAL IMPULSE
            Vector3 relativeVelocity =
                bodyB.getVelocityAtPoint(collision.contactPoint) -
                bodyA.getVelocityAtPoint(collision.contactPoint);

            // calc impulse magnitude
            double velocityAlongNormal = glm::dot(relativeVelocity, collision.normal);
            double normalEffectiveMass = calculateEffectiveMass(collision.normal);

            if (normalEffectiveMass > 1e-8)
            {
                // store previous accumlated impulse
                double oldNormalImpulse = collision.accumulatedNormalImpulse;

                // calculate the proposed change
                double deltaNormalImpulse = -(velocityAlongNormal - restitutionTargets[i]) / normalEffectiveMass;

                // accumulate the impulse, preventing negative values
                collision.accumulatedNormalImpulse = std::max(
                    oldNormalImpulse + deltaNormalImpulse, 0.0);

                // calculate the actual change after clamping
                //  only applying differences from previous iteration
                deltaNormalImpulse =
                    collision.accumulatedNormalImpulse -
                    oldNormalImpulse;

                Vector3 normalImpulse =
                    deltaNormalImpulse * collision.normal;

                bodyA.applyImpulseAtPoint(
                    -normalImpulse,
                    collision.contactPoint);

                bodyB.applyImpulseAtPoint(
                    normalImpulse,
                    collision.contactPoint);
            }
            // friction impulse
            // recalculate contact-point velocities after normal impulse

            relativeVelocity =
                bodyB.getVelocityAtPoint(collision.contactPoint) -
                bodyA.getVelocityAtPoint(collision.contactPoint);

            // Remove the normal component to isolate tangential motion.
            Vector3 tangentVelocity =
                relativeVelocity -
                glm::dot(relativeVelocity, collision.normal) * collision.normal;

            double tangentLength = glm::length(tangentVelocity);

            if (tangentLength > 1e-8 && collision.accumulatedNormalImpulse > 0.0)
            {
                // Normalize the friction direction.
                Vector3 tangent = tangentVelocity / tangentLength;

                // Calculate rotational resistance along the tangent.
                double frictionEffectiveMass =
                    calculateEffectiveMass(tangent);

                if (frictionEffectiveMass > 1e-8)
                {
                    // calculate additional friction impulse
                    double deltaFrictionMagnitude = -glm::dot(relativeVelocity, tangent) / frictionEffectiveMass;

                    Vector3 oldTangentImpulse = collision.accumulatedTangentImpulse;

                    Vector3 candidateTangentImpulse = oldTangentImpulse + deltaFrictionMagnitude * tangent;

                    // static friction limit
                    double maxStaticFriction = staticFriction * collision.accumulatedNormalImpulse;

                    double candidateLength =
                        glm::length(candidateTangentImpulse);

                    if (candidateLength > maxStaticFriction)
                    {
                        if (candidateLength > 1e-8)
                        {
                            // clamp to dynamic friction limit
                            candidateTangentImpulse =
                                (candidateTangentImpulse / candidateLength) *
                                (dynamicFriction *
                                 collision.accumulatedNormalImpulse);
                        }
                    }

                    // store new accumulated friction impulse
                    collision.accumulatedTangentImpulse = candidateTangentImpulse;

                    // apply change from previous iteration
                    Vector3 deltaTangentImpulse = candidateTangentImpulse - oldTangentImpulse;

                    // Apply friction at the contact point.
                    bodyA.applyImpulseAtPoint(
                        -deltaTangentImpulse,
                        collision.contactPoint);

                    bodyB.applyImpulseAtPoint(
                        deltaTangentImpulse,
                        collision.contactPoint);
                }
            }
        }
    }
    // Positional correction to prevent sinking due to numerical errors, moves bodies apart along the collision normal based on penetration depth and inverse masses
    const double percent = 0.8; // correcting 80% overlap
    const double slop = 0.001;  // small value to tolerate some overlap to reduce jittering

    for (const CollisionInfo &collision : collisions)
    {
        RigidBody &bodyA = bodies[collision.bodyAIndex];
        RigidBody &bodyB = bodies[collision.bodyBIndex];

        double inverseMassA = 1.0 / bodyA.getMass();
        double inverseMassB = 1.0 / bodyB.getMass();
        double inverseMassSum = inverseMassA + inverseMassB;

        if (inverseMassSum <= 0.0)
        {
            continue;
        }

        double correctionMagnitude =
            std::max(collision.penetration - slop, 0.0) /
            inverseMassSum;

        correctionMagnitude *= percent;

        Vector3 correction =
            correctionMagnitude * collision.normal;

        bodyA.translate(-inverseMassA * correction);
        bodyB.translate(inverseMassB * correction);
    }
}