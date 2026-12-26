#pragma once

#include "IAmSpeed/Base/Kinematic.h"

namespace Speed
{
/**
 * Gives a body the whole step's change of angular velocity at the start of the step, and no angular acceleration.
 * The body then turns at one constant rate. Movement and sweeps read this same state, and a step cut at any
 * impact time turns as far as an uncut one. Without an impact the angular velocity at the end of the step is unchanged.
 */
inline void TurnAtEndOfStepRate(FKinematicState& State, const float StepSeconds)
{
	State.AngularVelocity += FVector(State.AngularAcceleration) * StepSeconds;
	State.AngularAcceleration = FVector::ZeroVector;
}
}
