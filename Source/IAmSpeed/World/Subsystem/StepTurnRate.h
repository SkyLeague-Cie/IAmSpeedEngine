#pragma once

#include "IAmSpeed/Base/SUtils.h"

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

/**
 * Takes a constant loss off a velocity that is about to change by Acceleration, on each world axis and towards zero.
 * An axis never crosses zero: what is slower than the loss of one step stops. Returns the acceleration to use instead.
 */
inline FVector AccelerationWithLoss(const FVector& Velocity, const FVector& Acceleration, const double Loss, const double StepSeconds)
{
	FVector Result = Acceleration;
	for (int32 Axis = 0; Axis < 3; ++Axis)
	{
		const double End = Velocity[Axis] + Acceleration[Axis] * StepSeconds;
		Result[Axis] -= FMath::Clamp(End / StepSeconds, -Loss, Loss);
	}
	return Result;
}

/**
 * The part of a body's speed along Normal that does not move it during a step. The reference rounds positions to 0.01 cm after each
 * step, so a car that creeps by less than half of that stays where it is, but keeps its speed: its suspension still slows it down.
 * End is the speed along Normal at the end of the step. Below half of RestSpeed all of it is held, from RestSpeed on nothing is, and
 * in between the held part shrinks without a jump. Take it off the velocity before the step and give it back after the step.
 */
inline double CreepSpeed(const double End, const double RestSpeed)
{
	const double Moving = FMath::Clamp(2.0 * FMath::Abs(End) - RestSpeed, 0.0, FMath::Abs(End));
	return End - (End < 0.0 ? -Moving : Moving);
}

/**
 * The part of that change which a body turning at the end-of-step rate has not received yet when it meets something,
 * to take off for the response and to give back after it. Without this, a response just before a step boundary reads
 * one angular velocity, and the same response just after it reads the next one.
 * Lever is ImpactPoint minus the centre of mass. Closing is the speed at which the two bodies approach at the end-of-step
 * rate, along Approach, the unit direction in which this body closes in. Taking the part off changes that speed by at most
 * nine tenths of it, in either direction: a contact found by a sweep gets a response, and a graze gets a response as small
 * as the graze, like the miss next to it. The share changes continuously with every argument.
 */
inline FVector TurnStillToCome(const FVector& StepChange, const double TimeLeft, const double StepSeconds,
	const FVector& Lever, const FVector& Approach, const double Closing)
{
	const FVector Rest = StepChange * FMath::Clamp(TimeLeft / StepSeconds, 0.0, 1.0);
	const double Lost = FVector::DotProduct(FVector::CrossProduct(Rest, Lever), Approach);
	return Lost != 0.0 ? Rest * FMath::Clamp(0.9 * Closing / FMath::Abs(Lost), 0.0, 1.0) : Rest;
}

/**
 * Giving that part back can make the two bodies approach again, by Added at most: the turning body pushes the other one
 * during the rest of the step. Returns that push, an impulse along Approach for the pushed body and its opposite for the
 * turning one, with no rebound and no friction. It is zero when the response already separates them fast enough. So the
 * same contact does not come back in the step, and an approach which the response itself leaves is not touched.
 */
inline FVector PushOfTurnGivenBack(const FVector& Point, const FVector& Approach, const double Added,
	const FKinematicState& Turning, const float TurningMass, const FMatrix& TurningInvInertia,
	const FKinematicState& Pushed, const float PushedMass, const FMatrix& PushedInvInertia)
{
	const FVector A = Point - Turning.Location, B = Point - Pushed.Location;
	const double Closing = FVector::DotProduct(FVector(Turning.Velocity) + FVector::CrossProduct(Turning.AngularVelocity, A)
		- FVector(Pushed.Velocity) - FVector::CrossProduct(Pushed.AngularVelocity, B), Approach);
	if (Added <= 0.0 || Closing <= 0.0 || TurningMass <= 0.f || PushedMass <= 0.f) return FVector::ZeroVector;
	const FVector AxN = FVector::CrossProduct(A, Approach), BxN = FVector::CrossProduct(B, Approach);
	const double Response = 1.0 / TurningMass + 1.0 / PushedMass
		+ FVector::DotProduct(AxN, TurningInvInertia.TransformVector(AxN)) + FVector::DotProduct(BxN, PushedInvInertia.TransformVector(BxN));
	return Approach * (FMath::Min(Closing, Added) / Response);
}
}
