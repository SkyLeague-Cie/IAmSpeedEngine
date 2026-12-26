#pragma once

#include "Kinematic.h"

#include <bit>

namespace Speed
{
struct FAngularLimitPreparedForce
{
	FQuat Rotation = FQuat::Identity;
	FVector AngularVelocity = FVector::ZeroVector;
	FVector RawAcceleration = FVector::ZeroVector;
	FVector StoredAcceleration = FVector::ZeroVector;
	float SpeedLimit = 0.f;

	bool MatchesOpeningState(const FKinematicState& State) const
	{
		return SameBits(Rotation.X, State.Rotation.X) && SameBits(Rotation.Y, State.Rotation.Y)
			&& SameBits(Rotation.Z, State.Rotation.Z) && SameBits(Rotation.W, State.Rotation.W)
			&& SameVectorBits(AngularVelocity, State.AngularVelocity)
			&& SameVectorBits(StoredAcceleration, State.AngularAcceleration);
	}

private:
	static bool SameBits(double A, double B) { return std::bit_cast<uint64>(A) == std::bit_cast<uint64>(B); }
	static bool SameVectorBits(const FVector& A, const FVector& B)
	{
		return SameBits(A.X, B.X) && SameBits(A.Y, B.Y) && SameBits(A.Z, B.Z);
	}
};

// The canonical worker keeps the raw force only until the current step is complete.
// The scope binds preparation to its owner and cannot survive an abort or restore.
class FCanonicalAngularPreparation
{
public:
	FCanonicalAngularPreparation(const void* InWorld, uint64 InFrame, float InDelta)
		: World(InWorld), Frame(InFrame), Prior(Current)
	{
		Current = World && IsCanonicalStep(InDelta) ? this : nullptr;
	}

	~FCanonicalAngularPreparation() { Current = Prior; }
	FCanonicalAngularPreparation(const FCanonicalAngularPreparation&) = delete;
	FCanonicalAngularPreparation& operator=(const FCanonicalAngularPreparation&) = delete;

	class FOwnerScope
	{
	public:
		FOwnerScope(const void* InWorld, uint64 InFrame, float InDelta, const void* InOwner)
			: Capture(Current), PriorOwner(Capture ? Capture->Owner : nullptr)
		{
			if (Capture)
			{
				Capture->Owner = Capture->MatchesFrame(InWorld, InFrame, InDelta) ? InOwner : nullptr;
			}
		}

		~FOwnerScope()
		{
			if (Capture) Capture->Owner = PriorOwner;
		}

		FOwnerScope(const FOwnerScope&) = delete;
		FOwnerScope& operator=(const FOwnerScope&) = delete;

	private:
		FCanonicalAngularPreparation* const Capture;
		const void* const PriorOwner;
	};

	static bool IsActive() { return Current != nullptr; }

	static bool TryReadActive(const void* World, uint64 Frame, float Dt, const void* Owner,
		const FKinematicState& State, float Cap, FAngularLimitPreparedForce& Out)
	{
		return Current && Current->TryRead(World, Frame, Dt, Owner, State, Cap, Out);
	}

	static bool IsRecording(const void* Owner, float Delta)
	{
		return Current && Owner && Current->Owner == Owner && IsCanonicalStep(Delta);
	}

	static void Record(const void* Owner, float Delta, const FKinematicState& State,
		const FVector& BeforeVelocity, const FVector& RawAcceleration,
		const FVector& ExpectedStoredAcceleration, float SpeedLimit, bool bAirborne)
	{
		if (!IsRecording(Owner, Delta)) return;

		if (auto* Existing = Current->Samples.Find(Owner))
		{
			// Two writes in one owner dispatch make the accumulator provenance ambiguous.
			Existing->Reset();
			return;
		}
		auto& Sample = Current->Samples.Add(Owner);
		if (!bAirborne || !FMath::IsFinite(SpeedLimit) || SpeedLimit <= 0.f || RawAcceleration.ContainsNaN()
			|| State.Rotation.ContainsNaN() || BeforeVelocity.ContainsNaN() || ExpectedStoredAcceleration.ContainsNaN())
		{
			return;
		}

		const FAngularLimitPreparedForce Force{State.Rotation, BeforeVelocity, RawAcceleration,
			ExpectedStoredAcceleration, SpeedLimit};
		if (Force.MatchesOpeningState(State)) Sample = Force;
	}

	bool TryRead(const void* InWorld, uint64 InFrame, float Delta, const void* InOwner,
		const FKinematicState& State, float CurrentSpeedLimit, FAngularLimitPreparedForce& Out) const
	{
		if (Current != this || !MatchesFrame(InWorld, InFrame, Delta) || Owner) return false;

		const auto* Sample = Samples.Find(InOwner);
		if (!Sample || !Sample->IsSet() || Sample->GetValue().SpeedLimit != CurrentSpeedLimit
			|| !Sample->GetValue().MatchesOpeningState(State))
		{
			return false;
		}

		Out = Sample->GetValue();
		return true;
	}

private:
	static bool IsCanonicalStep(float Delta) { return Delta == 1.f / 120.f; }
	bool MatchesFrame(const void* InWorld, uint64 InFrame, float Delta) const
	{
		return World == InWorld && Frame == InFrame && IsCanonicalStep(Delta);
	}

	const void* const World;
	const uint64 Frame;
	FCanonicalAngularPreparation* const Prior;
	const void* Owner = nullptr;
	TMap<const void*, TOptional<FAngularLimitPreparedForce>, TInlineSetAllocator<8>> Samples;
	static inline thread_local FCanonicalAngularPreparation* Current = nullptr;
};
}
