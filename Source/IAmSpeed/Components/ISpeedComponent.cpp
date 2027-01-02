#include "ISpeedComponent.h"
#include "SpinRounding.h"
#include "ContactReaction.h"
#include "IAmSpeed/Base/SUtils.h"
#include "PhysicsEngine/PhysicsSettings.h"
#include "IAmSpeed/World/Collision/PreparedNativeOwnerPoseMutation.h"
#include "IAmSpeed/World/Collision/PreparedNativeWheelProbe.h"
#include "IAmSpeed/SubBodies/Common/SweepTOISelection.h"
#include "IAmSpeed/Base/OriginKinematicStateValues.h"
#include <stdexcept>
#include "IAmSpeed/World/Collision/PreparedSweepEvidence.h"
#include "IAmSpeed/SubBodies/Solid/SolidSubBody.h"
#include "IAmSpeed/SubBodies/Solid/SphereSubBody.h"
#include "HAL/IConsoleManager.h"
#include "IAmSpeed/World/Analytic/AnalyticWorldData.h"
#include "IAmSpeed/World/Analytic/StaticWorldQueryAudit.h"
#include "Misc/ScopeExit.h"
#include <atomic>
#include "IAmSpeed/World/Simulation/CcdPoseAudit.h"
#include "IAmSpeed/World/Analytic/AnalyticNumericContext.h"
#include <cmath>
#include "IAmSpeed/SubBodies/Solid/BoxSubBody.h"
#include "IAmSpeed/SubBodies/Solid/CarBallContactImpulse.h"
#if !UE_BUILD_SHIPPING
#include "IAmSpeed/Components/SpeedWheeledComponent.h"
#include "IAmSpeed/SubBodies/Solid/SWheelSubBody.h"
#endif

namespace
{
	constexpr uint8 MaxConstraintPersistenceFrames = 1;
	constexpr float ConstraintNormalDotThreshold = 0.995f;
	constexpr float ConstraintPointThresholdCm = 10.0f;
	constexpr int32 ConstraintProjectionPasses = 4;
	constexpr float ConstraintPersistSignedDistCm = 5.0f;
	constexpr float ConstraintPersistSeparatingSpeed = 50.0f;

	TAutoConsoleVariable<int32> CVarIAmSpeedSphereStaticContactKeepsSpin(
		TEXT("p.IAmSpeed.Collision.SphereStaticContactKeepsSpin"), 1,
		TEXT("1: static contacts never cancel the torque of a continuous force on a sphere centred on its owner's centre of mass. ")
		TEXT("0: the contact point recorded before the sphere moved cancels any friction torque turning toward it. ")
		TEXT("Must match on every simulating peer."),
		ECVF_Default);

	TAutoConsoleVariable<int32> CVarIAmSpeedSphereStaticImpulseKeepsSpin(
		TEXT("p.IAmSpeed.Collision.SphereStaticImpulseKeepsSpin"), 1,
		TEXT("1: an impulse on a centred sphere keeps its own torque when the sphere also touches a static surface. ")
		TEXT("0: a contact point recorded before the sphere moved can turn a small push into a large spin. ")
		TEXT("Must match on every simulating peer."),
		ECVF_Default);

	TAutoConsoleVariable<int32> CVarIAmSpeedSphereMovingBodyImpulseKeepsSpin(
		TEXT("p.IAmSpeed.Collision.SphereMovingBodyImpulseKeepsSpin"), 0,
		TEXT("1: SphereStaticImpulseKeepsSpin also holds while the centred sphere touches a moving body, such as the one that strikes it. ")
		TEXT("0: that contact turns the rule off, so a strike just after a static contact can turn a small push into a large spin. ")
		TEXT("Must match on every simulating peer."),
		ECVF_Default);

	TAutoConsoleVariable<int32> CVarIAmSpeedSphereMovingBodyForceKeepsSpin(
		TEXT("p.IAmSpeed.Collision.SphereMovingBodyForceKeepsSpin"), 0,
		TEXT("1: SphereStaticContactKeepsSpin also holds while the centred sphere touches a moving body. ")
		TEXT("0: a point where a moving body touched it during the previous step can turn a small friction force into a large spin. ")
		TEXT("Must match on every simulating peer."),
		ECVF_Default);

	TAutoConsoleVariable<int32> CVarIAmSpeedContactAnswersOnlyApproach(
		TEXT("p.IAmSpeed.Collision.ContactAnswersOnlyApproach"), 2,
		TEXT("Contacts of a sphere that only cancel the acceleration its own separation does not absorb during the step. ")
		TEXT("0: none, a contact cancels all of it, even when the sphere is already leaving. 1: contacts with a moving body. ")
		TEXT("2: contacts with the static world. 3: both. 4 (instead of 1): only on the roof of a box that does not rise. Must match on every simulating peer."),
		ECVF_Default);

	bool IsCentredSphere(const ISpeedComponent& Owner, const FPhysicalContactConstraint& Constraint)
	{
		const USphereSubBody* Sphere = Cast<USphereSubBody>(Constraint.SourceSubBody.Get());
		return Sphere && Sphere->IsMainSubBody() && Sphere->GetLocalOffset().IsZero() &&
			Owner.GetPhysCenterOfMassLocal().IsZero();
	}

	// Turning a sphere about its own centre moves no part of it into a surface. Its true
	// lever is parallel to the normal; only the age of the recorded point says otherwise.
	bool IsCentredSphereOnStatic(const ISpeedComponent& Owner, const FPhysicalContactConstraint& Constraint)
	{
		const UPrimitiveComponent* Other = Constraint.OtherComponent.Get();
		return IsCentredSphere(Owner, Constraint) &&
			Other && Other->GetCollisionObjectType() == ECC_WorldStatic;
	}

	const USphereSubBody* FindCentredSphere(const ISpeedComponent& Owner)
	{
		if (!Owner.GetPhysCenterOfMassLocal().IsZero()) return nullptr;
		for (const USSubBody* SubBody : Owner.GetSubBodies())
		{
			const USphereSubBody* Sphere = Cast<USphereSubBody>(SubBody);
			if (Sphere && Sphere->IsMainSubBody() && Sphere->GetLocalOffset().IsZero()) return Sphere;
		}
		return nullptr;
	}

	// Distance from the sphere to the static surface along -Normal, negative when they overlap. The query starts Lift out
	// along the normal, so a small overlap is measured instead of answered as a start inside. Never above Reach.
	double GetGapToStatic(UWorld* World, const USphereSubBody& Sphere, const FVector& Centre, const FVector& Normal,
		const double Lift, const double Reach, FVector& OutNormal, bool& bOutAnswered)
	{
		const USSubBody& Body = Sphere;
		FHitResult Hit;
		bool bHit = false;
		bOutAnswered = Speed::Analytic::FStaticWorldQueryAudit::TryCompactAuthoritySingle(World,
			Centre + Normal * Lift, Centre - Normal * Reach, FQuat::Identity,
			static_cast<const ISolidSweeper&>(Sphere).GetWorldStaticCollisionShape(),
			static_cast<uint8>(Body.GetCollisionChannel()), Body.GetResponseParams(), Hit, bHit);
		if (!bOutAnswered || !bHit)
		{
			OutNormal = Normal;
			return Reach;
		}
		OutNormal = Hit.ImpactNormal;
		return Hit.bStartPenetrating ? -Lift : FMath::Clamp(double(Hit.Time), 0.0, 1.0) * (Lift + Reach) - Lift;
	}

	// Mean speed at which the sphere really leaves the static surface during the coming step. On a plane it is the
	// speed along the normal. Where the surface curves toward the path, the sphere meets it again within the step and
	// the contact has not ended. The distance ahead is read from the surface itself, so the answer changes smoothly with
	// the path. An overlap left by the last step is taken out of it; a gap is not, since a sphere that stays off the
	// surface during the whole step has no contact to answer.
	double GetSpeedAwayFromStatic(const ISpeedComponent& Owner, const FVector& Normal)
	{
		const FVector Velocity = Owner.GetPhysCOMVelocity();
		const double Leaving = FVector::DotProduct(Velocity, Normal);
		const USphereSubBody* Sphere = Leaving > 0.0 ? FindCentredSphere(Owner) : nullptr;
		UWorld* World = Sphere ? Sphere->GetWorld() : nullptr;
		if (!World) return Leaving;
		constexpr double Lift = 1.0;
		const double StepsPerSecond = Owner.GetFullStepsPerSecond();
		const double Step = 1.0 / StepsPerSecond;
		const FVector Here = Owner.GetPhysCOM();
		FVector NormalHere, NormalAhead;
		bool bAnsweredHere = false, bAnsweredAhead = false;
		// 0 when the sphere does not overlap the surface now.
		const double GapHere = GetGapToStatic(World, *Sphere, Here, Normal, Lift, 0.0, NormalHere, bAnsweredHere);
		// Long enough that only a sphere leaving at its full speed finds no surface.
		const double GapAhead = GetGapToStatic(World, *Sphere, Here + Velocity * Step, Normal, Lift,
			Leaving * Step, NormalAhead, bAnsweredAhead);
		if (!bAnsweredHere || !bAnsweredAhead)
		{
			static std::atomic<bool> bReported{false};
			if (!bReported.exchange(true))
			{
				UE_LOG(LogTemp, Warning, TEXT("[LookAhead] The static surface did not answer: separations use the speed along the normal."));
			}
			return Leaving;
		}
		return Speed::SpeedAwayFromSurface(Leaving, GapHere, FVector::DotProduct(NormalHere, Normal),
			GapAhead, FVector::DotProduct(NormalAhead, Normal), StepsPerSecond);
	}

	// A call-local view shares the origin formulas without reconstructing fields
	// that a single-field getter will discard. No state is cached across calls.
	struct FOriginKinematicView
	{
		const SKinematic& COM;
		const FVector OriginToCOM;
		FOriginKinematicView(const SKinematic& State, const FVector& LocalCOM)
			: COM(State), OriginToCOM(State.Rotation.RotateVector(LocalCOM)) {}
		FVector Location() const { return COM.Location - OriginToCOM; }
		FVector Velocity() const { return COM.Velocity - FVector::CrossProduct(COM.AngularVelocity, OriginToCOM); }
		FVector Acceleration() const
		{
			return COM.Acceleration - FVector::CrossProduct(COM.AngularAcceleration, OriginToCOM)
				- FVector::CrossProduct(COM.AngularVelocity, FVector::CrossProduct(COM.AngularVelocity, OriginToCOM));
		}
	};
}

void ISpeedComponent::RestoreSimulationSnapshot(
	const SKinematic& KinematicState,
	const bool bFrozen,
	const TConstArrayView<uint8> MechanicPayload)
{
	check(CanRestoreSimulationSnapshot(MechanicPayload));
	SleepState.Reset();
	SetStaticCollisionWorldForFrame(nullptr);
	KinematicQuantizationCache.Reset();
	SetKinematicState(KinematicState);
	SetIsFrozen(bFrozen);
	RestoreSimulationSnapshotPayload(MechanicPayload);
	UpdateSubBodiesKinematics();
}

void ISpeedComponent::QuantizeKinematicState(SKinematic& State, const FQuat& PreviousRotation)
{
    // Prescribed bodies publish their immutable track sample, not a free-body
    // network quantization grid. Contact response remains owned by the peer.
    if(IsPrescribedMotion())return;
	// IAMSPEED.PHYS.BOX_STANDING_STILL/BOX_EQUILIBRIUM.V1: independent world
	// and actor grids need not intersect at a valid contact pose. Preserve the
	// pose of an ALREADY geometrically certified, non-rotating face (including
	// its material's admissible tangent slide), never round motion into rest.
	bool bPreserveSupportedPose = HasExactStaticFaceSupport();
	if (!bPreserveSupportedPose && StaticRestingWorld)
	{
		for (const USSubBody* Body : GetSubBodies())
			if (Body && Body->RequiresUnquantizedContactPose()) { bPreserveSupportedPose = true; break; }
	}
	const FVector SupportedLocation = State.Location;
	const FQuat SupportedRotation = State.Rotation;
	const FVector SupportedVelocity = State.Velocity;
	const FVector SupportedAngularVelocity = State.AngularVelocity;
	KinematicQuantizationCache.Quantize(State, PreviousRotation);
	// Preserve the integrator's affine trajectory on unforced axes. Snapping
	// the position every frame changes an otherwise constant velocity by a
	// rate-dependent amount (80/1440 -> .06, but 80/60 -> 1.33 cm per frame).
	// This includes stationary axes and prevents a common fractional offset
	// from moving only one collision participant. A live acceleration revokes
	// the rule; velocity quantization and the inner codec/cache remain
	// unchanged. No residual, origin anchor or new published state is needed.
	for (int32 Axis = 0; Axis < 3; ++Axis)
		if (State.Acceleration[Axis] == 0.)
			State.Location[Axis] = SupportedLocation[Axis];
	// A packed Euler grid is not an angular integrator. Rounding after every
	// unforced step makes constant spin depend on the number of frames (and
	// pins sufficiently slow rotations). Preserve the integrated orientation
	// when angular acceleration is zero; the inner codec, cache and velocity
	// quantization remain unchanged. A live angular acceleration revokes this.
	if (State.AngularAcceleration.IsZero())
		State.Rotation = SupportedRotation;
	bool bRejectedQuantizedPose = false;
	if (!bPreserveSupportedPose && StaticRestingWorld &&
		(State.Location != SupportedLocation || State.Rotation != SupportedRotation))
	{
		for (const USSubBody* Body : GetSubBodies())
			if (Body && !Body->CanApplyQuantizedPose(*StaticRestingWorld, State))
			{
				bRejectedQuantizedPose = true;
				break;
			}
	}
	// An approaching body may have no contact yet. Rounding must not cross the
	// surface before CCD reaches it; retain its integrated exterior pose instead.
	if (bPreserveSupportedPose || bRejectedQuantizedPose)
	{
		State.Location = SupportedLocation;
		State.Rotation = SupportedRotation;
	}
	if (bPreserveSupportedPose || ShouldPreserveNativeVelocitiesForIntegration())
	{
		// Edge support couples the velocities; an explicit native-precision policy
		// also preserves their integrator values. Restore only after the unchanged
		// cache and pose checks; neither codec nor support admission is bypassed.
		State.Velocity = SupportedVelocity;
		State.AngularVelocity = SupportedAngularVelocity;
	}
}

void ISpeedComponent:: ApplyImpulse(const FVector& LinearImpulse, const FVector& WorldPoint, const USolidSubBody* SubBody)
{
	AddPhysImpulseAtPoint(LinearImpulse, WorldPoint, SubBody);
}

void ISpeedComponent::IntegrateKinematicsPrv(const float& SubDelta)
{
    // BasePhysicsState is the rigid body's COM state. No origin compensation
    // belongs in the integrator; origin data is derived at the geometry boundary.
#if WITH_DEV_AUTOMATION_TESTS
    Speed::Testing::FCcdPrimitiveCapture Captured;
    const bool bCapture=Speed::Testing::IsCcdPrimitiveCaptureEnabledForCurrentThread(this);
    if(bCapture)
    {
        const auto Before=GetKinematicState();Captured.OwnerIdentity=this;
        const auto Stamp=Speed::Testing::NextCcdPrimitiveCaptureStampForCurrentThread();
        Captured.Serial=Stamp.Serial;Captured.RunGeneration=Stamp.RunGeneration;
        Captured.OwnerFrame=NumFrame();Captured.Delta=SubDelta;
        Captured.Owner={Before.Location,Before.Velocity,Before.Acceleration};
        const auto Numeric=Speed::Analytic::InspectCurrentAnalyticNumericContext(Speed::Analytic::EAnalyticNumericContract::Binary64NearestAllowFlush);
        Captured.NumericControlFingerprint=Numeric.ControlFingerprint();Captured.NumericContextSupported=Numeric.Status==Speed::Analytic::EAnalyticNumericStatus::Complete;
        Captured.LocalCenterOfMass=GetPhysCenterOfMassLocal();
        Speed::Testing::ObserveCcdPrimitiveForCurrentThread(Speed::Testing::ECcdPoseAuditStage::BeforePrimitiveIntegrate,Captured);
        const auto Current=GetKinematicState();const auto CurrentCOM=GetPhysCenterOfMassLocal();
        const Speed::Testing::FCcdLinearStateValue CurrentPVA{Current.Location,Current.Velocity,Current.Acceleration};
        const auto CurrentNumeric=Speed::Analytic::InspectCurrentAnalyticNumericContext(Speed::Analytic::EAnalyticNumericContract::Binary64NearestAllowFlush);
        if(!Speed::Testing::CcdLinearValuesHaveEqualBits(Captured.Owner,CurrentPVA)||Captured.OwnerFrame!=NumFrame()||
            FMemory::Memcmp(&Captured.LocalCenterOfMass,&CurrentCOM,sizeof(CurrentCOM))||
            Captured.NumericControlFingerprint!=CurrentNumeric.ControlFingerprint()) Speed::Testing::MarkCcdPrimitiveCaptureViolationForCurrentThread();
    }
#endif
    SetKinematicState(GetKinematicState().Integrate(SubDelta));
#if WITH_DEV_AUTOMATION_TESTS
    if(bCapture)
    {
        const auto After=GetKinematicState();Captured.OwnerFrame=NumFrame();
        Captured.Owner={After.Location,After.Velocity,After.Acceleration};
        const auto Numeric=Speed::Analytic::InspectCurrentAnalyticNumericContext(Speed::Analytic::EAnalyticNumericContract::Binary64NearestAllowFlush);
        Captured.NumericControlFingerprint=Numeric.ControlFingerprint();Captured.NumericContextSupported=Numeric.Status==Speed::Analytic::EAnalyticNumericStatus::Complete;
        Captured.LocalCenterOfMass=GetPhysCenterOfMassLocal();
        Speed::Testing::ObserveCcdPrimitiveForCurrentThread(Speed::Testing::ECcdPoseAuditStage::AfterPrimitiveIntegrate,Captured);
        const auto Current=GetKinematicState();const auto CurrentCOM=GetPhysCenterOfMassLocal();
        const Speed::Testing::FCcdLinearStateValue CurrentPVA{Current.Location,Current.Velocity,Current.Acceleration};
        const auto CurrentNumeric=Speed::Analytic::InspectCurrentAnalyticNumericContext(Speed::Analytic::EAnalyticNumericContract::Binary64NearestAllowFlush);
        if(!Speed::Testing::CcdLinearValuesHaveEqualBits(Captured.Owner,CurrentPVA)||Captured.OwnerFrame!=NumFrame()||
            FMemory::Memcmp(&Captured.LocalCenterOfMass,&CurrentCOM,sizeof(CurrentCOM))||
            Captured.NumericControlFingerprint!=CurrentNumeric.ControlFingerprint()) Speed::Testing::MarkCcdPrimitiveCaptureViolationForCurrentThread();
    }
#endif
#if !UE_BUILD_SHIPPING
	if (IsPhysicsPhaseObservationEnabled())
		ObservePhysicsPhase(ESpeedPhysicsObservationPhase::PostForcePredictor, SubDelta);
#endif
}

bool ISpeedComponent::IsPhysicsSleeping() const
{
	return !IsFrozen() && SleepState.CanSleep(GetKinematicState(), HasStableSleepSupport());
}

bool ISpeedComponent::HasExactStaticRestingSupport() const
{
	return GetKinematicState().Velocity.IsZero() && HasExactStaticFaceSupport();
}

bool ISpeedComponent::HasExactStaticFaceSupport() const
{
	if (!StaticRestingWorld || IsFrozen()) return false;
	const SKinematic& State = GetKinematicState();
	if (!State.AngularVelocity.IsZero() || !State.AngularAcceleration.IsZero()) return false;
	const FVector Load = GetNominalGravityAcceleration();
	if (Load.IsZero() || FVector::DotProduct(State.Velocity, Load) != 0) return false;
	for (const USSubBody* Body : GetSubBodies())
		if (Body && Body->HasExactStaticRestingSupport(*StaticRestingWorld, Load)) return true;
	return false;
}

float ISpeedComponent::GetMaximumCanonicalSupportInterval(float Remaining) const
{
    if(IsPrescribedMotion())return Remaining;
	if (!StaticRestingWorld || IsFrozen()) return Remaining;
	double Candidate = TNumericLimits<double>::Max();
	for (const USSubBody* Body : GetSubBodies())
		if (Body) Candidate = FMath::Min(Candidate, Body->GetStaticSupportStopTimeCandidate());
	if (Candidate >= Remaining) return Remaining;
	double CertifiedTime = TNumericLimits<double>::Max();
	if (GetStaticRestingReaction(&CertifiedTime).IsZero() || CertifiedTime <= 0 || CertifiedTime >= Remaining) return Remaining;
	float Interval = static_cast<float>(CertifiedTime);
	if (Interval < CertifiedTime) Interval = std::nextafter(Interval, FLT_MAX);
	return FMath::Min(Interval, Remaining);
}

FVector ISpeedComponent::GetStaticRestingReaction(double* StopAfterSeconds) const
{
	if (StopAfterSeconds) *StopAfterSeconds = TNumericLimits<double>::Max();
#if !UE_BUILD_SHIPPING
	const auto Observe = [this](EStaticRestingReactionStatus Status)
	{
		if (bObserveStaticRestingReaction) ObserveStaticRestingReaction(Status);
	};
	if (!StaticRestingWorld) { Observe(EStaticRestingReactionStatus::NoWorld); return FVector::ZeroVector; }
#else
	if (!StaticRestingWorld) return FVector::ZeroVector;
#endif
	const SKinematic& State = GetKinematicState();
	// Shape-independent rejection is cheap in the ordinary moving-body path.
	// No closing/separating motion or spin is accepted. Each shape must also
	// certify its material law before admitting tangential motion; no damping
	// or sleep acquisition is performed here.
	if (IsFrozen() || FVector::DotProduct(State.Velocity, State.Acceleration) != 0 || !State.AngularVelocity.IsZero() ||
		!State.AngularAcceleration.IsZero() || State.Acceleration.IsZero())
	{
#if !UE_BUILD_SHIPPING
		Observe(IsFrozen() ? EStaticRestingReactionStatus::Frozen :
			!State.Velocity.IsZero() ? EStaticRestingReactionStatus::Moving :
			!State.AngularVelocity.IsZero() ? EStaticRestingReactionStatus::Spinning :
			!State.AngularAcceleration.IsZero() ? EStaticRestingReactionStatus::AngularLoad :
			EStaticRestingReactionStatus::NoLoad);
#endif
		return FVector::ZeroVector;
	}
	for (const USSubBody* SubBody : GetSubBodies())
	{
		if (SubBody)
		{
			const FVector Reaction = SubBody->GetStaticRestingReaction(*StaticRestingWorld, StopAfterSeconds);
			if (!Reaction.IsZero())
			{
#if !UE_BUILD_SHIPPING
				Observe(EStaticRestingReactionStatus::Supported);
#endif
				return Reaction;
			}
		}
	}
#if !UE_BUILD_SHIPPING
	Observe(EStaticRestingReactionStatus::NoSupport);
#endif
	return FVector::ZeroVector;
}

bool ISpeedComponent::IsSpeedLimitPreservedByExactSupport(float Delta) const
{
	if (!StaticRestingWorld || Delta <= 0 || StaticSupportFrameHorizon < Delta) return false;
	const SKinematic& State = GetKinematicState();
	const double MaxSpeedSquared = FMath::Square(double(GetPhysMaxSpeed()));
	// Squaring a normalized/clamped oblique vector can exceed the squared cap
	// by one ULP (2300 at 40 degrees is a regression). Bound only double
	// arithmetic in the norm comparison; this never changes the velocity.
	const double NormRoundoff = 8 * DBL_EPSILON * FMath::Max(1.0, MaxSpeedSquared);
	if (State.Velocity.SizeSquared() > MaxSpeedSquared + NormRoundoff) return false;
	double StopAfter = TNumericLimits<double>::Max();
	const FVector Reaction = GetStaticRestingReaction(&StopAfter);
	if (Reaction.IsZero()) return false;
	// The admitted law has a straight, constant-acceleration trajectory up to
	// its Coulomb stop, then rest. Its speed norm is convex on that interval,
	// so endpoints suffice. A boundary/hole or incompatible load rejects the
	// support certificate and retains ordinary unconstrained speed limiting.
	const FVector EndVelocity = State.Velocity + (State.Acceleration + Reaction) *
		FMath::Min(double(Delta), StopAfter);
	return EndVelocity.SizeSquared() <= MaxSpeedSquared + NormRoundoff;
}

void ISpeedComponent::GetStaticContactAcceleration(FVector& Linear, FVector& Angular) const
{
	Linear = Angular = FVector::ZeroVector;
	if (!StaticRestingWorld || IsFrozen()) return;
	for (const USSubBody* Body : GetSubBodies())
		if (Body && Body->TryGetStaticContactAcceleration(Linear, Angular)) return;
}

#if !UE_BUILD_SHIPPING
void ISpeedComponent::ObserveSelectedContactFreeAdvanceForTesting(float Seconds, TFunctionRef<void()> Advance)
{
    ObservedContactFreeAdvanceSecondsForTesting = Seconds;
    ON_SCOPE_EXIT { ObservedContactFreeAdvanceSecondsForTesting = 0.f; };
    Advance();
}

namespace
{
bool HasNoActiveIntegrationSupportForTesting(const USpeedWheeledComponent& Car)
{
    const UBoxSubBody* Box = Car.GetHitboxSubBodyForConfiguration();
    if (!Box || Car.HasPendingWheelContacts() || Box->HasPhysicsTickGroundContact()
        || !Box->GetGroundContacts().IsEmpty())
    {
        return false;
    }
    uint32 WheelMask = 0;
    for (const auto& Entry : Car.GetWheelSubBodies())
    {
        const auto* Wheel = Entry.Get();
        const int32 Index = Wheel ? int32(Wheel->Idx()) : INDEX_NONE;
        if (Index < 0 || Index >= 4 || Wheel->IsOnGround() || Wheel->GetFutureHit().bHit)
        {
            return false;
        }
        // CurrentHit is retained across frames and is not an active support.
        const auto& Hit = Wheel->GetHit();
        if (Hit.bHit && Hit.FrameTag == Car.NumFrame())
        {
            return false;
        }
        const uint32 Bit = 1u << Index;
        if ((WheelMask & Bit) != 0u)
        {
            return false;
        }
        WheelMask |= Bit;
    }
    return WheelMask == 15u;
}
}
#endif

void ISpeedComponent::IntegrateKinematics(const float& SubDelta)
{
    Speed::PreparedExecution::FNativeIntegrationPathValues NativePath;NativePath.Delta=SubDelta;
    const auto postIntegrate=[&]()
    {
        Speed::PreparedExecution::FOrdinaryOwnerProbePhaseScope probes(
            Speed::PreparedExecution::ENativeOwnerProbePhase::PostIntegrate,*this,SubDelta);
        PostIntegrateKinematics(SubDelta);probes.Returned();
    };
    const auto projectEstablished=[&](float actualDelta)
    {
        // This is the actual internal integration projection, with its own
        // lexical identity. It is not the world's later final projection.
        Speed::PreparedExecution::FOrdinaryOwnerProbePhaseScope probes(
            Speed::PreparedExecution::ENativeOwnerProbePhase::IntegrationProjection,*this,actualDelta);
        const bool projected=ProjectEstablishedStaticContacts(actualDelta);
        probes.Returned();return projected;
    };
    if (IsFrozen())
    {
        NativePath.Path=Speed::PreparedExecution::ENativeIntegrationPath::Frozen;
        Speed::PreparedExecution::FStepScope::ObserveOrdinaryIntegrationPath(*this,NativePath);return;
    }
    if (SubDelta <= 0.f)
    {
        NativePath.Path=Speed::PreparedExecution::ENativeIntegrationPath::NonpositiveDelta;
        Speed::PreparedExecution::FStepScope::ObserveOrdinaryIntegrationPath(*this,NativePath);return;
    }

    // A mechanical track is kinematically imposed. Static support, friction
    // stop events, transport and depenetration cannot deflect it; evaluating
    // those free-body routines on large authored movers was pure overhead.
    if(IsPrescribedMotion())
    {
        postIntegrate();
        Speed::PreparedExecution::FStepScope::ObserveOrdinaryIntegrationStage(*this,Speed::PreparedExecution::ENativeIntegrationStage::PostReturn,SubDelta);
        NativePath.Path=Speed::PreparedExecution::ENativeIntegrationPath::Prescribed;
        Speed::PreparedExecution::FStepScope::ObserveOrdinaryIntegrationPath(*this,NativePath);return;
    }

	// Apply only during this segment. Restoring the external load afterwards
	// lets a later TOI impulse/torque release support immediately in this frame.
	double StopAfterSeconds = TNumericLimits<double>::Max();
    FVector RestingReaction = GetStaticRestingReaction(&StopAfterSeconds);
    FVector AngularReaction = FVector::ZeroVector;
    if (RestingReaction.IsZero())
    {NativePath.ContactReactionCalled=true;GetStaticContactAcceleration(RestingReaction, AngularReaction);}
    NativePath.ReactionsComputed=true;NativePath.RestingReaction=RestingReaction;
    NativePath.AngularReaction=AngularReaction;NativePath.StopAfterSeconds=StopAfterSeconds;
	if (!RestingReaction.IsZero()) SetPhysAcceleration(GetPhysAcceleration() + RestingReaction);
	if (!AngularReaction.IsZero()) SetPhysAngularAcceleration(GetPhysAngularAcceleration() + AngularReaction);
	ON_SCOPE_EXIT
	{
		if (!RestingReaction.IsZero() || !AngularReaction.IsZero())
		{
            Speed::PreparedExecution::FStepScope::BeginOrdinaryIntegrationRestoration(*this);
            SetPhysAcceleration(GetPhysAcceleration() - RestingReaction);
            SetPhysAngularAcceleration(GetPhysAngularAcceleration() - AngularReaction);
            UpdateSubBodiesKinematics();
            Speed::PreparedExecution::FStepScope::EndOrdinaryIntegrationRestoration(*this,SubDelta);
		}
	};

	if (!RestingReaction.IsZero() && StopAfterSeconds <= SubDelta)
	{
		// Integrate the exact Coulomb stop event. The remainder of this float
		// interval is rest, not reversed slip; no velocity threshold or sleep
		// is involved. The world split CCD at this event before reaching here.
		SKinematic State = GetKinematicState();
		State.Location += State.Velocity * (0.5 * StopAfterSeconds);
		State.Velocity = FVector::ZeroVector;
		SetKinematicState(State);
#if !UE_BUILD_SHIPPING
	if (IsPhysicsPhaseObservationEnabled())
		ObservePhysicsPhase(ESpeedPhysicsObservationPhase::PostForcePredictor, SubDelta);
#endif
		UpdateSubBodiesKinematics();
        const bool NativeProjected=projectEstablished(SubDelta);
        Speed::PreparedExecution::FStepScope::ObserveOrdinaryIntegrationStage(*this,Speed::PreparedExecution::ENativeIntegrationStage::ProjectionReturn,SubDelta,INDEX_NONE,0,NativeProjected);
        postIntegrate();
        Speed::PreparedExecution::FStepScope::ObserveOrdinaryIntegrationStage(*this,Speed::PreparedExecution::ENativeIntegrationStage::PostReturn,SubDelta);
        NativePath.Path=Speed::PreparedExecution::ENativeIntegrationPath::CoulombStop;
        Speed::PreparedExecution::FStepScope::ObserveOrdinaryIntegrationPath(*this,NativePath);return;
	}

    const bool NativeSleeping=IsPhysicsSleeping();
    NativePath.SleepingComputed=true;NativePath.SleepingResult=NativeSleeping;
    if (NativeSleeping)
    {
#if !UE_BUILD_SHIPPING
		++Speed::FSimulationSleepState::ThreadIntegrationSkips();
#endif
#if !UE_BUILD_SHIPPING
	if (IsPhysicsPhaseObservationEnabled())
		ObservePhysicsPhase(ESpeedPhysicsObservationPhase::PostForcePredictor, SubDelta);
#endif
		// Keep support bookkeeping and all collision detection alive. Only the
		// unchanged rigid pose and its redundant transport/projection are skipped.
        postIntegrate();
        Speed::PreparedExecution::FStepScope::ObserveOrdinaryIntegrationStage(*this,Speed::PreparedExecution::ENativeIntegrationStage::PostReturn,SubDelta);
        NativePath.Path=Speed::PreparedExecution::ENativeIntegrationPath::Sleeping;
        Speed::PreparedExecution::FStepScope::ObserveOrdinaryIntegrationPath(*this,NativePath);return;
    }

    bool bRequiresContactTransport = false;
	for (const USSubBody* SubBody : GetSubBodies())
	{
		if (SubBody && SubBody->RequiresEstablishedStaticContactTransport())
		{
			bRequiresContactTransport = true;
			break;
		}
	}

	// A curved established contact cannot be integrated as one straight chord
	// followed by a depenetration at its end: that freezes one tangent normal
	// over the whole interval. Transport it through a bounded deterministic set
	// of stages instead. Each stage samples the analytical provider again, so
	// pose feasibility and the unilateral velocity reaction follow the changing
	// surface normal during this very SubDelta.
	constexpr float ContactTransportStepSeconds = 1.0f / 1200.0f;
	constexpr int32 MaximumContactTransportSteps = 4;
	const int32 TransportSteps = bRequiresContactTransport
		? FMath::Clamp(
			FMath::CeilToInt(SubDelta / ContactTransportStepSeconds),
			1, MaximumContactTransportSteps)
		: 1;
	const float TransportDelta = SubDelta / static_cast<float>(TransportSteps);
    NativePath.TransportComputed=true;NativePath.RequiresTransport=bRequiresContactTransport;
    NativePath.TransportSteps=TransportSteps;NativePath.TransportDelta=TransportDelta;
#if !UE_BUILD_SHIPPING
    const auto* AngularProofCar = ObservedContactFreeAdvanceSecondsForTesting == TransportDelta
        && !bRequiresContactTransport && RestingReaction.IsZero() && AngularReaction.IsZero()
        ? AsWheeledPhysicsComponent() : nullptr;
    TOptional<SKinematic> AngularProofStart;
    TOptional<SKinematic> AngularProofEnd;
    if (AngularProofCar && HasNoActiveIntegrationSupportForTesting(*AngularProofCar))
    {
        AngularProofStart.Emplace(GetKinematicState());
    }
#endif
	for (int32 Step = 0; Step < TransportSteps; ++Step)
	{
        Speed::PreparedExecution::FStepScope::ObserveOrdinaryIntegrationStage(*this,Speed::PreparedExecution::ENativeIntegrationStage::PrimitiveEnter,TransportDelta,Step,TransportSteps);
		IntegrateKinematicsPrv(TransportDelta);
        Speed::PreparedExecution::FStepScope::ObserveOrdinaryIntegrationStage(*this,Speed::PreparedExecution::ENativeIntegrationStage::PrimitiveReturn,TransportDelta,Step,TransportSteps);
#if !UE_BUILD_SHIPPING
        if (AngularProofStart.IsSet())
        {
            AngularProofEnd.Emplace(GetKinematicState());
        }
#endif

		// Enforce limits directly on the canonical COM state.
		SetPhysCOMVelocity(GetPhysCOMVelocity());
		SetPhysAngularVelocity(GetPhysAngularVelocity());

		UpdateSubBodiesKinematics();
        const bool NativeProjected=projectEstablished(TransportDelta);
        Speed::PreparedExecution::FStepScope::ObserveOrdinaryIntegrationStage(*this,Speed::PreparedExecution::ENativeIntegrationStage::ProjectionReturn,TransportDelta,Step,TransportSteps,NativeProjected);
#if !UE_BUILD_SHIPPING
        if (NativeProjected)
        {
            AngularProofEnd.Reset();
        }
#endif
	}

	// update physics state after integrating kinematics to the time of impact (e.g update suspension traces for wheels, update hit info for hitboxes, etc.)
	postIntegrate();
#if !UE_BUILD_SHIPPING
    if (AngularProofCar && AngularProofStart.IsSet() && AngularProofEnd.IsSet()
        && HasNoActiveIntegrationSupportForTesting(*AngularProofCar))
    {
        const auto& Packet = AngularProofCar->GetCanonicalInputSnapshot();
        const auto& Final = GetKinematicState();
        const auto& Begin = AngularProofStart.GetValue();
        const auto& End = AngularProofEnd.GetValue();
        const uint64 Actor = GetPublishedSimulationStableId();
        using namespace Speed::Testing;
        if (Packet && Actor && IsOnlySpinRounding(Begin.AngularAcceleration * double(TransportDelta), Begin.AngularVelocity)
            && IsOnlySpinRounding(End.AngularAcceleration * double(TransportDelta), End.AngularVelocity)
            && IsOnlySpinRounding(Begin.AngularVelocity - End.AngularVelocity, End.AngularVelocity)
            && IsOnlySpinRounding(End.AngularVelocity - Final.AngularVelocity, End.AngularVelocity)
            && End.Rotation == Final.Rotation)
        {
            const auto& Input = Packet->Input.GetData();
            if (Input.ConsumptionFrame == RequestedAngularAdvanceFrameForTesting
                && Input.SourceSequence == NumFrame() && Input.StreamEpoch.Value != 0u)
            {
                FContactFreeAngularAdvanceForTesting Observed{
                    Input.ConsumptionFrame, Actor, Input.StreamEpoch.Value, Input.SourceSequence,
                    TransportDelta, Begin.Rotation, End.Rotation, Begin.AngularVelocity};
                // The second part of a step goes on from the first one. Otherwise its own duration shows that it is not a whole step.
                if (const auto& Part = ContactFreeAngularAdvanceForTesting; Part.IsSet() && Part->Canonical == Observed.Canonical
                    && Part->Sequence == Observed.Sequence && Part->After == Observed.Before
                    && IsOnlySpinRounding(Part->AngularVelocity - Observed.AngularVelocity, Observed.AngularVelocity))
                {
                    Observed.Before = Part->Before;
                    Observed.Seconds += Part->Seconds;
                }
                ContactFreeAngularAdvanceForTesting = Observed;
            }
        }
    }
#endif
    Speed::PreparedExecution::FStepScope::ObserveOrdinaryIntegrationStage(*this,Speed::PreparedExecution::ENativeIntegrationStage::PostReturn,SubDelta);
    NativePath.Path=Speed::PreparedExecution::ENativeIntegrationPath::Transport;
    Speed::PreparedExecution::FStepScope::ObserveOrdinaryIntegrationPath(*this,NativePath);
    // UE_LOG(LogTemp, Log, TEXT("[IntegrateKinematics] NumFrame = %d, SubDelta = %f. Kinematics = %s"), NumFrame(), SubDelta, *GetKinematicState().ToString());
}

bool ISpeedComponent::ProjectEstablishedStaticContacts(const float& Delta)
{
    if(IsPrescribedMotion())return false;
	bool bProjected = false;
	for (USSubBody* SubBody : GetSubBodies())
	{
		if (SubBody && SubBody->ProjectEstablishedStaticContact(Delta))
		{
			bProjected = true;
		}
	}
	if (bProjected)
	{
		UpdateSubBodiesKinematics();
	}
	return bProjected;
}

ISpeedComponent::FMotionAside ISpeedComponent::PutMotionAside()
{
    SKinematic State = GetKinematicState();
    const FMotionAside Aside{ State.Velocity, State.AngularVelocity, State.Acceleration, State.AngularAcceleration };
    State.Velocity = State.AngularVelocity = State.Acceleration = State.AngularAcceleration = FVector::ZeroVector;
    SetKinematicState(State);
    UpdateSubBodiesKinematics();
    return Aside;
}

void ISpeedComponent::GiveMotionBack(const FMotionAside& Aside)
{
    SKinematic State = GetKinematicState();
    const auto Back = [](FVector& Now, const FVector& Before) { Now = Now.IsZero() ? Before : Now + Before; };
    Back(State.Velocity, Aside.Velocity);
    Back(State.AngularVelocity, Aside.AngularVelocity);
    Back(State.Acceleration, Aside.Acceleration);
    Back(State.AngularAcceleration, Aside.AngularAcceleration);
    SetKinematicState(State);
    UpdateSubBodiesKinematics();
}

void ISpeedComponent::UpdateSubBodiesKinematics()
{
    // Every child observes the same parent state; derive origin from COM once.
    const SKinematic OriginState = GetOriginKinematicState();
    Speed::PreparedExecution::FNativePlanarResponseCommitScope::BeforeChildSync(*this,OriginState);
    for (USSubBody* SubBody : GetSubBodies())
    {
        SubBody->UpdateKinematicsFromOwner(OriginState);
    }
    Speed::PreparedExecution::FStepScope::ObserveOrdinaryIntegrationChildSync(*this,OriginState);
}

SKinematic ISpeedComponent::GetOriginKinematicState() const
{
	return GetOriginKinematicStateForFrame(NumFrame());
}

namespace Speed
{
FKinematicState CalculateOriginKinematicStateValues(const FKinematicState& com,FVector localCOM)
{
    FKinematicState origin=com;const FOriginKinematicView view(com,localCOM);
    origin.Location=view.Location();origin.Velocity=view.Velocity();origin.Acceleration=view.Acceleration();return origin;
}
}
SKinematic ISpeedComponent::GetOriginKinematicStateForFrame(const unsigned int& NumFrameToRead) const
{
	const SKinematic& COMState = GetKinematicStateForFrame(NumFrameToRead);
	return Speed::CalculateOriginKinematicStateValues(COMState,GetPhysCenterOfMassLocal());
}

void ISpeedComponent::ResetForFrame(const float& Delta)
{
	FrameStepsPerSecond = Speed::SimUtils::ComputePhysicsFPS(Delta);
	for (int32 ConstraintIdx = PhysicalConstraints.Num() - 1; ConstraintIdx >= 0; --ConstraintIdx)
	{
		FPhysicalContactConstraint& Constraint = PhysicalConstraints[ConstraintIdx];

		if (!Constraint.bPersistent)
		{
			PhysicalConstraints.RemoveAtSwap(ConstraintIdx);
			continue;
		}

		Constraint.FramesSinceSeen++;
		if (Constraint.FramesSinceSeen > MaxConstraintPersistenceFrames ||
			!IsPhysicalConstraintStillRelevant(Constraint))
		{
			PhysicalConstraints.RemoveAtSwap(ConstraintIdx);
		}
	}

	for (USSubBody* SubBody : GetSubBodies())
	{
		SubBody->ResetForFrame(Delta);
	}
}

SComponentTOI ISpeedComponent::SweepTOISubBodies(
	const float& RemainingDelta, const float& LastSubDelta
#if !UE_BUILD_SHIPPING
	, const bool bCaptureDiagnostics
#endif
)
{
	// CCD predicts from the same constrained acceleration as integration, but
	// no reaction is cached across a collision, teleport or force change.
	FVector RestingReaction = GetStaticRestingReaction();
	FVector AngularReaction = FVector::ZeroVector;
	if (RestingReaction.IsZero()) GetStaticContactAcceleration(RestingReaction, AngularReaction);
    Speed::PreparedExecution::FStepScope::ValidateTerminalRsReactions(*this,RestingReaction,AngularReaction);
    Speed::PreparedExecution::FStepScope::ObserveOrdinarySweepReactions(*this,RestingReaction,AngularReaction);
	if (!RestingReaction.IsZero() || !AngularReaction.IsZero())
	{
		SetPhysAcceleration(GetPhysAcceleration() + RestingReaction);
		SetPhysAngularAcceleration(GetPhysAngularAcceleration() + AngularReaction);
		UpdateSubBodiesKinematics();
	}
	ON_SCOPE_EXIT
	{
		if (!RestingReaction.IsZero() || !AngularReaction.IsZero())
		{
			SetPhysAcceleration(GetPhysAcceleration() - RestingReaction);
			SetPhysAngularAcceleration(GetPhysAngularAcceleration() - AngularReaction);
			UpdateSubBodiesKinematics();
		}
	};
    // The hit names the other shape relative to Sweeper. Reorient all
    // body-owned fields if PickResolver selects that other shape.
    const auto ReorientForResolver = [](SHitResult& Hit, USSubBody* Sweeper, USSubBody* Resolver)
    {
        if (!Resolver || Resolver == Sweeper) return;
        Hit.ImpactNormal *= -1.f;
        Swap(Hit.ContactPointThis, Hit.ContactPointOther);
        Swap(Hit.ContactFeatureThis, Hit.ContactFeatureOther);
        Swap(Hit.ContactFeatureIndexThis, Hit.ContactFeatureIndexOther);
        Hit.Component = Sweeper;
        Hit.SubBody = Sweeper;
    };
    SComponentTOI Best;
    Best.bHit = false;
    Best.TOI = RemainingDelta;

    const TArray<USSubBody*>& InSubBodies = GetSubBodies();
    Speed::PreparedExecution::FComponentSweepScope PreparedSweep(*this);

#if !UE_BUILD_SHIPPING
	int32 DiagnosticSweepOrder = INDEX_NONE;
#endif
    for (int32 BodyIndex=0;BodyIndex<InSubBodies.Num();++BodyIndex)
    {
        USSubBody* Sweeper=InSubBodies[BodyIndex];
        PreparedSweep.BeginBody(BodyIndex,Sweeper);
#if !UE_BUILD_SHIPPING
		if (bCaptureDiagnostics)
		{
			++DiagnosticSweepOrder;
		}
#endif
        if (!Sweeper) {PreparedSweep.ObserveBody(nullptr,false,RemainingDelta);continue;}

        float TOI = RemainingDelta;
        constexpr float MinSubDelta = 0.0f;
        // if (LastSubDelta > MinSubDelta)
        {
            const bool ReportedHit=Sweeper->SweepTOI(RemainingDelta, TOI);
            // Collect BEFORE both false-return and TOI-winner pruning.
            PreparedSweep.ObserveBody(Sweeper,ReportedHit,TOI);
            if(!ReportedHit)continue;
        }
        /*else if (Sweeper->WillHit())
        {
			TOI = Sweeper->GetFutureTOI();
        }*/

#if !UE_BUILD_SHIPPING
		if (bCaptureDiagnostics)
		{
			const SHitResult& DiagnosticHit = Sweeper->GetFutureHit();
			USSubBody* DiagnosticResolver = USSubBody::PickResolver(
				Sweeper, DiagnosticHit.SubBody.Get());
			SSubBodyTOIDiagnostic& Diagnostic = Best.DiagnosticCandidates.AddDefaulted_GetRef();
			Diagnostic.SweepOrder = DiagnosticSweepOrder;
			Diagnostic.TOI = TOI;
			Diagnostic.Sweeper = Sweeper;
			Diagnostic.Resolver = DiagnosticResolver;
			Diagnostic.Hit = DiagnosticHit;
			ReorientForResolver(Diagnostic.Hit, Sweeper, DiagnosticResolver);
		}
#endif

        if (!Speed::ShouldSelectSweepTOI(TOI, Best.TOI, Best.bHit))
            continue;

        const SHitResult& H = Sweeper->GetFutureHit();
        USSubBody* OtherSB = H.SubBody.Get();
        USSubBody* Resolver = USSubBody::PickResolver(Sweeper, OtherSB);

        SHitResult HR = H;

        ReorientForResolver(HR, Sweeper, Resolver);

        Best.bHit = true;
        Best.TOI = TOI;
        Best.Resolver = Resolver;
        Best.Hit = HR;
#if !UE_BUILD_SHIPPING
		if (bCaptureDiagnostics)
		{
			Best.DiagnosticBestCandidate = Best.DiagnosticCandidates.Num() - 1;
		}
#endif
        if(HR.PreparedGroundEvidence)
            throw std::runtime_error("Prepared static full event identity consumer is not installed");
        Best.PairKey = USSubBody::MakeComponentSweepPairKey(Resolver ? Resolver : Sweeper, HR, StaticRestingWorld!=nullptr);
        PreparedSweep.ObserveWinner(BodyIndex,H,HR,Best.Resolver,Resolver,Best.PairKey);
    }

    Best.PreparedEvidence=PreparedSweep.Finish(Best);
    return Best;
}

void ISpeedComponent::AddExternalSubBodies(const TArray<USSubBody*>& ExtSubBodies)
{
    const TArray<USSubBody*>& InSubBodies = GetSubBodies();
    for (USSubBody* SubBody : InSubBodies)
    {
        if (SubBody)
        {
            SubBody->AddExternalSubBodies(ExtSubBodies);
        }
    }
}

void ISpeedComponent::RemoveExternalSubBodies(const TArray<USSubBody*>& ExtSubBodies)
{
    const TArray<USSubBody*>& InSubBodies = GetSubBodies();
    for (USSubBody* SubBody : InSubBodies)
    {
        if (SubBody)
        {
            SubBody->RemoveExternalSubBodies(ExtSubBodies);
        }
    }
}

void ISpeedComponent::PostPhysicsUpdate(const float& delta)
{
	ON_SCOPE_EXIT { SetStaticCollisionWorldForFrame(nullptr); };
	// reset accelerations after physics update so that they can be set again during the next tick
	SetPhysAcceleration(FVector::ZeroVector);
	SetPhysAngularAcceleration(FVector::ZeroVector);

	const TArray<USSubBody*>& InSubBodies = GetSubBodies();
    for (USSubBody* SubBody : InSubBodies)
    {
        if (SubBody)
        {
            SubBody->PostPhysicsUpdate();
        }
	}

    PostPhysicsUpdatePrv(delta);
	SleepState.ObserveCompletedPose(GetKinematicState());
}

// ===================== Kinematics getters and setters =================
FVector ISpeedComponent::GetPhysLocation() const
{
	// Keep the historical-frame selection used by the complete origin getter.
	const SKinematic& COMState = GetKinematicStateForFrame(NumFrame());
	return FOriginKinematicView(COMState, GetPhysCenterOfMassLocal()).Location();
}

void ISpeedComponent::SetPhysCOMLocation(const FVector& NewCOMLocation)
{
	SKinematic K = GetKinematicState();
	K.Location = NewCOMLocation;
	SetKinematicState(K);
}

void ISpeedComponent::SetPhysLocation(const FVector& NewLocation)
{
	SetPhysCOMLocation(NewLocation + GetPhysRotation().RotateVector(GetPhysCenterOfMassLocal()));
}

const FQuat& ISpeedComponent::GetPhysRotation() const
{
    return GetKinematicState().Rotation;
}

void ISpeedComponent::SetPhysRotation(const FQuat& NewRotation)
{
    SKinematic K = GetKinematicState();
    K.Rotation = NewRotation;
	SetKinematicState(K);
}

void ISpeedComponent::SetPhysRotationPreserveCOM(const FQuat& NewRotation)
{
	// Rotation is stored at the COM, so it already preserves both COM position
	// and COM velocity. The origin is derived after the rotation changes.
	SetPhysRotation(NewRotation);
}

FVector ISpeedComponent::GetPhysVelocity() const
{
	const SKinematic& COMState = GetKinematicStateForFrame(NumFrame());
	return FOriginKinematicView(COMState, GetPhysCenterOfMassLocal()).Velocity();
}

void ISpeedComponent::SetPhysVelocity(const FVector& NewVelocity)
{
	if (IsFrozen())
	{
		return;
	}

	const FVector OriginToCOM = GetPhysRotation().RotateVector(GetPhysCenterOfMassLocal());
	SetPhysCOMVelocity(NewVelocity + FVector::CrossProduct(GetPhysAngularVelocity(), OriginToCOM));
}

void ISpeedComponent::SetPhysCOMVelocity(const FVector& NewCOMVelocity)
{
	if (IsFrozen())
	{
		return;
	}

	const auto ActualMaxSpeed = GetPhysMaxSpeed();
	const FVector ClampedCOMVelocity = NewCOMVelocity.GetClampedToMaxSize(ActualMaxSpeed);
    Speed::PreparedExecution::FNativePlanarResponseCommitScope::ObserveNativeClamp(*this,NewCOMVelocity,double(ActualMaxSpeed),ClampedCOMVelocity,false);
	SetPhysCOMVelocityRaw(ClampedCOMVelocity);
}

FVector ISpeedComponent::GetPhysVelocityAtPoint(const FVector& Point) const
{
    // v + w x r
    const FVector R = Point - GetPhysCOM();
    return GetPhysCOMVelocity() + FVector::CrossProduct(GetPhysAngularVelocity(), R);
}

const FVector& ISpeedComponent::GetPhysCOMVelocity() const
{
	return GetKinematicState().Velocity;
}

const FVector& ISpeedComponent::GetPhysAngularVelocity() const
{
	return GetKinematicState().AngularVelocity;
}

void ISpeedComponent::SetPhysAngularVelocity(const FVector& NewAngularVelocity)
{
	if (IsFrozen())
	{
		return;
	}
	const auto ActualMaxAngularSpeed = GetPhysMaxAngularSpeed();
    const FVector ClampedAngularVelocity = NewAngularVelocity.GetClampedToMaxSize(ActualMaxAngularSpeed);
    Speed::PreparedExecution::FNativePlanarResponseCommitScope::ObserveNativeClamp(*this,NewAngularVelocity,double(ActualMaxAngularSpeed),ClampedAngularVelocity,true);
    SetPhysAngularVelocityRaw(ClampedAngularVelocity);
}

void ISpeedComponent::SetPhysVelocityAtPoint(const FVector& NewVelocity, const FVector& Point)
{
    // v + w x r
    const FVector R = Point - GetPhysCOM();
    const FVector NewAngularVelocity = FVector::CrossProduct(R, NewVelocity - GetPhysCOMVelocity()).GetSafeNormal() * GetPhysAngularVelocity().Size();
    SetPhysAngularVelocity(NewAngularVelocity);
    SetPhysCOMVelocity(NewVelocity - FVector::CrossProduct(NewAngularVelocity, R));
}

const FVector& ISpeedComponent::GetPhysAcceleration() const
{
    return GetKinematicState().Acceleration;
}

const FVector& ISpeedComponent::GetPhysAngularAcceleration() const
{
	return GetKinematicState().AngularAcceleration;
}

void ISpeedComponent::SetPhysAcceleration(const FVector& NewAcceleration)
{
	if (IsFrozen())
	{
		return;
	}

    SKinematic K = GetKinematicState();
    K.Acceleration = NewAcceleration;
	SetKinematicState(K);
}

void ISpeedComponent::SetPhysAngularAcceleration(const FVector& NewAngularAcceleration)
{
	if (IsFrozen())
	{
		return;
	}

    SKinematic K = GetKinematicState();
    K.AngularAcceleration = NewAngularAcceleration;
	SetKinematicState(K);
}

FVector ISpeedComponent::GetPhysAccelerationAtPoint(const FVector& Point) const
{
    // a + alpha x r + w x (w x r)
    const FVector R = Point - GetPhysCOM();
    return GetPhysAcceleration() + FVector::CrossProduct(GetPhysAngularAcceleration(), R) + FVector::CrossProduct(GetPhysAngularVelocity(), FVector::CrossProduct(GetPhysAngularVelocity(), R));
}

void ISpeedComponent::AddPhysVelocity(const FVector& DeltaVelocity)
{
	FVector ProjectedDeltaVelocity = DeltaVelocity;
	ProjectLinearDeltaAgainstConstraints(ProjectedDeltaVelocity);
	SetPhysCOMVelocity(GetPhysCOMVelocity() + ProjectedDeltaVelocity);
}

FVector ISpeedComponent::AddPhysLocation(const FVector& DeltaLocation)
{
	FVector ProjectedDeltaLocation = DeltaLocation;
	ProjectLinearDeltaAgainstConstraints(ProjectedDeltaLocation);
	if (!ProjectedDeltaLocation.IsNearlyZero())
	{
		SetPhysCOMLocation(GetPhysCOM() + ProjectedDeltaLocation);
	}
	return ProjectedDeltaLocation;
}

FQuat ISpeedComponent::AddPhysRotation(const FQuat& DeltaRotation)
{
	FQuat NormalizedDeltaRotation = DeltaRotation.GetNormalized();
	if (NormalizedDeltaRotation.Equals(FQuat::Identity))
	{
		return FQuat::Identity;
	}

	FVector Axis = FVector::ZeroVector;
	float Angle = 0.f;
	NormalizedDeltaRotation.ToAxisAndAngle(Axis, Angle);
	if (!Axis.Normalize())
	{
		return FQuat::Identity;
	}

	if (Angle > PI)
	{
		Angle -= 2.f * PI;
	}

	FVector DeltaAngular = Axis * Angle;
	ProjectAngularDeltaAgainstConstraints(DeltaAngular);

	const float ProjectedAngle = DeltaAngular.Size();
	if (ProjectedAngle <= KINDA_SMALL_NUMBER)
	{
		return FQuat::Identity;
	}

	const FQuat AppliedDeltaRotation(DeltaAngular / ProjectedAngle, ProjectedAngle);
	SetPhysRotation((GetPhysRotation() * AppliedDeltaRotation).GetNormalized());
	return AppliedDeltaRotation;
}
void ISpeedComponent::AddPhysAngularVelocity(const FVector& DeltaAngularVelocity)
{
	FVector ProjectedDeltaAngularVelocity = DeltaAngularVelocity;
	ProjectAngularDeltaAgainstConstraints(ProjectedDeltaAngularVelocity);
	SetPhysAngularVelocity(GetPhysAngularVelocity() + ProjectedDeltaAngularVelocity);
}

void ISpeedComponent::AddPhysAcceleration(const FVector& DeltaAcceleration)
{
	FVector ProjectedDeltaAcceleration = DeltaAcceleration;
	if (CVarIAmSpeedContactAnswersOnlyApproach.GetValueOnAnyThread() != 0)
	{
		ProjectAccelerationAgainstConstraints(ProjectedDeltaAcceleration);
	}
	else
	{
		ProjectLinearDeltaAgainstConstraints(ProjectedDeltaAcceleration);
	}
    SetPhysAcceleration(GetPhysAcceleration() + ProjectedDeltaAcceleration);
}

void ISpeedComponent::AddPhysAngularAcceleration(const FVector& DeltaAngularAcceleration)
{
	FVector ProjectedDeltaAngularAcceleration = DeltaAngularAcceleration;
	ProjectAngularDeltaAgainstConstraints(ProjectedDeltaAngularAcceleration);
    SetPhysAngularAcceleration(GetPhysAngularAcceleration() + ProjectedDeltaAngularAcceleration);
}

void ISpeedComponent::AddPhysAngularAccelerationLocal(const FVector& LocalAngularAccel)
{
    // alpha_world = R * alpha_local
    const FQuat Rot = GetPhysRotation();
    const FVector DeltaAngularAccelWorld = Rot.RotateVector(LocalAngularAccel);
	AddPhysAngularAcceleration(DeltaAngularAccelWorld);
}

void ISpeedComponent::AddPhysImpulseAtPoint(const FVector& Impulse, const FVector& Point, const USolidSubBody* SubBody)
{
    // delta v = impulse / mass
    float PhysMass = GetPhysMass() > 0.f ? GetPhysMass() : 1.f; // avoid divide by zero
    FVector DeltaV = Impulse / PhysMass;
    // delta w = I^-1 * (r x impulse)
	const FVector COM = GetPhysCOM();
    const FVector R = Point - COM;
	const FMatrix WorldInvInertiaTensor = SubBody? SubBody->ComputeWorldInvInertiaTensor() : ComputeWorldInvInertiaTensor();
    FVector DeltaW = WorldInvInertiaTensor.TransformVector(FVector::CrossProduct(R, Impulse));

	ProjectPointPairAgainstConstraints(DeltaV, DeltaW, CVarIAmSpeedSphereStaticImpulseKeepsSpin.GetValueOnAnyThread() != 0, true);
	const FVector NewCOMVelocity = GetPhysCOMVelocity() + DeltaV;
	SetPhysAngularVelocityRaw((GetPhysAngularVelocity() + DeltaW).GetClampedToMaxSize(GetPhysMaxAngularSpeed()));
	SetPhysCOMVelocity(NewCOMVelocity);
}

void ISpeedComponent::AddPhysImpulseBatchAtPoints(
	const TArray<FVector>& Impulses, const TArray<FVector>& WorldPoints,
	const USolidSubBody* SubBody)
{
	if (Impulses.Num() == 0 || Impulses.Num() != WorldPoints.Num())
	{
		return;
	}

	const float PhysMass = GetPhysMass() > 0.f ? GetPhysMass() : 1.f;
	const FVector COM = GetPhysCOM();
	const FMatrix WorldInvInertiaTensor = SubBody
		? SubBody->ComputeWorldInvInertiaTensor() : ComputeWorldInvInertiaTensor();
	FVector DeltaV = FVector::ZeroVector;
	FVector DeltaW = FVector::ZeroVector;
	for (int32 Index = 0; Index < Impulses.Num(); ++Index)
	{
		DeltaV += Impulses[Index] / PhysMass;
		DeltaW += WorldInvInertiaTensor.TransformVector(FVector::CrossProduct(
			WorldPoints[Index] - COM, Impulses[Index]));
	}

	// The complete point-impulse set is one physical transaction. Projecting
	// each wheel separately makes the result depend on wheel iteration order.
	ProjectPointDeltaAgainstConstraints(DeltaV, DeltaW);
	SetPhysAngularVelocityRaw((GetPhysAngularVelocity() + DeltaW)
		.GetClampedToMaxSize(GetPhysMaxAngularSpeed()));
	SetPhysCOMVelocity(GetPhysCOMVelocity() + DeltaV);
}

void ISpeedComponent::AddPhysForceAtPoint(const FVector& Force, const FVector& WorldPoint, const USolidSubBody* SubBody)
{
    // F = m * a => a = F / m
    float PhysMass = GetPhysMass() > 0.f ? GetPhysMass() : 1.f; // avoid divide by zero
    FVector DeltaA = Force / PhysMass;
    // alpha = I^-1 * (r x F)
	const FVector COM = GetPhysCOM();
    const FVector R = WorldPoint - COM;
	const FMatrix WorldInvInertiaTensor = SubBody? SubBody->ComputeWorldInvInertiaTensor() : ComputeWorldInvInertiaTensor();
    FVector DeltaAlpha = WorldInvInertiaTensor.TransformVector(FVector::CrossProduct(R, Force));

	ProjectPointPairAgainstConstraints(DeltaA, DeltaAlpha, CVarIAmSpeedSphereStaticContactKeepsSpin.GetValueOnAnyThread() != 0, false);
    SetPhysAcceleration(GetPhysAcceleration() + DeltaA);
	SetPhysAngularAcceleration(GetPhysAngularAcceleration() + DeltaAlpha);
}

void ISpeedComponent::AddPhysForceBatchAtPoints(
	const TArray<FVector>& Forces, const TArray<FVector>& WorldPoints,
	const USolidSubBody* SubBody)
{
	if (Forces.Num() == 0 || Forces.Num() != WorldPoints.Num())
	{
		return;
	}

	const float PhysMass = GetPhysMass() > 0.f ? GetPhysMass() : 1.f;
	const FVector COM = GetPhysCOM();
	const FMatrix WorldInvInertiaTensor = SubBody
		? SubBody->ComputeWorldInvInertiaTensor() : ComputeWorldInvInertiaTensor();
	FVector DeltaA = FVector::ZeroVector;
	FVector DeltaAlpha = FVector::ZeroVector;
	for (int32 Index = 0; Index < Forces.Num(); ++Index)
	{
		DeltaA += Forces[Index] / PhysMass;
		DeltaAlpha += WorldInvInertiaTensor.TransformVector(FVector::CrossProduct(
			WorldPoints[Index] - COM, Forces[Index]));
	}

	ProjectPointDeltaAgainstConstraints(DeltaA, DeltaAlpha);
	SetPhysAcceleration(GetPhysAcceleration() + DeltaA);
	SetPhysAngularAcceleration(GetPhysAngularAcceleration() + DeltaAlpha);
}

void ISpeedComponent::SetPhysCOMVelocityRaw(const FVector& NewVelocity)
{
    SKinematic K = GetKinematicState();
    K.Velocity = NewVelocity;
	SetKinematicState(K);
}

void ISpeedComponent::SetPhysAngularVelocityRaw(const FVector& NewAngularVelocity)
{
    SKinematic K = GetKinematicState();
    K.AngularVelocity = NewAngularVelocity;
	SetKinematicState(K);
}

void ISpeedComponent::RegisterPhysicalConstraint(const FPhysicalContactConstraint& Constraint)
{
	if (!Constraint.IsValid())
	{
		return;
	}

	FPhysicalContactConstraint NewConstraint = Constraint;
	NewConstraint.Normal = NewConstraint.Normal.GetSafeNormal();
	NewConstraint.FramesSinceSeen = 0;
	if (NewConstraint.Normal.IsNearlyZero())
	{
		return;
	}

	for (FPhysicalContactConstraint& ExistingConstraint : PhysicalConstraints)
	{
		if (!AreSimilarPhysicalConstraints(ExistingConstraint, NewConstraint))
		{
			continue;
		}

		if (NewConstraint.PenetrationDepth >= ExistingConstraint.PenetrationDepth)
		{
			ExistingConstraint = NewConstraint;
		}
		else
		{
			ExistingConstraint.FramesSinceSeen = 0;
		}
		return;
	}

	PhysicalConstraints.Add(NewConstraint);
}

void ISpeedComponent::ClearPhysicalConstraints()
{
	PhysicalConstraints.Reset();
}

bool ISpeedComponent::HasActivePhysicalConstraintsOtherThan(const USSubBody* Source) const
{
	for (const FPhysicalContactConstraint& Constraint : PhysicalConstraints)
		if (Constraint.SourceSubBody.Get() != Source && IsPhysicalConstraintStillRelevant(Constraint))
			return true;
	return false;
}

bool ISpeedComponent::HasFixedConstraintsOtherThan(const USSubBody* Source) const
{
	for (const FPhysicalContactConstraint& Constraint : PhysicalConstraints)
	{
		const UPrimitiveComponent* Other = Constraint.OtherComponent.Get();
		if (Constraint.SourceSubBody.Get() != Source && !(Other && Other->GetMobility() == EComponentMobility::Movable) &&
			IsPhysicalConstraintStillRelevant(Constraint))
			return true;
	}
	return false;
}

bool ISpeedComponent::IsPhysicalConstraintStillRelevant(const FPhysicalContactConstraint& Constraint) const
{
	if (!Constraint.IsValid())
	{
		return false;
	}

	if (Constraint.FramesSinceSeen == 0)
	{
		return true;
	}

	const FVector Normal = Constraint.Normal.GetSafeNormal();
	if (Normal.IsNearlyZero())
	{
		return false;
	}

	const float SignedDist = FVector::DotProduct(GetPhysCOM() - Constraint.ContactPoint, Normal);
	if (SignedDist > ConstraintPersistSignedDistCm)
	{
		return false;
	}

	const float PointSpeedAlongNormal = FVector::DotProduct(GetPhysVelocityAtPoint(Constraint.ContactPoint), Normal);
	return PointSpeedAlongNormal <= ConstraintPersistSeparatingSpeed;
}

void ISpeedComponent::ProjectLinearDeltaAgainstConstraints(FVector& DeltaLinear) const
{
	if (DeltaLinear.IsNearlyZero())
	{
		return;
	}

	for (int32 PassIdx = 0; PassIdx < ConstraintProjectionPasses; ++PassIdx)
	{
		bool bChanged = false;
		for (const FPhysicalContactConstraint& Constraint : PhysicalConstraints)
		{
			if (!IsPhysicalConstraintStillRelevant(Constraint))
			{
				continue;
			}

			const FVector Normal = Constraint.Normal.GetSafeNormal();
			const float IntoSurface = FVector::DotProduct(DeltaLinear, Normal);
			if (IntoSurface < 0.0f)
			{
				DeltaLinear -= IntoSurface * Normal;
				bChanged = true;
			}
		}

		if (!bChanged)
		{
			break;
		}
	}
}

double ISpeedComponent::GetFullStepsPerSecond() const
{
	return FrameStepsPerSecond > 0.0 ? FrameStepsPerSecond
		: double(Speed::SimUtils::ComputePhysicsFPS(UPhysicsSettings::Get()->AsyncFixedTimeStepSize));
}

double ISpeedComponent::GetAbsorbingSeparation(const FVector& Normal, const FVector& ContactPoint,
	const UPrimitiveComponent* Other) const
{
	const int32 Selected = CVarIAmSpeedContactAnswersOnlyApproach.GetValueOnAnyThread();
	const USSubBody* OtherBody = Cast<USSubBody>(Other);
	const ISpeedComponent* OtherOwner = OtherBody ? OtherBody->GetParentComponent() : nullptr;
	const UBoxSubBody* Roof = (Selected & 5) == 4 ? Cast<UBoxSubBody>(OtherBody) : nullptr;
	const bool bMovingBody = ((Selected & 1) != 0 || Roof) && OtherOwner && OtherOwner != this;
	const bool bStaticWorld = (Selected & 2) != 0 && !OtherBody && Other && Other->GetCollisionObjectType() == ECC_WorldStatic;
	if (!bMovingBody && !bStaticWorld)
	{
		return 0.0;
	}
	// Bodies are prepared one after the other. The state the other body ended its last step with is the same whether
	// it is prepared before or after this one, unlike its live velocity, which its own jump may already have changed.
	// Its acceleration is left out for the same reason.
	if (bStaticWorld)
	{
		return GetSpeedAwayFromStatic(*this, Normal);
	}
	FVector OtherVelocity = FVector::ZeroVector;
	double Share = 1.0;
	if (bMovingBody)
	{
		const SKinematic& Ended = OtherOwner->GetKinematicStateForFrame(NumFrame() - 1);
		if (Roof && &Ended == &OtherOwner->GetKinematicState())
		{
			// That step is not recorded (the car has just appeared): its live state would depend on the order of the bodies.
			UE_LOG(LogTemp, Verbose, TEXT("[CarBallContact] step %u of the car is not recorded, the ball keeps the ordinary contact reaction"), NumFrame() - 1);
			return 0.0;
		}
		OtherVelocity = Ended.Velocity + FVector::CrossProduct(Ended.AngularVelocity, ContactPoint - Ended.Location);
		if (Roof)
		{
			const FVector Up = Roof->MakeBoxFromKS(Ended).Rot.GetUpVector();
			Share = Speed::CarBallContact::RoofShare(Normal, Up) * Speed::CarBallContact::NotRisingShare(Ended.Velocity, Up);
		}
	}
	return Share * FVector::DotProduct(GetPhysCOMVelocity() - OtherVelocity, Normal);
}

double ISpeedComponent::GetContactReaction(const FVector& Normal, const FVector& ContactPoint,
	const UPrimitiveComponent* Other, const double AlongNormal, const double AlreadyApplied) const
{
	return Speed::ContactReaction(AlongNormal, AlreadyApplied,
		GetAbsorbingSeparation(Normal, ContactPoint, Other), GetFullStepsPerSecond());
}

void ISpeedComponent::ProjectAccelerationAgainstConstraints(FVector& DeltaAcceleration) const
{
	if (DeltaAcceleration.IsNearlyZero())
	{
		return;
	}

	TArray<Speed::FAnsweringContact, TInlineAllocator<8>> Contacts;
	for (const FPhysicalContactConstraint& Constraint : PhysicalConstraints)
	{
		if (IsPhysicalConstraintStillRelevant(Constraint))
		{
			const FVector Normal = Constraint.Normal.GetSafeNormal();
			Contacts.Add({Normal, IsCentredSphere(*this, Constraint)
				? GetAbsorbingSeparation(Normal, Constraint.ContactPoint, Constraint.OtherComponent.Get()) : 0.0});
		}
	}
	Speed::AnswerPush(DeltaAcceleration, GetPhysAcceleration(), Contacts, GetFullStepsPerSecond(), ConstraintProjectionPasses);
}

void ISpeedComponent::ProjectAngularDeltaAgainstConstraints(FVector& DeltaAngular) const
{
	if (DeltaAngular.IsNearlyZero())
	{
		return;
	}

	const FVector COM = GetPhysCOM();
	for (int32 PassIdx = 0; PassIdx < ConstraintProjectionPasses; ++PassIdx)
	{
		bool bChanged = false;
		for (const FPhysicalContactConstraint& Constraint : PhysicalConstraints)
		{
			if (!IsPhysicalConstraintStillRelevant(Constraint))
			{
				continue;
			}

			const FVector Normal = Constraint.Normal.GetSafeNormal();
			const FVector LeverArmAxis = FVector::CrossProduct(Constraint.ContactPoint - COM, Normal);
			const float AxisSizeSquared = LeverArmAxis.SizeSquared();
			if (AxisSizeSquared <= KINDA_SMALL_NUMBER)
			{
				continue;
			}

			const float IntoSurface = FVector::DotProduct(DeltaAngular, LeverArmAxis);
			if (IntoSurface < 0.0f)
			{
				DeltaAngular -= (IntoSurface / AxisSizeSquared) * LeverArmAxis;
				bChanged = true;
			}
		}

		if (!bChanged)
		{
			break;
		}
	}
}

void ISpeedComponent::ProjectPointPairAgainstConstraints(FVector& DeltaLinear, FVector& DeltaAngular,
	const bool bCentredSphereKeepsPair, const bool bImpulse) const
{
	const FVector RequestedLinear = DeltaLinear;
	const FVector RequestedAngular = DeltaAngular;
	ProjectPointDeltaAgainstConstraints(DeltaLinear, DeltaAngular);
	if (!bCentredSphereKeepsPair || (!bImpulse && DeltaAngular == RequestedAngular && DeltaLinear == RequestedLinear))
	{
		return;
	}
	const bool bMovingBodyKeepsPair = (bImpulse
		? CVarIAmSpeedSphereMovingBodyImpulseKeepsSpin.GetValueOnAnyThread()
		: CVarIAmSpeedSphereMovingBodyForceKeepsSpin.GetValueOnAnyThread()) != 0;
	for (const FPhysicalContactConstraint& Constraint : PhysicalConstraints)
	{
		if (IsPhysicalConstraintStillRelevant(Constraint) && !IsCentredSphereOnStatic(*this, Constraint) &&
			!(bMovingBodyKeepsPair && IsCentredSphere(*this, Constraint)))
		{
			return;
		}
	}
	// Push and torque stay together: cutting only one of them would create energy.
	// A second surface may only answer with a push along its own normal that never adds energy.
	// Force: only while the sphere is not leaving the surface. Impulse: the sphere ends no faster
	// into the surface than it was, or at zero if it was leaving, so that a very small change of
	// the initial speed never makes a jump.
	DeltaLinear = RequestedLinear;
	DeltaAngular = RequestedAngular;
	const FVector Velocity = GetPhysCOMVelocity();
	for (int32 PassIdx = 0; PassIdx < ConstraintProjectionPasses; ++PassIdx)
	{
		for (const FPhysicalContactConstraint& Constraint : PhysicalConstraints)
		{
			// Forces are gathered before this step finds its contacts: a moving body has left the recorded place.
			if (!bImpulse && !IsCentredSphereOnStatic(*this, Constraint))
			{
				continue;
			}
			const FVector N = Constraint.Normal.GetSafeNormal();
			const double NormalSpeed = FVector::DotProduct(Velocity, N);
			double IntoSurface = FVector::DotProduct(DeltaLinear, N);
			// The speed of the sphere alone says nothing about a surface that moves too.
			if (bImpulse && IsCentredSphereOnStatic(*this, Constraint))
			{
				IntoSurface += FMath::Max(NormalSpeed, 0.0);
			}
			if (IntoSurface < 0.0 && (bImpulse || NormalSpeed <= 0.0) &&
				IsPhysicalConstraintStillRelevant(Constraint))
			{
				DeltaLinear -= IntoSurface * N;
			}
		}
	}
}

void ISpeedComponent::ProjectPointDeltaAgainstConstraints(FVector& DeltaLinear, FVector& DeltaAngular) const
{
	if (DeltaLinear.IsNearlyZero() && DeltaAngular.IsNearlyZero())
	{
		return;
	}

	const FVector COM = GetPhysCOM();

	for (int32 PassIdx = 0; PassIdx < ConstraintProjectionPasses; ++PassIdx)
	{
		bool bChanged = false;

		for (const FPhysicalContactConstraint& Constraint : PhysicalConstraints)
		{
			if (!IsPhysicalConstraintStillRelevant(Constraint))
			{
				continue;
			}

			const FVector N = Constraint.Normal.GetSafeNormal();
			if (N.IsNearlyZero())
			{
				continue;
			}

			const FVector R = Constraint.ContactPoint - COM;
			const FVector DeltaAtPoint =
				DeltaLinear + FVector::CrossProduct(DeltaAngular, R);

			const float IntoSurface = FVector::DotProduct(DeltaAtPoint, N);
			if (IntoSurface >= 0.f)
			{
				continue;
			}

			const FVector LeverArmAxis = FVector::CrossProduct(R, N);
			const float AxisSizeSq = LeverArmAxis.SizeSquared();

			// Prefer angular correction, because this is a point constraint.
			if (AxisSizeSq > KINDA_SMALL_NUMBER && !DeltaAngular.IsNearlyZero())
			{
				DeltaAngular -= (IntoSurface / AxisSizeSq) * LeverArmAxis;
				bChanged = true;
			}
			else if (!DeltaLinear.IsNearlyZero())
			{
				DeltaLinear -= IntoSurface * N;
				bChanged = true;
			}
		}

		if (!bChanged)
		{
			break;
		}
	}
}

bool ISpeedComponent::AreSimilarPhysicalConstraints(const FPhysicalContactConstraint& A, const FPhysicalContactConstraint& B)
{
	if (!A.OtherComponent.IsValid() || !B.OtherComponent.IsValid())
	{
		return false;
	}

	if (A.OtherComponent != B.OtherComponent)
	{
		return false;
	}

	const FVector ANormal = A.Normal.GetSafeNormal();
	const FVector BNormal = B.Normal.GetSafeNormal();
	if (ANormal.IsNearlyZero() || BNormal.IsNearlyZero())
	{
		return false;
	}

	if (FVector::DotProduct(ANormal, BNormal) < ConstraintNormalDotThreshold)
	{
		return false;
	}

	return FVector::DistSquared(A.ContactPoint, B.ContactPoint) <= FMath::Square(ConstraintPointThresholdCm);
}

void ISpeedComponent::FreezeMovement()
{
	SetPhysCOMVelocityRaw(FVector::ZeroVector);
	SetPhysAngularVelocityRaw(FVector::ZeroVector);
	SetPhysAcceleration(FVector::ZeroVector);
	SetPhysAngularAcceleration(FVector::ZeroVector);

	SetIsFrozen(true);
}

void ISpeedComponent::UnFreezeMovement()
{
	SetIsFrozen(false);
}
