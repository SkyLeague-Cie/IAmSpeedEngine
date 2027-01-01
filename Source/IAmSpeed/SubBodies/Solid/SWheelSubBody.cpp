// Fill out your copyright notice in the Description page of Project Settings.


#include "SWheelSubBody.h"
#include "IAmSpeed/World/Collision/BackboardNativeTrace.h"
#include "IAmSpeed/World/Collision/PreparedNativeOwnerPoseMutation.h"
#include "IAmSpeed/World/Collision/PreparedNativeWheelProbe.h"
#include "Engine/World.h"
#include "IAmSpeed/World/Analytic/AnalyticWorldQuery.h"
#include "IAmSpeed/World/Collision/StaticCollisionWorld.h"
#include "IAmSpeed/World/Collision/CollisionResponseMask.h"
#include "CylinderSubBody.h"
#include "CylinderSweep.h"
#include <stdexcept>
#include "IAmSpeed/World/Analytic/StaticWorldQueryAudit.h"
#include "IAmSpeed/World/Analytic/JoinedAnalyticQueryPrefetch1075.h"
#include "IAmSpeed/Components/ISpeedWheeledComponent.h"
#include "IAmSpeed/Base/SpeedConstant.h"
#include "Configs/WheelSubBodyConfig.h"
#include "ChaosVehicleWheel.h"
#include "IAmSpeed/SubBodies/Solid/BoxSubBody.h"
#include "HAL/IConsoleManager.h"
#include "Templates/UnrealTemplate.h"

DEFINE_LOG_CATEGORY(WheelSubBodyLog);

static TAutoConsoleVariable<int32> CVarIAmSpeedWheelRollsOverJoints(
	TEXT("p.IAmSpeed.Collision.WheelRollsOverJoints"), 0,
	TEXT("1: a wheel keeps the ground above the joint between two flat faces of a bulging road. ")
	TEXT("0: it touches only the inside of a face, and is in the air above the joint. ")
	TEXT("Acts only on faces marked as a solid or a rolling surface, with the strict SurfaceAnalytic backend ")
	TEXT("(p.IAmSpeed.StaticCollision.Backend 2). Must match on every simulating peer."),
	ECVF_Default);

bool USWheelSubBody::RollsOverJoints()
{
	return CVarIAmSpeedWheelRollsOverJoints.GetValueOnAnyThread() != 0;
}

static TAutoConsoleVariable<float> CVarSkyLeagueSuspensionCompressionDampingScale(
	TEXT("p.SkyLeague.Suspension.CompressionDampingScale"),
	1.0f,
	TEXT("Scale applied to suspension compression damping."),
	ECVF_Default);

static TAutoConsoleVariable<float> CVarSkyLeagueSuspensionCompressionQuadraticDamping(
	TEXT("p.SkyLeague.Suspension.CompressionQuadraticDamping"),
	0.0f,
	TEXT("Additional compression damping coefficient multiplied by absolute wheel-normal velocity. 0 preserves the production model."),
	ECVF_Default);

static TAutoConsoleVariable<float> CVarSkyLeagueSuspensionReboundDampingScale(
	TEXT("p.SkyLeague.Suspension.ReboundDampingScale"),
	1.0f,
	TEXT("Scale applied to suspension rebound damping."),
	ECVF_Default);

static TAutoConsoleVariable<float> CVarSkyLeagueSuspensionStiffnessScale(
	TEXT("p.SkyLeague.Suspension.StiffnessScale"),
	1.0f,
	TEXT("Scale applied to suspension stiffness force."),
	ECVF_Default);

static TAutoConsoleVariable<float> CVarSkyLeagueSuspensionStiffnessReferenceDisplacement(
	TEXT("p.SkyLeague.Suspension.StiffnessReferenceDisplacement"),
	0.0f,
	TEXT("Spring displacement in cm used as the zero point for stiffness force. 0 preserves the production model."),
	ECVF_Default);

static TAutoConsoleVariable<float> CVarSkyLeagueSuspensionPreRestCompressionDampingScale(
	TEXT("p.SkyLeague.Suspension.PreRestCompressionDampingScale"),
	0.35f,
	TEXT("Scale applied to damping while a contacted wheel is still above rest height and moving toward compression."),
	ECVF_Default);

static TAutoConsoleVariable<int32> CVarSkyLeagueSuspensionClampPositiveForce(
	TEXT("p.SkyLeague.Suspension.ClampPositiveForce"),
	0,
	TEXT("When non-zero, suspension force is clamped to zero instead of pulling the vehicle toward the surface."),
	ECVF_Default);

static TAutoConsoleVariable<float> CVarSkyLeagueSuspensionMaxAttractiveForce(
	TEXT("p.SkyLeague.Suspension.MaxAttractiveForce"),
	250000.0f,
	TEXT("Maximum suspension force magnitude pulling the vehicle toward support. Zero selects the unrestricted signed model."),
	ECVF_Default);

static TAutoConsoleVariable<float> CVarSkyLeagueSuspensionMaxAttractiveForceMinNormalZ(
	TEXT("p.SkyLeague.Suspension.MaxAttractiveForceMinNormalZ"),
	-1.0f,
	TEXT("Minimum world-Z support-normal component using MaxAttractiveForce. Set -1 to include every surface."),
	ECVF_Default);

static TAutoConsoleVariable<int32> CVarSkyLeagueSuspensionJumpStateClampsNegativeForce(
	TEXT("p.SkyLeague.Suspension.JumpStateClampsNegativeForce"),
	0,
	TEXT("When non-zero, an explicit unilateral jump-support release cannot pull the vehicle back toward the surface."),
	ECVF_Default);

static TAutoConsoleVariable<float> CVarSkyLeagueSuspensionRestingForceScale(
	TEXT("p.SkyLeague.Suspension.RestingForceScale"),
	0.0f,
	TEXT("Scale applied to the suspension resting force before adding spring displacement and damping. 0 restores the old model."),
	ECVF_Default);

static TAutoConsoleVariable<float> CVarSkyLeagueSuspensionCeilingFadeStartNormalZ(
	TEXT("p.SkyLeague.Suspension.CeilingFadeStartNormalZ"),
	-0.98f,
	TEXT("Surface-normal Z below which wheel suspension smoothly fades to zero at the ceiling."),
	ECVF_Default);

static TAutoConsoleVariable<float> CVarSkyLeagueSuspensionBumpStopStartCompression(
	TEXT("p.SkyLeague.Suspension.BumpStopStartCompression"),
	5.0f,
	TEXT("Spring compression in cm above which the progressive suspension bump stop starts."),
	ECVF_Default);

static TAutoConsoleVariable<float> CVarSkyLeagueSuspensionBumpStopRate(
	TEXT("p.SkyLeague.Suspension.BumpStopRate"),
	150000.0f,
	TEXT("Quadratic bump-stop force coefficient in force units per squared cm."),
	ECVF_Default);

static TAutoConsoleVariable<int32> CVarSkyLeagueSuspensionClampNegativeDisplacement(
	TEXT("p.SkyLeague.Suspension.ClampNegativeDisplacement"),
	0,
	TEXT("When non-zero, over-extended suspension displacement is clamped to zero for force computation."),
	ECVF_Default);

static TAutoConsoleVariable<int32> CVarSkyLeagueSuspensionRestingForceRequiresCompression(
	TEXT("p.SkyLeague.Suspension.RestingForceRequiresCompression"),
	0,
	TEXT("When non-zero, suspension resting force is applied only after the spring has positive compression."),
	ECVF_Default);

static TAutoConsoleVariable<int32> CVarSkyLeagueSuspensionSkipOverextendedWheelContact(
	TEXT("p.SkyLeague.Suspension.SkipOverextendedWheelContact"),
	0,
	TEXT("When non-zero, wheel contact velocity solving is skipped while suspension displacement is negative."),
	ECVF_Default);

static TAutoConsoleVariable<float> CVarSkyLeagueSuspensionSkipOverextendedWheelContactMinGroundDot(
	TEXT("p.SkyLeague.Suspension.SkipOverextendedWheelContactMinGroundDot"),
	0.95f,
	TEXT("Minimum contact normal dot with world up required to skip over-extended wheel contact solving."),
	ECVF_Default);

static TAutoConsoleVariable<float> CVarSkyLeagueSuspensionSkipOverextendedWheelContactMinCarUpDot(
	TEXT("p.SkyLeague.Suspension.SkipOverextendedWheelContactMinCarUpDot"),
	0.95f,
	TEXT("Minimum car up dot with world up required to skip over-extended wheel contact solving."),
	ECVF_Default);

static TAutoConsoleVariable<float> CVarSkyLeagueSuspensionSkipOverextendedWheelContactMaxInwardNormalVelocity(
	TEXT("p.SkyLeague.Suspension.SkipOverextendedWheelContactMaxInwardNormalVelocity"),
	40.0f,
	TEXT("Maximum inward normal velocity, in cm/s, allowing over-extended wheel contact solving to be skipped. Faster impacts still use the wheel contact solver."),
	ECVF_Default);

static TAutoConsoleVariable<float> CVarSkyLeagueSuspensionSkipOverextendedWheelContactMaxInwardBodyNormalVelocity(
	TEXT("p.SkyLeague.Suspension.SkipOverextendedWheelContactMaxInwardBodyNormalVelocity"),
	40.0f,
	TEXT("Maximum chassis inward normal velocity, in cm/s, allowing over-extended wheel contact solving to be skipped. This keeps inclined landings from skipping while the car body is still falling fast."),
	ECVF_Default);

static TAutoConsoleVariable<int32> CVarSkyLeagueSuspensionForceDebug(
	TEXT("p.SkyLeague.Suspension.ForceDebug"),
	0,
	TEXT("Logs per-wheel suspension force components when non-zero."),
	ECVF_Default);

namespace
{
    constexpr float MaxSuspensionForce = 5e6f;

    struct FSuspensionForceDebugData
    {
        float RestingForce = 0.0f;
        float StiffnessForce = 0.0f;
        float DampingForce = 0.0f;
        float UnclampedForce = 0.0f;
        float QuantizedForce = 0.0f;
        float WheelRelativeVelocity = 0.0f;
        float Damping = 0.0f;
        float ForceLastDisplacement = 0.0f;
        float ForceCurrentDisplacement = 0.0f;
        bool bCompression = false;
        bool bPreRestCompression = false;
    };

    float QuantizeSuspensionDisplacement(const float Displacement)
    {
        const int32 QuantizedDisplacement = FMath::RoundToInt(Displacement * SpeedConstants::SuspScale);
        return static_cast<float>(QuantizedDisplacement) / SpeedConstants::SuspScale;
    }

    float QuantizeSuspensionForce(const float Force)
    {
        const float ClampedForce = FMath::Clamp(Force, -MaxSuspensionForce, MaxSuspensionForce);
        return static_cast<float>(FMath::RoundToInt(ClampedForce));
    }

    float QuantizeSuspensionDelta(const float Delta)
    {
        const int32 StepRate = FMath::Max(1, FMath::RoundToInt(1.f / FMath::Max(Delta, SMALL_NUMBER)));
        return 1.f / static_cast<float>(StepRate);
    }

    float ComputeQuantizedSuspensionForce(
        const Chaos::FSimpleSuspensionSim& Suspension,
        const float LastDisplacement,
        const float CurrentDisplacement,
        const float WheelRelativeVelocity,
        const bool bForcePositive,
        const bool bIncreasingDisplacementIsCompression,
        const float ConfiguredStiffnessScale,
        const float ConfiguredStiffnessReferenceDisplacement,
        const float ConfiguredPreRestCompressionDampingScale,
        const bool bConfiguredClampNegativeDisplacement,
        const bool bDisableBumpStopForce,
        FSuspensionForceDebugData* DebugData = nullptr)
    {
        const bool bClampNegativeDisplacement = bConfiguredClampNegativeDisplacement ||
            CVarSkyLeagueSuspensionClampNegativeDisplacement.GetValueOnAnyThread() != 0;
        const float ForceLastDisplacement = bClampNegativeDisplacement
            ? FMath::Max(0.0f, LastDisplacement)
            : LastDisplacement;
        const float ForceCurrentDisplacement = bClampNegativeDisplacement
            ? FMath::Max(0.0f, CurrentDisplacement)
            : CurrentDisplacement;
        const bool bPreRestCompression = bClampNegativeDisplacement &&
            LastDisplacement < 0.0f &&
            CurrentDisplacement < 0.0f &&
            CurrentDisplacement > LastDisplacement;
        const bool bCompression = bPreRestCompression || (bIncreasingDisplacementIsCompression
            ? ForceCurrentDisplacement > ForceLastDisplacement
            : ForceCurrentDisplacement < ForceLastDisplacement);
        const float DampingScale = bPreRestCompression
            ? (ConfiguredPreRestCompressionDampingScale >= 0.0f
                ? ConfiguredPreRestCompressionDampingScale
                : CVarSkyLeagueSuspensionPreRestCompressionDampingScale.GetValueOnAnyThread())
            : (bCompression
                ? CVarSkyLeagueSuspensionCompressionDampingScale.GetValueOnAnyThread()
                : CVarSkyLeagueSuspensionReboundDampingScale.GetValueOnAnyThread());
        const float Damping = (bCompression
            ? Suspension.Setup().CompressionDamping
            : Suspension.Setup().ReboundDamping) * FMath::Max(0.0f, DampingScale);
        const bool bApplyRestingForce = CVarSkyLeagueSuspensionRestingForceRequiresCompression.GetValueOnAnyThread() == 0 ||
            ForceCurrentDisplacement > 0.0f;
        const double RestingForce = bApplyRestingForce
            ? static_cast<double>(Suspension.Setup().RestingForce) *
				static_cast<double>(FMath::Max(0.0f,
					CVarSkyLeagueSuspensionRestingForceScale.GetValueOnAnyThread()))
            : 0.0;
        const double StiffnessReferenceDisplacement = static_cast<double>(
			ConfiguredStiffnessReferenceDisplacement +
			CVarSkyLeagueSuspensionStiffnessReferenceDisplacement.GetValueOnAnyThread());
        const double StiffnessForce =
			(static_cast<double>(ForceCurrentDisplacement) - StiffnessReferenceDisplacement) *
			static_cast<double>(Suspension.Setup().SpringRate) *
			static_cast<double>(FMath::Max(0.0f, ConfiguredStiffnessScale)) *
			static_cast<double>(FMath::Max(0.0f,
				CVarSkyLeagueSuspensionStiffnessScale.GetValueOnAnyThread()));
        const double EffectiveDamping = static_cast<double>(Damping) +
			(bCompression
				? static_cast<double>(FMath::Abs(WheelRelativeVelocity)) *
					static_cast<double>(FMath::Max(0.0f,
						CVarSkyLeagueSuspensionCompressionQuadraticDamping.GetValueOnAnyThread()))
				: 0.0);
        const double DampingForce = WheelRelativeVelocity * EffectiveDamping;
        float Force = static_cast<float>(RestingForce + StiffnessForce - DampingForce);
		const float BumpStopStart = FMath::Max(0.0f,
			CVarSkyLeagueSuspensionBumpStopStartCompression.GetValueOnAnyThread());
		const float BumpStopCompression = FMath::Max(
			0.0f, ForceCurrentDisplacement - BumpStopStart);
		if (!bDisableBumpStopForce)
		{
			Force += FMath::Square(BumpStopCompression) * FMath::Max(
				0.0f, CVarSkyLeagueSuspensionBumpStopRate.GetValueOnAnyThread());
		}
        const float UnclampedForce = Force;
        if (bForcePositive || CVarSkyLeagueSuspensionClampPositiveForce.GetValueOnAnyThread() != 0)
        {
            Force = FMath::Max(Force, 0.0f);
        }
        const float QuantizedForce = QuantizeSuspensionForce(Force);
        if (DebugData)
        {
            DebugData->RestingForce = static_cast<float>(RestingForce);
            DebugData->StiffnessForce = static_cast<float>(StiffnessForce);
            DebugData->DampingForce = static_cast<float>(DampingForce);
            DebugData->UnclampedForce = UnclampedForce;
            DebugData->QuantizedForce = QuantizedForce;
            DebugData->WheelRelativeVelocity = static_cast<float>(WheelRelativeVelocity);
            DebugData->Damping = static_cast<float>(EffectiveDamping);
            DebugData->ForceLastDisplacement = ForceLastDisplacement;
            DebugData->ForceCurrentDisplacement = ForceCurrentDisplacement;
            DebugData->bCompression = bCompression;
            DebugData->bPreRestCompression = bPreRestCompression;
        }
        return QuantizedForce;
    }

    void SetQuantizedSuspensionLength(Chaos::FSimpleSuspensionSim& Suspension, const float Length, const float WheelRadius)
    {
        const float DisplacementInput = FMath::Max(0.f, Length - Suspension.Setup().RaycastSafetyMargin - WheelRadius);
        const float SpringDisplacement = Suspension.Setup().MaxLength - DisplacementInput;
        const float QuantizedSpringDisplacement = QuantizeSuspensionDisplacement(SpringDisplacement);
        const float QuantizedDisplacementInput = Suspension.Setup().MaxLength - QuantizedSpringDisplacement;
        const float QuantizedLength = QuantizedDisplacementInput + Suspension.Setup().RaycastSafetyMargin + WheelRadius;
        Suspension.SetSuspensionLength(QuantizedLength, WheelRadius);
    }
}

USWheelSubBody::USWheelSubBody(const FObjectInitializer& ObjectInitializer):
	Super(ObjectInitializer)
{
	SubBodyType = ESubBodyType::Wheel;
    IgnoredSubBodyTypes.AddUnique(ESubBodyType::Wheel);
	bApplyRestForce = false; // wheel apply suspension force directly, so we do not want rest force to interfere with it
    SetMass(WheelMass);
}

void USWheelSubBody::Initialize(ISpeedComponent* InParentComponent)
{
	Super::Initialize(InParentComponent);
	if (InParentComponent)
	{
		ParentComponent = InParentComponent;
		WheelComponent = static_cast<ISpeedWheeledComponent*>(InParentComponent);

		if (WheelComponent)
		{
			WheelSubBodyConfig Config = WheelComponent->GetWheelSubBodyConfig(*this);
            if (Config.bValid)
            {
                SetIdx(Config.WheelIndex);
                ChaosWheel = Config.ChaosWheel;
                PWheel = Config.PWheel;
                PSuspension = Config.PSuspension;
                // keep consistency with radius and mass
                SetRadius(PWheel->GetEffectiveRadius());
                PWheel->SetMassPerWheel(WheelMass);
                SetMass(WheelMass);
                InvInertiaLocal = InitInvInertiaTensor();
            }
		}
	}
}


void USWheelSubBody::ResetForFrame(const float& Delta)
{
    ClearPrimarySuspensionMiss();
    SphereAtImpact.Reset();
    // PushOnSphere stays: the suspension of this step has already run, and the impacts to come read what it measured.
    // CurrentHit = SHitResult(); // do not reset current hit, because netcode needs it to know if wheel is transitionning on wall/ground
    FutureHit = SHitResult();
    ResetIgnoredComponents();
    bWasOnGroundPrevFrame = IsOnGround();
    bCountedGroundFrame = false;
}

void USWheelSubBody::UpdateKinematicsFromOwner(const SKinematic& ParentKinematic)
{
    Super::UpdateKinematicsFromOwner(ParentKinematic);

    const float ActualSpringDisplacement = SpringDisplacement();
    Speed::PreparedExecution::FNativePlanarResponseCommitScope::BeforeNativeWheelSpringWrite(*this,ParentKinematic,Kinematics,ActualSpringDisplacement);
    const FVector SuspensionOffset = ParentKinematic.Rotation.RotateVector(
        ActualSpringDisplacement * FVector::UpVector);
    Kinematics.Location += SuspensionOffset;
    Kinematics.Velocity = ParentKinematic.Velocity + FVector::CrossProduct(
        ParentKinematic.AngularVelocity,
        Kinematics.Location - ParentKinematic.Location);
}

SSphere USWheelSubBody::MakeSphere() const
{
    const SKinematic& KS = GetKinematicState();
    return SSphere(
        KS.Location,
        Radius() + CollisionMargin(),
        KS.Velocity,
        KS.Acceleration);
}

FCollisionShape USWheelSubBody::GetCollisionShape(const float Inflation) const
{
    if (!bUseEffectiveSuspensionSweepRadius)
    {
        return Super::GetCollisionShape(Inflation);
    }
    return FCollisionShape::MakeSphere(
        FMath::Max(KINDA_SMALL_NUMBER, Radius() + CollisionMargin() + Inflation));
}

void USWheelSubBody::AcceptHit()
{
    // Do nothing; we keep CurrentHit as is (suspension handles it)
    // CurrentHit = FutureHit;
    // Ignore this component for the rest of the frame
    if (CurrentHit.Component.IsValid())
        IgnoredComponents.AddUnique(CurrentHit.Component.Get());
    else if (FutureHit.Component.IsValid())
        // for safety, ignore FutureHit component too
        IgnoredComponents.AddUnique(FutureHit.Component.Get());
}

SKinematic USWheelSubBody::GetKinematicsFromOwner(const unsigned int& NumFrame) const
{
    SKinematic WheelKinematics;
    if (!ParentComponent)
        return WheelKinematics;
    SKinematic CarKinematics = ParentComponent->GetOriginKinematicStateForFrame(NumFrame);
    FTransform ChassisTM(CarKinematics.Rotation, CarKinematics.Location);
    auto WheelPos = WorldPosFromCarTransform(ChassisTM);
    auto WheelVel = ParentComponent->GetPhysVelocityAtPoint(WheelPos);
    auto WheelAcc = ParentComponent->GetPhysAccelerationAtPoint(WheelPos);

    WheelKinematics.Location = WheelPos;
    WheelKinematics.Velocity = WheelVel;
    WheelKinematics.Acceleration = WheelAcc;
    return WheelKinematics;
}


// ==================================================
// =============== SweepTOI methods =================
// ==================================================

bool USWheelSubBody::SweepTOI(const float& RemainingDelta, float& OutTOI)
{
    // wheel does not do TOI sweep, it only sweeps for suspension.
    // We could implement it in the future if we want to detect early collision on wheels
    // (currently we rely on sweep suspension to detect collision with ground and walls, 
    // and rely on hitboxes and "real" spheres to detect collision with other cars and spheres which is sufficient for now)
	return false;
}

// ==================================================
// =========== Sweep suspension methods =============
// ==================================================

void USWheelSubBody::SweepSuspensionWithPrimaryObservation(const float& Delta)
{
    ClearPrimarySuspensionMiss();
    const TGuardValue<bool> Observe(bObservePrimarySuspension,
        FMath::IsFinite(Delta) && Delta > KINDA_SMALL_NUMBER && PWheel && PSuspension);
    SweepSuspension(Delta);
}

bool USWheelSubBody::HasResolvedPrimarySuspensionMiss(uint32 LocalFrame) const
{
    if (!PrimarySuspensionMiss.IsSet() || !PWheel || !PSuspension || !ParentComponent ||
        IsOnGround() || ParentComponent->NumFrame() != LocalFrame)
        return false;

    const auto& Evidence = PrimarySuspensionMiss.GetValue();
    if (Evidence.LocalFrame != LocalFrame || Evidence.Owner != ParentComponent ||
        Evidence.World != GetWorld() || Evidence.Rotation != Kinematics.Rotation)
        return false;
    FVector Start, End;
    GetSuspensionSweepSegment(Evidence.Delta, Start, End);
    const FCollisionShape Shape = GetCollisionShape();
    return Shape.IsSphere() && Shape.GetSphereRadius() == Evidence.Radius &&
        Start == Evidence.Start && End == Evidence.End;
}

void USWheelSubBody::SweepSuspension(const float& delta)
{
    bool bHitSphere = SweepSuspensionOnSpheres(CurrentHit, delta);
    if (bHitSphere)
    {
        return;
    }
    bool bHitBox = SweepSuspensionOnBoxes(CurrentHit, delta);
    if (bHitBox)
    {
        return;
    }

    if(SweepSuspensionOnCylinders(CurrentHit,delta))return;
    bool bHitGround = SweepSuspensionOnGround(CurrentHit, delta);
    if (!bHitGround)
    {
        SetOnGround(false);
        if (WheelComponent)
        {
            WheelComponent->NotifyWheelOnGroundStateChanged();
        }
    }
}

bool USWheelSubBody::SweepSuspensionAlongNormal(
    const FVector& Normal, const float SearchDistance, const float Delta, SHitResult& OutHit) const
{
    Speed::PreparedExecution::FNativeWheelProbeScope PreparedProbe(*this,Delta);
    UWorld* World = GetWorld();
    const FVector SweepNormal = Normal.GetSafeNormal();
    if (!World || !ParentComponent || SweepNormal.IsNearlyZero() || SearchDistance <= 0.0f)
    {
        return false;
    }

    FCollisionQueryParams Params(NAME_None, false);
    Params.bReturnFaceIndex = true;
    Params.bReturnPhysicalMaterial = true;
    if (const AActor* VehicleOwner = GetOwner())
    {
        Params.AddIgnoredActor(VehicleOwner);
    }

    FHitResult UnrealHit;
	const FVector CurrentPos = WorldPos();
	const FVector Start = CurrentPos + SearchDistance * SweepNormal;
	const FVector End = CurrentPos - SearchDistance * SweepNormal;
    if(PreparedProbe.IsActive())return PreparedProbe.Sweep(Start,End,Kinematics.Rotation,GetCollisionShape(),Params,
        Speed::Analytic::EStaticQuerySite::WheelEstablishedSupportProbe,OutHit);
	bool bHit = false;
	Speed::Analytic::FWorldHit AnalyticHit;
	const bool bUsedAnalyticAuthority =
		Speed::Analytic::FStaticWorldQueryAudit::TryCompactAuthoritySingle(
		World,
		Start, End, Kinematics.Rotation, GetCollisionShape(),
		static_cast<uint8>(GetCollisionChannel()), GetResponseParams(), UnrealHit, bHit,
		&AnalyticHit, 0, 0, 0, FVector::ZeroVector, -1.0f, false, nullptr, false, RollsOverJoints());
	if (bUsedAnalyticAuthority && !bHit && IsOnGround())
	{
		const SHitResult& PreviousHit = GetHit();
		const FVector PreviousNormal = PreviousHit.ImpactNormal.GetSafeNormal();
		const float InwardSpeed = FVector::DotProduct(
			ParentComponent->GetPhysCOMVelocity(), PreviousNormal);
		if (!PreviousNormal.IsNearlyZero() && InwardSpeed < 0.0f &&
			PreviousHit.SourceId != 0)
		{
			Speed::Analytic::FStaticWorldQueryAudit::TryCompactAuthoritySingle(
				World, Start, End, Kinematics.Rotation, GetCollisionShape(),
				static_cast<uint8>(GetCollisionChannel()), GetResponseParams(),
				UnrealHit, bHit, &AnalyticHit, PreviousHit.SourceId, 0, 0,
				PreviousNormal, 0.9f, true);
		}
	}
	if (!bUsedAnalyticAuthority)
	{
		Speed::Analytic::FStaticWorldQueryAudit::RecordLegacySweep();
		bHit = World->SweepSingleByChannel(UnrealHit, Start, End,
			Kinematics.Rotation, GetCollisionChannel(), GetCollisionShape(),
			Params, GetResponseParams());
	}
	Speed::Analytic::FStaticWorldQueryAudit::RecordSingle(
		Speed::Analytic::EStaticQuerySite::WheelEstablishedSupportProbe,
		Start, End,
		Kinematics.Rotation, GetCollisionShape(),
		static_cast<uint8>(GetCollisionChannel()), GetResponseParams(), bHit, UnrealHit);
	if (!bHit)
	{
		return false;
    }

	OutHit = bUsedAnalyticAuthority
		? SHitResult::FromAnalyticHit(
			AnalyticHit, Delta, UnrealHit.Component.Get())
		: SHitResult::FromUnrealHit(UnrealHit, Delta);
    OutHit.ImpactNormal = Speed::QuantizeUnitNormal(OutHit.ImpactNormal);
    return true;
}

void USWheelSubBody::GetSuspensionSweepSegment(
    const float Delta, FVector& OutStart, FVector& OutEnd, float* ObservedPrediction) const
{
    const FTransform ChassisTM(
        ParentComponent->GetPhysRotation(), ParentComponent->GetPhysLocation());
    const FVector CarUp = ChassisTM.GetUnitAxis(EAxis::Z);
    const FVector WorldRest = ChassisTM.TransformPosition(GetLocalOffset());
    OutStart = WorldRest + SuspensionMaxRaise() * CarUp;
    const float NewDisplacement = PredictNextDisplacement(Delta);
    if (ObservedPrediction) *ObservedPrediction = NewDisplacement;
    OutEnd = WorldPos()
        + (NewDisplacement - SpringDisplacement() - CollisionMargin()) * CarUp;
}

bool USWheelSubBody::TryCaptureGroundQuery1075(
    float Delta, Speed::Analytic::FAnalyticPrefetchQuery1075& Out) const
{
    if (!IsGroundQueryCaptureCertified1075() || !GetWorld() || !ParentComponent || !PSuspension)
        return false;
    FVector Start=FVector::ZeroVector, End=FVector::ZeroVector;
    GetSuspensionSweepSegment(Delta, Start, End);
    Out.Consumer.Owner=this;
    Out.Consumer.ExactType=GetClass();
    FMemory::Memcpy(&Out.Consumer.DeltaBits, &Delta, sizeof(Delta));
    Out.MaximumSearchTime=1.0;
    Out.Query=Speed::Analytic::FStaticWorldQueryAudit::MakeStrictSingleQuery1075(
        Start, End, Kinematics.Rotation, GetCollisionShape(),
        static_cast<uint8>(GetCollisionChannel()), GetResponseParams());
    Out.Query.bRollingJoints=RollsOverJoints(); // the same question as the probe, or the answer is not reused
    return true;
}

bool USWheelSubBody::ProbeSuspensionOnGround(
    SHitResult& OutHit, const float Delta) const
{
    return ProbeSuspensionOnGroundObserved(OutHit, Delta, nullptr);
}

bool USWheelSubBody::ProbeSuspensionOnGroundObserved(
    SHitResult& OutHit, const float Delta, TOptional<FPrimarySuspensionMiss>* Observation) const
{
    Speed::PreparedExecution::FNativeWheelProbeScope PreparedProbe(*this,Delta);
    UWorld* World = GetWorld();
    if (!World || !ParentComponent)
    {
        return false;
    }

    Speed::Analytic::FScopedAnalyticPrefetchConsumer1075 Consumer(this, Delta);
    FVector Start = FVector::ZeroVector;
    FVector End = FVector::ZeroVector;
#if !UE_BUILD_SHIPPING
    const int32 TraceSequence = Speed::BackboardNativeTrace::Take(ParentComponent->GetPhysCOM());
    float ObservedPrediction = 0.0f;
    GetSuspensionSweepSegment(Delta, Start, End, TraceSequence ? &ObservedPrediction : nullptr);
    const float TraceDisplacement = TraceSequence ? GetLastDisplacement() : 0.0f;
    const auto ObserveActualProbe = [&](bool Result, const TCHAR* Backend)
    {
        if (!TraceSequence) return;
        const SHitResult NoHit;
        const SHitResult& Hit = Result ? OutHit : NoHit;
        const auto& Pose = ParentComponent->GetKinematicState();
        UE_LOG(WheelSubBodyLog, Display,
            TEXT("[BackboardWheelProbeExact] %s Wheel=%d Backend=%s Dt=%.17g Result=%d Start=%s End=%s Radius=%.17g LastDisp=%.17g PredictedDisp=%.17g Up=%s COM=%s Q=%s V=%s W=%s Source=%016llx Surface=%016llx Feature=%016llx Primitive=%016llx Group=%016llx TOI=%.17g HitLocation=%s HitPoint=%s HitNormal=%s ErrorCm=%.17g"),
            *Speed::BackboardNativeTrace::Identity(TraceSequence, ParentComponent->NumFrame(), ParentComponent, this,
                ParentComponent->GetPublishedSimulationStableId(), ParentComponent->GetSubBodies().IndexOfByKey(this), GetWorld()),
            Idx(), Backend, double(Delta), int(Result),
            *Speed::BackboardNativeTrace::Vector(Start), *Speed::BackboardNativeTrace::Vector(End),
            double(GetCollisionShape().GetSphereRadius()), double(TraceDisplacement), double(ObservedPrediction),
            *Speed::BackboardNativeTrace::Vector(ParentComponent->GetPhysUpVector()),
            *Speed::BackboardNativeTrace::Vector(Pose.Location), *Speed::BackboardNativeTrace::Quat(Pose.Rotation),
            *Speed::BackboardNativeTrace::Vector(Pose.Velocity), *Speed::BackboardNativeTrace::Vector(Pose.AngularVelocity),
            Hit.SourceId, Hit.SurfaceId, Hit.FeatureId, Hit.PrimitiveId, Hit.CanonicalGroupId, double(Hit.TOI),
            *Speed::BackboardNativeTrace::Vector(Hit.Location), *Speed::BackboardNativeTrace::Vector(Hit.ImpactPoint),
            *Speed::BackboardNativeTrace::Vector(Hit.ImpactNormal), double(Hit.GeometricErrorBoundCm));
    };
#else
    GetSuspensionSweepSegment(Delta, Start, End);
#endif

    FCollisionQueryParams Params(NAME_None, false);
    Params.bReturnFaceIndex = true;
    Params.bReturnPhysicalMaterial = true;
    if (const AActor* VehicleOwner = GetOwner())
    {
        Params.AddIgnoredActor(VehicleOwner);
    }

    const FCollisionShape PrimaryShape = GetCollisionShape();
    const FQuat PrimaryRotation = Kinematics.Rotation;
    const auto ObserveDefinitiveMiss = [&](bool bAccepted)
    {
        if (Observation && bAccepted && PrimaryShape.IsSphere() &&
            FMath::IsFinite(PrimaryShape.GetSphereRadius()) && PrimaryShape.GetSphereRadius() > 0.0f &&
            !Start.ContainsNaN() && !End.ContainsNaN() && PrimaryRotation.IsNormalized())
        {
            Observation->Emplace(FPrimarySuspensionMiss{
                World, ParentComponent, ParentComponent->NumFrame(), Delta,
                PrimaryShape.GetSphereRadius(), Start, End, PrimaryRotation});
        }
    };
    if (PreparedProbe.IsActive())
    {
        const bool Result = PreparedProbe.Sweep(Start, End, PrimaryRotation, PrimaryShape, Params,
            Speed::Analytic::EStaticQuerySite::WheelSuspensionProbe, OutHit);
        ObserveDefinitiveMiss(!Result);
#if !UE_BUILD_SHIPPING
        ObserveActualProbe(Result, TEXT("prepared"));
#endif
        return Result;
    }
    FHitResult UnrealHit;
	bool bHit = false;
	Speed::Analytic::FWorldHit AnalyticHit;
	const bool bUsedAnalyticAuthority =
		Speed::Analytic::FStaticWorldQueryAudit::TryCompactAuthoritySingle(
		World,
		Start, End, PrimaryRotation, PrimaryShape,
		static_cast<uint8>(GetCollisionChannel()), GetResponseParams(), UnrealHit, bHit,
		&AnalyticHit, 0, 0, 0, FVector::ZeroVector, -1.0f, false, nullptr, false, RollsOverJoints());
	bool bDefinitiveAnalytic = bUsedAnalyticAuthority;
	if (bUsedAnalyticAuthority && !bHit && IsOnGround())
	{
		const SHitResult& PreviousHit = GetHit();
		const FVector PreviousNormal = PreviousHit.ImpactNormal.GetSafeNormal();
		const float InwardSpeed = FVector::DotProduct(
			ParentComponent->GetPhysCOMVelocity(), PreviousNormal);
		if (!PreviousNormal.IsNearlyZero() && InwardSpeed < 0.0f &&
			PreviousHit.SourceId != 0)
		{
			const FCollisionShape RetryShape = GetCollisionShape();
			const FQuat RetryRotation = Kinematics.Rotation;
			const bool bRetryCovered = Speed::Analytic::FStaticWorldQueryAudit::TryCompactAuthoritySingle(
				World, Start, End, RetryRotation, RetryShape,
				static_cast<uint8>(GetCollisionChannel()), GetResponseParams(),
				UnrealHit, bHit, &AnalyticHit, PreviousHit.SourceId, 0, 0,
				PreviousNormal, 0.9f, true);
			bDefinitiveAnalytic = bRetryCovered && RetryShape.IsSphere() && PrimaryShape.IsSphere() &&
				RetryShape.GetSphereRadius() == PrimaryShape.GetSphereRadius() && RetryRotation == PrimaryRotation;
		}
	}
	if (!bUsedAnalyticAuthority)
	{
		Speed::Analytic::FStaticWorldQueryAudit::RecordLegacySweep();
		bHit = World->SweepSingleByChannel(UnrealHit, Start, End,
			Kinematics.Rotation, GetCollisionChannel(), GetCollisionShape(),
			Params, GetResponseParams());
	}
	Speed::Analytic::FStaticWorldQueryAudit::RecordSingle(
		Speed::Analytic::EStaticQuerySite::WheelSuspensionProbe,
		Start, End, Kinematics.Rotation, GetCollisionShape(),
		static_cast<uint8>(GetCollisionChannel()), GetResponseParams(), bHit, UnrealHit);
	if (!bHit)
    {
        // Legacy sweep false is not an authority/coverage certificate.
        ObserveDefinitiveMiss(bDefinitiveAnalytic);
#if !UE_BUILD_SHIPPING
        ObserveActualProbe(false, bUsedAnalyticAuthority ? TEXT("analytic") : TEXT("unreal"));
#endif
		if (bUsedAnalyticAuthority && CVarSkyLeagueSuspensionForceDebug.GetValueOnAnyThread() != 0)
		{
			UE_LOG(WheelSubBodyLog, Warning,
				TEXT("[SuspensionAnalyticMiss] Frame=%d Wheel=%d Start=%s End=%s Hit=%d Time=%.9g Source=%016llX Surface=%016llX Feature=%016llX Primitive=%016llX Group=%016llX Point=%s Normal=%s ErrorCm=%.3f"),
				ParentComponent ? ParentComponent->NumFrame() : -1,
				Idx(), *Start.ToString(), *End.ToString(),
				AnalyticHit.bHit ? 1 : 0, AnalyticHit.Time,
				AnalyticHit.SourceId, AnalyticHit.SurfaceId,
				AnalyticHit.FeatureId, AnalyticHit.PrimitiveId,
				AnalyticHit.CanonicalGroupId,
				*AnalyticHit.Point.ToString(), *AnalyticHit.Normal.ToString(),
				AnalyticHit.GeometricErrorBoundCm);
		}
        return false;
    }

	OutHit = bUsedAnalyticAuthority
		? SHitResult::FromAnalyticHit(
			AnalyticHit, Delta, UnrealHit.Component.Get())
		: SHitResult::FromUnrealHit(UnrealHit, Delta);
    OutHit.ImpactNormal = Speed::QuantizeUnitNormal(OutHit.ImpactNormal);
#if !UE_BUILD_SHIPPING
    ObserveActualProbe(true, bUsedAnalyticAuthority ? TEXT("analytic") : TEXT("unreal"));
#endif
    return true;
}

bool USWheelSubBody::SweepSuspensionOnGround(SHitResult& OutHit, const float& delta)
{
    UWorld* World = GetWorld();
    if (!World || !ParentComponent) return false;

    FVector CurrentPos = WorldPos();
    const bool bWasOnGround = IsOnGround();

    FTransform ChassisTM(ParentComponent->GetPhysRotation(), ParentComponent->GetPhysLocation());
    FVector WorldRestingPos = ChassisTM.TransformPosition(GetLocalOffset());
    FVector CarUpVector = ChassisTM.GetUnitAxis(EAxis::Z);
    FVector Start = FVector::ZeroVector;
    FVector End = FVector::ZeroVector;
    GetSuspensionSweepSegment(delta, Start, End);
    float NewSpringDisplacement = PredictNextDisplacement(delta); // if wheel will be in air next frame
    SHitResult OldCurrentHit = CurrentHit;
    // auto Sphere = SSphere(WorldPos(), Radius(), FVector::ZeroVector, FVector::ZeroVector);
    // Sphere.DrawDebug(GetWorld());

    bool ret = false;
    SHitResult ProbeHit;
    const bool bHasGroundHit = ProbeSuspensionOnGroundObserved(ProbeHit, delta,
        bObservePrimarySuspension ? &PrimarySuspensionMiss : nullptr);
    if (bHasGroundHit && (!WheelComponent || WheelComponent->DoesWheelReachGround(*this, ProbeHit)))
    {
        OutHit = ProbeHit;
        SetOnGround(true);
        ret = true;
        auto OldNormal = OldCurrentHit.ImpactNormal;
        auto NewNormal = OutHit.ImpactNormal;
        auto OldCurrentDot = FVector::DotProduct(OldCurrentHit.ImpactNormal, OutHit.ImpactNormal);
        // detect wheel is transitionning from ground to wall or wall to ground
        if (!NewNormal.Equals(OldNormal))
        {
            ParentComponent->RcvImpactOnSubBody(*this, OutHit.ImpactPoint);
            // UE_LOG(WheelSubBodyLog, Warning, TEXT("[CCDWheel(%d)] [%s] NumFrame=%d, Wheel transitioned between ground/wall contact"),
            //	Idx(), *ParentComponent->GetRole(), ParentComponent->NumFrame());
        }
    }
    else if (RecallSphereAtImpact(OutHit)) // nothing at the end of the step, neither sphere, box, cylinder nor ground
    {
        SetOnGround(true);
        ret = true;
    }
    else
    {
#if !(UE_BUILD_SHIPPING)
        if (CVarSkyLeagueSuspensionForceDebug.GetValueOnAnyThread() != 0)
        {
            UE_LOG(WheelSubBodyLog, Log,
                TEXT("[SuspensionSweep] Frame=%d Wheel=%d Result=Miss WasGrounded=%d Start=%s End=%s CurrentPos=%s Rest=%s CarUp=%s SpringDisp=%.3f NewDisp=%.3f MaxRaise=%.3f MaxDrop=%.3f Radius=%.3f PrevHitN=%s PrevHitLoc=%s Vel=%s"),
                ParentComponent->NumFrame(),
                Idx(),
                bWasOnGround ? 1 : 0,
                *Start.ToString(),
                *End.ToString(),
                *CurrentPos.ToString(),
                *WorldRestingPos.ToString(),
                *CarUpVector.ToString(),
                SpringDisplacement(),
                NewSpringDisplacement,
                SuspensionMaxRaise(),
                SuspensionMaxDrop(),
                Radius(),
                *OldCurrentHit.ImpactNormal.ToString(),
                *OldCurrentHit.Location.ToString(),
                *ParentComponent->GetPhysCOMVelocity().ToString());
        }
#endif
        SetOnGround(false);
    }
    if (WheelComponent)
    {
        WheelComponent->NotifyWheelOnGroundStateChanged();
    }
    return ret;
}

bool USWheelSubBody::SweepSuspensionOnSpheres(SHitResult& OutHit,  const float& delta)
{
    if (!ProbeSuspensionOnSpheres(OutHit, delta))
        return false;

    SetOnGround(true);
    if (WheelComponent)
    {
        WheelComponent->NotifyWheelOnGroundStateChanged();
    }
    // ParentComponent->SetHadImpactThisFrame(true);

    return true;
}

void USWheelSubBody::ObserveSphereAtImpact(const USphereSubBody& Sphere, float Delta)
{
    FSphereAtImpact Seen;
    if (!LetsSpheresThrough() || !PWheel || !PSuspension || !ProbeSuspensionOnSpheres(Seen.Hit, Delta, &Sphere))
        return;
    const FTransform ChassisTM(ParentComponent->GetPhysRotation(), ParentComponent->GetPhysLocation());
    Seen.LocalFrame = ParentComponent->NumFrame();
    Seen.LocalPoint = ChassisTM.InverseTransformPositionNoScale(Seen.Hit.ImpactPoint);
    Seen.LocalNormal = ChassisTM.InverseTransformVectorNoScale(Seen.Hit.ImpactNormal);
    // Several impacts in one step: the one that reached highest into the wheel stays.
    if (!SphereAtImpact.IsSet() || SphereAtImpact->LocalFrame != Seen.LocalFrame || Seen.LocalPoint.Z > SphereAtImpact->LocalPoint.Z)
        SphereAtImpact = Seen;
}

bool USWheelSubBody::TryComputePushOffSphere(const USphereSubBody& Sphere, float Delta, FVector& OutForce, FVector& OutPoint,
    float TimePassed, double* OutSteps, bool bAroundStep)
{
    if (!LetsSpheresThrough() || !PWheel || !PSuspension || !WheelComponent
        || (IsOnGround() && CurrentHit.SubBody.Get() != &Sphere))
        return false;

    const bool bPushed = PushOnSphere.IsSet() && PushOnSphere->Sphere.Get() == &Sphere
        && PushOnSphere->LocalFrame == ParentComponent->NumFrame();
    SHitResult Reached;
    if (!OutSteps)
    {
        if (!ProbeSuspensionOnSpheres(Reached, Delta, &Sphere)) return false;
    }
    else
    {
        const double Passed = FMath::Clamp(double(TimePassed) / double(Delta), 0.0, 1.0);
        if (bAroundStep)
        {
            // The pushes of the steps before this one reach half a step before its start. Of its own, the car has the elapsed part.
            *OutSteps = ReadStepsInSphere(Sphere, Delta, 0.5 + Passed, Reached) - (bPushed ? Passed * PushOnSphere->Steps : 0.0);
        }
        else
        {
            if (!ProbeSuspensionOnSpheres(Reached, Delta, &Sphere, bPushed ? 0.0 : SearchBeyondWheel(Sphere, Delta))) return false;
            // A wheel that already pushes in this step has given the elapsed part of that push.
            *OutSteps = bPushed ? FMath::Lerp(PushOnSphere->Steps, 1.0, Passed) : FirstPushStepsOn(Reached, Sphere, Delta);
        }
        if (*OutSteps <= 0.0) return false;
        // Out of the sphere, a wheel has the force of one that just touches it.
        MoveIntoReach(Reached);
    }
    const float Force = ComputePushAt(Reached);
    OutForce = Force * Reached.ImpactNormal;
    OutPoint = Reached.ImpactPoint;
    return Force > 0.0f;
}

double USWheelSubBody::SearchBeyondWheel(const USphereSubBody& Sphere, float Delta) const
{
    const ISpeedComponent* Met = Sphere.GetParentComponent();
    return Met ? 2.0 * Delta * (Met->GetPhysVelocityAtPoint(WorldPos()) - ParentComponent->GetPhysVelocityAtPoint(WorldPos())).Size() : 0.0;
}

void USWheelSubBody::MoveIntoReach(SHitResult& Reached) const
{
    const FTransform ChassisTM(ParentComponent->GetPhysRotation(), ParentComponent->GetPhysLocation());
    const FVector Short = FMath::Max(0.0, -DepthInSphere(Reached)) * ChassisTM.GetUnitAxis(EAxis::Z);
    Reached.ImpactPoint += Short;
    Reached.Location += Short;
}

float USWheelSubBody::ComputePushAt(const SHitResult& Contact)
{
    const FTransform ChassisTM(ParentComponent->GetPhysRotation(), ParentComponent->GetPhysLocation());
    const FVector Anchor = ChassisTM.TransformPosition(GetLocalOffset() + PSuspension->Setup().MaxLength * FVector::UpVector);
    const float Length = FVector::DotProduct(Anchor - Contact.Location, ChassisTM.GetUnitAxis(EAxis::Z));
    const float Displacement = QuantizeSuspensionDisplacement(PSuspension->Setup().MaxLength
        - FMath::Max(0.0f, Length - PSuspension->Setup().RaycastSafetyMargin));
    return ComputePushAgainst(Contact, QuantizeSuspensionDisplacement(SpringDisplacement()), Displacement);
}

float USWheelSubBody::ComputePushAgainst(const SHitResult& Contact, float LastDisplacement, float Displacement)
{
    const float NormalVelocity = FVector::DotProduct(ParentComponent->GetPhysVelocityAtPoint(Contact.ImpactPoint), Contact.ImpactNormal);
    // The car's own law reads the contact of the wheel: show it this one while it computes.
    const bool bWasInContact = PWheel->InContact();
    float Force = 0.0f;
    {
        TGuardValue<SHitResult> Shown(CurrentHit, Contact);
        PWheel->SetOnGround(true);
        if (!WheelComponent->TryComputeWheelSuspensionForceOverride(*this, LastDisplacement, Displacement, NormalVelocity, Force))
        {
            Force = ComputeQuantizedSuspensionForce(*PSuspension, LastDisplacement, Displacement, NormalVelocity, true,
                bUseIncreasingDisplacementAsCompression, SuspensionStiffnessForceScale, SuspensionStiffnessReferenceDisplacement,
                SuspensionPreRestCompressionDampingScale, bClampNegativeSuspensionDisplacement, bDisableSuspensionBumpStopForce);
        }
        PWheel->SetOnGround(bWasInContact);
    }
    return QuantizeSuspensionForce(FMath::Max(0.0f, Force));
}

bool USWheelSubBody::RenewPushOnSphere()
{
    if (!RestsOnSphereItLetsThrough() || !ParentComponent || !PWheel || !PSuspension || !WheelComponent) return false;
    const SHitResult Contact = CurrentHit;
    const float Push = ComputePushAgainst(Contact, DisplacementBeforeForce, QuantizeSuspensionDisplacement(SpringDisplacement()));
    // The length of a first push stays: it counts the time spent in the sphere before this step, at the velocity of that time.
    SuspensionForce = QuantizeSuspensionForce(Push * (PushOnSphere.IsSet() ? LengthOfContactPush() : 1.0f));
    return true;
}

double USWheelSubBody::FirstPushSteps(double Depth, double Travel)
{
    // No longer closing in: one whole push for a wheel that is in the sphere.
    if (Travel <= 0.0) return Depth < 0.0 ? 0.0 : 1.0;
    // Never in the sphere for more than one step before the first push. The half step then goes with the speed, so nothing jumps where
    // the wheel stops closing in.
    return Depth < Travel ? FMath::Max(0.0, Depth / Travel + 0.5) : 1.0 + 0.5 * Travel / Depth;
}

double USWheelSubBody::StepsInSphere(double Depth, double Travel, double Before, double After)
{
    if (Travel == 0.0) return Depth < 0.0 ? 0.0 : Before + After;
    // Closing in, the wheel is in the sphere from Depth / Travel steps ago on. Leaving, for as many more steps.
    return FMath::Clamp((Travel > 0.0 ? After : Before) + Depth / FMath::Abs(Travel), 0.0, Before + After);
}

double USWheelSubBody::PushStepsAround(double Depth, double Travel, double Taken, bool bTouchedBefore)
{
    if (!bTouchedBefore && (Travel <= 0.0 || Depth > Travel))
    {
        // It did not come this deep by itself: the body met the sphere inside the last step. It pushes until its own push sends it out.
        if (Depth <= 0.0) return 0.0;
        const double Exit = FMath::Sqrt(Travel * Travel + 2.0 * FMath::Max(0.0, Taken) * Depth);
        const double Ahead = Exit > Travel ? FMath::Min(0.5, 2.0 * Depth / (Exit - Travel)) : 0.5;
        // Nothing jumps where the sphere stays against the body, nor where a wheel that still closes in may have come by itself.
        return Travel > 0.0 ? FMath::Lerp(Ahead, PushStepsAround(Depth, Travel, Taken, true), Travel / Depth) : Ahead;
    }
    const double Steps = StepsInSphere(Depth, Travel), Before = Depth - 0.5 * Travel;
    if (Taken <= 0.0) return Steps;
    if (Before < 0.0)
    {
        // Out of the sphere when the step begins: it reaches it in this step, or not at all.
        if (Steps <= 0.0) return 0.0;
        // Steps of push that send it back at the speed at which it came. When they all fit in this step, one whole push.
        const double Bounce = 2.0 * Travel / Taken;
        if (Bounce <= Steps) return 1.0;
        // The car moves by this push from the start of the step, before the wheel is in the sphere. So much of it that, with the
        // pushes of the next steps, the wheel still leaves at the speed at which it came.
        return 0.5 * (1.0 + Bounce - FMath::Sqrt(FMath::Max(0.0, FMath::Square(1.0 + Bounce) - 4.0 * Bounce * Steps)));
    }
    // In the sphere since before this step. Leaving: its speed when it comes out, its own push included.
    const double Leaving = FMath::Sqrt(Travel * Travel + 2.0 * Taken * Before);
    if (Travel + Leaving >= Taken) return 1.0;
    // It comes out in this step. Slower than by half a whole push, the rest of one goes with it.
    return (Travel < 0.0 ? 2.0 * Before / (Leaving - Travel) : (Travel + Leaving) / Taken) + FMath::Max(0.0, 1.0 - 2.0 * Leaving / Taken);
}

double USWheelSubBody::DepthInSphere(const SHitResult& Reached) const
{
    const FTransform ChassisTM(ParentComponent->GetPhysRotation(), ParentComponent->GetPhysLocation());
    const FVector Up = ChassisTM.GetUnitAxis(EAxis::Z);
    return FVector::DotProduct(Reached.ImpactPoint - ChassisTM.TransformPosition(GetLocalOffset()), Up) + SuspensionMaxDrop() + Radius();
}

bool USWheelSubBody::ReadDepthAndTravel(const SHitResult& Reached, const USphereSubBody& Sphere, float Delta, double& OutDepth, double& OutTravel) const
{
    const ISpeedComponent* Met = Sphere.GetParentComponent();
    if (!Met) return false;
    OutDepth = DepthInSphere(Reached) * FVector::DotProduct(Reached.ImpactNormal, ParentComponent->GetPhysUpVector());
    const double Closing = FVector::DotProduct(Met->GetPhysVelocityAtPoint(Reached.ImpactPoint)
        - ParentComponent->GetPhysVelocityAtPoint(Reached.ImpactPoint), Reached.ImpactNormal);
    OutTravel = Closing * Delta;
    return true;
}

double USWheelSubBody::FirstPushStepsOn(const SHitResult& Reached, const USphereSubBody& Sphere, float Delta) const
{
    double Depth, Travel;
    return ReadDepthAndTravel(Reached, Sphere, Delta, Depth, Travel) ? FirstPushSteps(Depth, Travel) : 1.0;
}

double USWheelSubBody::ReadStepsInSphere(const USphereSubBody& Sphere, float Delta, double Before, SHitResult& OutReached) const
{
    double Depth, Travel;
    return ProbeSuspensionOnSpheres(OutReached, Delta, &Sphere, SearchBeyondWheel(Sphere, Delta))
        && ReadDepthAndTravel(OutReached, Sphere, Delta, Depth, Travel) ? StepsInSphere(Depth, Travel, Before) : 0.0;
}

USWheelSubBody::FPushOnSphere USWheelSubBody::ReadPushAround(const USphereSubBody& Sphere, float Delta, SHitResult& OutReached)
{
    FPushOnSphere Push;
    Push.Sphere = &Sphere;
    Push.LocalFrame = ParentComponent->NumFrame();
    Push.Steps = 0.0;
    double Depth, Travel;
    if (!PWheel || !WheelComponent || !ProbeSuspensionOnSpheres(OutReached, Delta, &Sphere, SearchBeyondWheel(Sphere, Delta))
        || !ReadDepthAndTravel(OutReached, Sphere, Delta, Depth, Travel))
        return Push;
    SHitResult Touched = OutReached;
    MoveIntoReach(Touched);
    const double Taken = TravelTakenBy(ComputePushAt(Touched), Touched, Delta);
    Push.Steps = PushStepsAround(Depth, Travel, Taken, TouchedAtLastUpdate(Delta));
    if (Depth < 0.0 && Travel > 0.0)
    {
        Push.NextDepth = Depth + Travel;
        Push.StepsAtOnce = Taken > 0.0 ? FMath::Max(1.0, 2.0 * Travel / Taken) : 1.0;
    }
    return Push;
}

bool USWheelSubBody::TouchedAtLastUpdate(float Delta) const
{
    return QuantizeSuspensionDisplacement(SpringDisplacement()) > QuantizeSuspensionDisplacement(PredictNextDisplacement(Delta));
}

double USWheelSubBody::TravelTakenBy(double Force, const SHitResult& Contact, float Delta) const
{
    const double CarMass = ParentComponent->GetPhysMass();
    const FVector Turn = FVector::CrossProduct(Contact.ImpactPoint - ParentComponent->GetPhysCOM(), Contact.ImpactNormal);
    const double PerForce = (CarMass > 0.0 ? 1.0 / CarMass : 1.0)
        + FVector::DotProduct(Turn, ParentComponent->ComputeWorldInvInertiaTensor().TransformVector(Turn));
    return FMath::Max(0.0, Force * PerForce) * Delta * Delta;
}

bool USWheelSubBody::PushesNearbySphere() const
{
    return PushOnSphere.IsSet() && PushOnSphere->Near.IsSet();
}

float USWheelSubBody::LengthOfContactPush() const
{
    return PushOnSphere->Near.IsSet() ? 0.0f : float(PushOnSphere->Steps);
}

bool USWheelSubBody::TryComputePushNearSphere(FVector& OutForce, FVector& OutPoint)
{
    if (!PushesNearbySphere() || !ParentComponent || !PWheel || !PSuspension || !WheelComponent) return false;
    const SHitResult& Contact = PushOnSphere->Near.GetValue();
    const float Force = QuantizeSuspensionForce(ComputePushAt(Contact) * float(PushOnSphere->Steps));
    OutForce = Force * Contact.ImpactNormal;
    OutPoint = Contact.ImpactPoint;
    return Force > 0.0f;
}

bool USWheelSubBody::PushAllAtOnceIfGoneByNextStep(const FVector& Acceleration, const FVector& SpinAcceleration, float Delta)
{
    if (!PushesNearbySphere() || PushOnSphere->Steps >= PushOnSphere->StepsAtOnce) return false;
    const SHitResult& Contact = PushOnSphere->Near.GetValue();
    const FVector Given = Acceleration + FVector::CrossProduct(SpinAcceleration, Contact.ImpactPoint - ParentComponent->GetPhysCOM());
    if (PushOnSphere->NextDepth - FVector::DotProduct(Given, Contact.ImpactNormal) * Delta * Delta >= 0.0) return false;
    PushOnSphere->Steps = PushOnSphere->StepsAtOnce;
    return true;
}

void USWheelSubBody::KeepPushOnSphere(const FVector& Acceleration, const FVector& SpinAcceleration)
{
    if (!PushOnSphere.IsSet()) return;
    PushOnSphere->Acceleration = Acceleration;
    PushOnSphere->SpinAcceleration = SpinAcceleration;
}

void USWheelSubBody::ObserveSphereBeforeImpact(const USphereSubBody& Sphere, float Delta)
{
    SphereBeforeImpact.Reset();
    if (!LetsSpheresThrough() || !ParentComponent || !PWheel || !PSuspension || !WheelComponent
        || (IsOnGround() && CurrentHit.SubBody.Get() != &Sphere))
        return;
    FSphereBeforeImpact Seen;
    if (ProbeSuspensionOnSpheres(Seen.Contact, Delta, &Sphere, SearchBeyondWheel(Sphere, Delta))
        && ReadDepthAndTravel(Seen.Contact, Sphere, Delta, Seen.Depth, Seen.Travel))
        SphereBeforeImpact = Seen;
}

void USWheelSubBody::RecountSteps(double Depth, double Closing, double Leaving, double Passed, double& OutTaken, double& OutLate)
{
    OutTaken = OutLate = 0.0;
    if (Closing <= 0.0 || (Leaving <= 0.0 && Depth <= 0.0)) return;
    // When the sphere reaches the wheel, and when it leaves it, in this step or not. The other way round, it never reaches it.
    const double In = Passed - Depth / Closing, Out = Leaving > 0.0 ? FMath::Min(1.0, Passed + Depth / Leaving) : 1.0;
    // The push of this step counts from half a step before its start to half a step after.
    const double From = FMath::Max(-0.5, In);
    if (From < 0.5) OutTaken = 1.0 - FMath::Clamp((FMath::Min(Out, 0.5) - From) / (0.5 - From), 0.0, 1.0);
    OutLate = FMath::Max(0.0, Out - FMath::Max(0.5, In));
    // A wheel that still closes in may have come by itself for the next step, which then counts this half step for that part.
    if (Leaving < 0.0) OutLate = FMath::Max(0.0, OutLate - 0.5 * FMath::Min(1.0, -Leaving / (Depth - Leaving * (1.0 - Passed))));
}

bool USWheelSubBody::ReadPushRecount(const USphereSubBody& Sphere, float Delta, float TimePassed, FPushRecount& Out)
{
    Out = FPushRecount();
    const TOptional<FSphereBeforeImpact> Seen = SphereBeforeImpact;
    SphereBeforeImpact.Reset();
    double Depth, Travel, Late;
    if (!Seen.IsSet() || Delta <= 0.0f || !ReadDepthAndTravel(Seen->Contact, Sphere, Delta, Depth, Travel)) return false;
    RecountSteps(Seen->Depth, Seen->Travel, -Travel, FMath::Clamp(double(TimePassed) / double(Delta), 0.0, 1.0), Out.Taken, Late);
    if (PushOnSphere.IsSet() && PushOnSphere->Sphere.Get() == &Sphere && PushOnSphere->LocalFrame == ParentComponent->NumFrame())
    {
        Out.Velocity = (Out.Taken * Delta) * PushOnSphere->Acceleration;
        Out.Spin = (Out.Taken * Delta) * PushOnSphere->SpinAcceleration;
    }
    else
    {
        Out.Taken = 0.0;
    }
    if (Late > 0.0 && !bLateTimeCounted && !TouchedAtLastUpdate(Delta))
    {
        SHitResult Touched = Seen->Contact;
        MoveIntoReach(Touched);
        Out.Point = Touched.ImpactPoint;
        Out.Impulse = (Late * Delta * ComputePushAt(Touched)) * Touched.ImpactNormal;
    }
    return Out.Taken > 0.0 || !Out.Impulse.IsZero();
}

void USWheelSubBody::BookPushRecount(const FPushRecount& Recount, double Taken)
{
    bLateTimeCounted |= !Recount.Impulse.IsZero();
    if (!PushOnSphere.IsSet()) return;
    PushOnSphere->Acceleration *= 1.0 - Taken;
    PushOnSphere->SpinAcceleration *= 1.0 - Taken;
    PushOnSphere->Steps *= 1.0 - Taken;
}

void USWheelSubBody::MeasurePushOnSphere(float Delta, bool bAroundStep)
{
    ForgetPushOnSphere();
    const USphereSubBody* Sphere = RestsOnSphereItLetsThrough() ? Cast<USphereSubBody>(CurrentHit.SubBody.Get()) : nullptr;
    if (!ParentComponent || !PSuspension) return;
    if (bAroundStep)
    {
        if (!LetsSpheresThrough() || (IsOnGround() && !Sphere)) return;
        // A wheel in the air pushes the sphere it is in for longest.
        for (const TWeakObjectPtr<USphereSubBody>& Candidate : ExternalSphereSubBodies)
        {
            const USphereSubBody* Other = Candidate.Get();
            if (!Other || (Sphere && Other != Sphere)) continue;
            SHitResult Reached;
            const FPushOnSphere Push = ReadPushAround(*Other, Delta, Reached);
            if (!Sphere && Push.Steps <= (PushOnSphere.IsSet() ? PushOnSphere->Steps : 0.0)) continue;
            PushOnSphere = Push;
            // The contact of a wheel may be recalled from an impact inside the last step: where the sphere is now decides.
            if (Push.Steps <= 0.0 || (Sphere && DepthInSphere(Reached) >= 0.0)) continue;
            MoveIntoReach(Reached);
            PushOnSphere->Near = Reached;
        }
        return;
    }
    if (!Sphere) return;
    // First step in contact, with a spring still at full length. A jump restarts the count, and only the spring tells it then.
    const bool bArrives = GetConsecutiveGroundFrames() <= 1 && !TouchedAtLastUpdate(Delta);
    PushOnSphere.Emplace();
    PushOnSphere->Sphere = Sphere;
    PushOnSphere->LocalFrame = ParentComponent->NumFrame();
    if (bArrives) PushOnSphere->Steps = FirstPushStepsOn(CurrentHit, *Sphere, Delta);
}

void USWheelSubBody::ForgetPushOnSphere()
{
    PushOnSphere.Reset();
    SphereBeforeImpact.Reset();
    bLateTimeCounted = false;
}

bool USWheelSubBody::RecallSphereAtImpact(SHitResult& OutHit) const
{
    if (!SphereAtImpact.IsSet() || SphereAtImpact->LocalFrame != ParentComponent->NumFrame()
        || !SphereAtImpact->Hit.SubBody.IsValid() || !LetsSpheresThrough())
        return false;
    const FTransform ChassisTM(ParentComponent->GetPhysRotation(), ParentComponent->GetPhysLocation());
    OutHit = SphereAtImpact->Hit;
    OutHit.ImpactPoint = ChassisTM.TransformPositionNoScale(SphereAtImpact->LocalPoint);
    OutHit.ImpactNormal = Speed::QuantizeUnitNormal(ChassisTM.TransformVectorNoScale(SphereAtImpact->LocalNormal));
    OutHit.Location = OutHit.ImpactPoint + Radius() * ChassisTM.GetUnitAxis(EAxis::Z);
    return true;
}

bool USWheelSubBody::ProbeSuspensionOnSpheres(SHitResult& OutHit, float delta, const USphereSubBody* Only, double Beyond) const
{
    // --------------------------------------------------
    // Build suspension sweep segment
    // --------------------------------------------------
    FTransform ChassisTM(ParentComponent->GetPhysRotation(), ParentComponent->GetPhysLocation());
    const FVector CarUp = ChassisTM.GetUnitAxis(EAxis::Z);

    const FVector WorldRest = ChassisTM.TransformPosition(GetLocalOffset());
    const FVector Start = WorldRest + SuspensionMaxRaise() * CarUp;

    const float NewDisp = PredictNextDisplacement(delta);
    const FVector End =
        WorldPos() +
        (NewDisp - SpringDisplacement() - CollisionMargin()) * CarUp;

    // --------------------------------------------------
    // Prepare This Sphere
    // --------------------------------------------------
    SSphere ThisSphere(
        Start,
        Radius(),
        FVector::ZeroVector,
        FVector::ZeroVector
    );

    // A wheel that is not solid for spheres reaches them along the suspension axis only, down to the bottom of the wheel.
    const bool bProbeWithRay = LetsSpheresThrough();
    bool bHit = false;
    float BestTOI = delta;

    SHitResult BestHit;
    TWeakObjectPtr<USphereSubBody> BestSphere = nullptr;
    const TArray<TWeakObjectPtr<USphereSubBody>>& OtherSpheres = ExternalSphereSubBodies;

    for (const auto& OtherSphereRef : OtherSpheres)
    {
        // The game thread can destroy this body during the step, so every new read
        // of the weak reference can come back empty: resolve it once per candidate.
        USphereSubBody* OtherSphere = OtherSphereRef.Get();
        if (!OtherSphere) continue;
        if (OtherSphere->GetOwner() == GetOwner()) continue;
        if (Only && OtherSphere != Only) continue;

        // Ignore already-hit Spheres this frame
        if (IgnoredComponents.Contains(OtherSphere))
            continue;

        SSphere OSphere = OtherSphere->MakeSphere();

        SHitResult Hit = bProbeWithRay
            ? SSRay().IntersectDuringMovement(OSphere, Start, End - (Radius() + Beyond) * CarUp, delta)
            : ThisSphere.IntersectDuringMovement(OSphere, Start, End, delta);
        if (!Hit.bHit)
            continue;

        if (Hit.TOI < BestTOI)
        {
            BestTOI = Hit.TOI;
            BestHit = Hit;
            BestSphere = OtherSphereRef;
            bHit = true;
        }
    }

    if (!bHit)
        return false;

    OutHit = BestHit;
    // Geometric intersections do not carry the selected support component.
    // UpdateSuspension needs it to clamp attraction on non-static supports.
    OutHit.Component = BestSphere.Get();
    OutHit.SubBody = BestSphere.Get();
    OutHit.FrameTag = ParentComponent->NumFrame();
    OutHit.ImpactNormal = Speed::QuantizeUnitNormal(OutHit.ImpactNormal);
    OutHit.Location = OutHit.ImpactPoint + Radius() * (bProbeWithRay ? CarUp : OutHit.ImpactNormal);
    return true;
}

bool USWheelSubBody::SweepSuspensionOnBoxes(SHitResult& OutHit, const float& delta)
{
    // --------------------------------------------------
    // Build suspension sweep segment
    // --------------------------------------------------
    FTransform ChassisTM(ParentComponent->GetPhysRotation(), ParentComponent->GetPhysLocation());
    const FVector CarUp = ChassisTM.GetUnitAxis(EAxis::Z);

    const FVector WorldRest = ChassisTM.TransformPosition(GetLocalOffset());
    const FVector Start = WorldRest + SuspensionMaxRaise() * CarUp;

    const float NewDisp = PredictNextDisplacement(delta);
    const FVector End =
        WorldPos() +
        (NewDisp - SpringDisplacement() - CollisionMargin()) * CarUp;

    // --------------------------------------------------
    // Prepare This Sphere
    // --------------------------------------------------
    SSphere ThisSphere(
        Start,
        Radius(),
        FVector::ZeroVector,
        FVector::ZeroVector
    );

    bool bHit = false;
    float BestTOI = delta;

    SHitResult BestHit;
    TWeakObjectPtr<UBoxSubBody> BestBox = nullptr;
	const TArray<TWeakObjectPtr<UBoxSubBody>>& OtherBoxes = ExternalBoxSubBodies;

    for (const auto& OtherBoxRef : OtherBoxes)
    {
        // The game thread can destroy this body during the step, so every new read
        // of the weak reference can come back empty: resolve it once per candidate.
        UBoxSubBody* OtherBox = OtherBoxRef.Get();
        if (!OtherBox) continue;
        if (OtherBox->GetOwner() == GetOwner()) continue;

        // Ignore already-hit Boxes this frame
        if (IgnoredComponents.Contains(OtherBox))
            continue;

        SSBox OBox = OtherBox->MakeBox();

        SHitResult Hit = ThisSphere.IntersectDuringMovement(OBox, Start, End, delta);
        if (!Hit.bHit)
            continue;

        if (Hit.TOI < BestTOI)
        {
            BestTOI = Hit.TOI;
            BestHit = Hit;
            BestBox = OtherBoxRef;
            bHit = true;
        }
    }

    if (!bHit)
        return false;

    OutHit = BestHit;
    // Preserve the selected support for suspension and contact classification.
    OutHit.Component = BestBox.Get();
    OutHit.SubBody = BestBox.Get();
    OutHit.FrameTag = ParentComponent->NumFrame();
    OutHit.ImpactNormal = Speed::QuantizeUnitNormal(OutHit.ImpactNormal);
    OutHit.Location = OutHit.ImpactPoint + Radius() * OutHit.ImpactNormal;

    SetOnGround(true);
    if (WheelComponent)
    {
        WheelComponent->NotifyWheelOnGroundStateChanged();
    }
    // ParentComponent->SetHadImpactThisFrame(true);

    return true;
}

void USWheelSubBody::UpdateSuspension(const float& delta)
{
    if (delta <= KINDA_SMALL_NUMBER)
        return;

    bCrossedIntoCompressionThisFrame = false;

    FTransform ChassisTM(ParentComponent->GetPhysRotation(), ParentComponent->GetPhysLocation());
    const FVector Up = ChassisTM.GetUnitAxis(EAxis::Z);
    // update steering angle
    UpdateSteerAngle(delta);

    if (IsOnGround())
    {
        // compute world anchor pos
        FVector SuspensionAnchorWorldPos = ChassisTM.TransformPosition(GetLocalOffset() +
            PSuspension->Setup().MaxLength * FVector::UpVector);
        const FVector SuspensionAxis = Up; // Car Up Vector
        const float ProjectedCompression = FVector::DotProduct(SuspensionAnchorWorldPos - CurrentHit.Location, SuspensionAxis);

        // update suspension state
        const float LastDisplacement = QuantizeSuspensionDisplacement(SpringDisplacement());
        DisplacementBeforeForce = LastDisplacement;
        float NewDesiredLength = ProjectedCompression + Radius();
        SetQuantizedSuspensionLength(*PSuspension, NewDesiredLength, Radius());
        const float SuspensionDelta = QuantizeSuspensionDelta(delta);
        PSuspension->Simulate(SuspensionDelta);
        const float CurrentDisplacement = QuantizeSuspensionDisplacement(SpringDisplacement());
        bCrossedIntoCompressionThisFrame = LastDisplacement < 0.0f &&
            CurrentDisplacement >= 0.0f;
        FSuspensionForceDebugData ForceDebugData;
		FVector RelativePointVelocity=ParentComponent->GetPhysVelocityAtPoint(CurrentHit.ImpactPoint);
        FVector SurfaceVelocity;
        if(TryGetPrescribedSupportVelocity(CurrentHit.ImpactPoint,SurfaceVelocity))RelativePointVelocity-=SurfaceVelocity;
        const float ProjectedVelocity = RelativePointVelocity.Dot(CurrentHit.ImpactNormal);
        SuspensionForce = ComputeQuantizedSuspensionForce(*PSuspension, LastDisplacement,
            CurrentDisplacement, ProjectedVelocity, ClampsSuspensionForceToPositive(),
            bUseIncreasingDisplacementAsCompression,
            SuspensionStiffnessForceScale,
            SuspensionStiffnessReferenceDisplacement,
            SuspensionPreRestCompressionDampingScale,
            bClampNegativeSuspensionDisplacement,
            bDisableSuspensionBumpStopForce,
            &ForceDebugData);
		float SuspensionForceOverride = 0.0f;
		if (WheelComponent && WheelComponent->TryComputeWheelSuspensionForceOverride(
			*this, LastDisplacement, CurrentDisplacement, ProjectedVelocity,
			SuspensionForceOverride))
		{
			SuspensionForce = QuantizeSuspensionForce(SuspensionForceOverride);
		}
        PSuspension->SetLastDisplacement(CurrentDisplacement);

		const float Dot = FVector::DotProduct(CurrentHit.ImpactNormal, FVector::UpVector);
		// Keep full support through both gutters. Only fade at the final ceiling
		// approach so gravity can release the car without letting the chassis
		// bottom out throughout the upper transition.
		const float CeilingFadeStart = FMath::Clamp(
			CVarSkyLeagueSuspensionCeilingFadeStartNormalZ.GetValueOnAnyThread(),
			-0.999f, 0.0f);
		const float CeilingFadeAlpha = FMath::GetMappedRangeValueClamped(
			FVector2D(-1.0f, CeilingFadeStart), FVector2D(0.0f, 1.0f), Dot);
		// A sphere right above an overturned vehicle is no ceiling: the wheels that let it through push as they do on any side of it.
		const float SuspensionScale = RestsOnSphereItLetsThrough() || (WheelComponent && WheelComponent->KeepsSuspensionForceOnCeiling())
			? 1.0f : FMath::SmoothStep(0.0f, 1.0f, CeilingFadeAlpha);

        // apply suspension scale
        SuspensionForce *= SuspensionScale;
        const float SuspensionMaxValue = MaxSuspensionForce;
        /*if (FMath::Abs(SuspensionForce) > SuspensionMaxValue)
        {
            UE_LOG(WheelSubBodyLog, Warning, TEXT("[Suspension] In frame %d, Suspension is way too strong!!!! For Wheel num %d SuspensionForce = %f"),
                ParentComponent->NumFrame(), Idx(), SuspensionForce);
        }*/
        // A jumping wheel may keep a sweep hit while its suspension extends,
        // but it must no longer pull the chassis back toward that support.
        const bool bClampJumpForce =
            CVarSkyLeagueSuspensionJumpStateClampsNegativeForce.GetValueOnAnyThread() != 0 &&
            HasJumpUnilateralSupport();
        const bool bClampPositive = bClampJumpForce || ClampsSuspensionForceToPositive() ||
            CVarSkyLeagueSuspensionClampPositiveForce.GetValueOnAnyThread() != 0;
        const float MaxAttractiveForce = FMath::Max(
            0.0f, CVarSkyLeagueSuspensionMaxAttractiveForce.GetValueOnAnyThread());
        const float MaxAttractionMinNormalZ = FMath::Clamp(
            CVarSkyLeagueSuspensionMaxAttractiveForceMinNormalZ.GetValueOnAnyThread(),
            -1.0f, 1.0f);
        const bool bCappedAttractionSupport = FVector::DotProduct(
            CurrentHit.ImpactNormal.GetSafeNormal(), FVector::UpVector)
            >= MaxAttractionMinNormalZ;
        const float MinSuspensionForce = bClampPositive
            ? 0.0f
            : (bCappedAttractionSupport && MaxAttractiveForce > 0.0f
                ? -FMath::Min(MaxAttractiveForce, SuspensionMaxValue)
                : -SuspensionMaxValue);
        SuspensionForce = FMath::Clamp(
            SuspensionForce, MinSuspensionForce, SuspensionMaxValue);
		// Special Actor case: if we do not hit the ground but an other actor, we keep suspension force only for positive values
        // to avoid wheel to stick to it too much and create unrealistic behavior.
        if (CurrentHit.Component.IsValid() &&
            CurrentHit.Component->Mobility !=
            EComponentMobility::Static)
        {
            SuspensionForce = FMath::Max(0.0f, SuspensionForce);
        }
        if (PushOnSphere.IsSet()) SuspensionForce *= LengthOfContactPush();
        SuspensionForce = QuantizeSuspensionForce(SuspensionForce);
#if !(UE_BUILD_SHIPPING)
        if (CVarSkyLeagueSuspensionForceDebug.GetValueOnAnyThread() != 0)
        {
            const FVector ParentVelocity = ParentComponent ? ParentComponent->GetPhysCOMVelocity() : FVector::ZeroVector;
            UE_LOG(WheelSubBodyLog, Log,
                TEXT("[SuspensionForce] Frame=%d Wheel=%d Dt=%.5f SuspDt=%.5f HitTOI=%.5f PenDepth=%.3f LastDisp=%.3f CurDisp=%.3f ForceLastDisp=%.3f ForceCurDisp=%.3f SpringLen=%.3f NewDesiredLen=%.3f ProjectedCompression=%.3f Rest=%.1f Stiff=%.1f Damp=%.1f WheelRelativeVelocity=%.3f Damping=%.1f Compress=%d PreRestCompress=%d Raw=%.1f Quant=%.1f Scale=%.3f Final=%.1f VelZ=%.3f HitN=%s HitLoc=%s"),
                ParentComponent ? ParentComponent->NumFrame() : INDEX_NONE,
                Idx(),
                delta,
                SuspensionDelta,
                CurrentHit.TOI,
                CurrentHit.PenetrationDepth,
                LastDisplacement,
                CurrentDisplacement,
                ForceDebugData.ForceLastDisplacement,
                ForceDebugData.ForceCurrentDisplacement,
                SpringLength(),
                NewDesiredLength,
                ProjectedCompression,
                ForceDebugData.RestingForce,
                ForceDebugData.StiffnessForce,
                ForceDebugData.DampingForce,
                ForceDebugData.WheelRelativeVelocity,
                ForceDebugData.Damping,
                ForceDebugData.bCompression ? 1 : 0,
                ForceDebugData.bPreRestCompression ? 1 : 0,
                ForceDebugData.UnclampedForce,
                ForceDebugData.QuantizedForce,
                SuspensionScale,
                SuspensionForce,
                ParentVelocity.Z,
                *CurrentHit.ImpactNormal.ToString(),
                *CurrentHit.Location.ToString());
        }
#endif
    }
    else
    {
        SuspensionForce = 0.0;

        const float LastDisplacement = QuantizeSuspensionDisplacement(SpringDisplacement());
        const float NextAirLength = ComputeNextAirLength(delta);
        SetQuantizedSuspensionLength(*PSuspension, NextAirLength, Radius());
        PWheel->SetWheelLoadForce(0.f);
        PSuspension->Simulate(QuantizeSuspensionDelta(delta));
        PSuspension->SetLastDisplacement(QuantizeSuspensionDisplacement(SpringDisplacement()));
#if !(UE_BUILD_SHIPPING)
        if (CVarSkyLeagueSuspensionForceDebug.GetValueOnAnyThread() != 0)
        {
            const float CurrentDisplacement = QuantizeSuspensionDisplacement(SpringDisplacement());
            const FVector ParentVelocity = ParentComponent ? ParentComponent->GetPhysCOMVelocity() : FVector::ZeroVector;
            const FVector ParentUp = ParentComponent ? ParentComponent->GetPhysUpVector().GetSafeNormal() : FVector::UpVector;
            UE_LOG(WheelSubBodyLog, Log,
                TEXT("[SuspensionAir] Frame=%d Wheel=%d Dt=%.5f LastDisp=%.3f CurDisp=%.3f NextAirLength=%.3f SpringLen=%.3f WorldPos=%s CarUp=%s Vel=%s PrevHitN=%s PrevHitLoc=%s"),
                ParentComponent ? ParentComponent->NumFrame() : INDEX_NONE,
                Idx(),
                delta,
                LastDisplacement,
                CurrentDisplacement,
                NextAirLength,
                SpringLength(),
                *WorldPos().ToString(),
                *ParentUp.ToString(),
                *ParentVelocity.ToString(),
                *CurrentHit.ImpactNormal.ToString(),
                *CurrentHit.Location.ToString());
        }
#endif
    }
}



/*SSphere USWheelSubBody::MakeSphere(const unsigned int& NumFrame, const float& RemainingDelta, const float& TimePassed) const
{
    // --- 1) Car kinematics ---
    SKinematic CarKS0 = ParentComponent->GetKinematicStateForFrame(NumFrame);
    SKinematic CarKS1 = CarKS0.Integrate(TimePassed);
    SKinematic CarKS2 = CarKS1.Integrate(RemainingDelta);

    // --- 2) Chassis transforms ---
    const FTransform TM1(CarKS1.Rotation, CarKS1.Location);
    const FTransform TM2(CarKS2.Rotation, CarKS2.Location);

    const FVector Up1 = TM1.GetUnitAxis(EAxis::Z);
    const FVector Up2 = TM2.GetUnitAxis(EAxis::Z);

    // --- 3) Wheel positions ---
    const float Disp1 = PredictNextDisplacement(TimePassed);
    const float Disp2 = PredictNextDisplacement(TimePassed + RemainingDelta);

    const FVector Start =
        WorldPosFromCarTransform(TM1) +
        (Disp1 - SpringDisplacement()) * Up1;

    const FVector End =
        WorldPosFromCarTransform(TM2) +
        (Disp2 - SpringDisplacement()) * Up2;

    // --- 4) Wheel velocity at t = TimePassed ---
    const FVector r1 = Start - CarKS1.Location;
    const FVector v1 = CarKS1.Velocity + FVector::CrossProduct(CarKS1.AngularVelocity, r1);

    // --- 5) Constant acceleration matching Start -> End ---
    FVector a = FVector::ZeroVector;
    if (RemainingDelta > KINDA_SMALL_NUMBER)
    {
        a = 2.f * (End - Start - v1 * RemainingDelta)
            / (RemainingDelta * RemainingDelta);
    }

    // --- 6) Build sphere ---
    return SSphere(
        Start,
        Radius(),
        v1,
        a
    );
}*/

void USWheelSubBody::ApplyImpulse(const FVector& LinearImpulse, const FVector& WorldPoint)
{
    if (WheelComponent)
    {
        const FVector ContactNormal = CurrentHit.ImpactNormal.GetSafeNormal();
        const float ContactGroundDot = FVector::DotProduct(ContactNormal, FVector::UpVector);
        const float CarUpGroundDot = FVector::DotProduct(WheelComponent->GetPhysUpVector().GetSafeNormal(), FVector::UpVector);
        FVector VelAtPoint = WheelComponent->GetPhysVelocityAtPoint(WorldPoint);
        FVector BodyVelocity=WheelComponent->GetPhysCOMVelocity(),SurfaceVelocity;
        if(TryGetPrescribedSupportVelocity(WorldPoint,SurfaceVelocity)){VelAtPoint-=SurfaceVelocity;BodyVelocity-=SurfaceVelocity;}
        const float vN = FVector::DotProduct(VelAtPoint, ContactNormal);
        const float BodyVN = FVector::DotProduct(BodyVelocity, ContactNormal);
        const float SkipMaxInwardNormalVelocity = FMath::Max(0.0f, CVarSkyLeagueSuspensionSkipOverextendedWheelContactMaxInwardNormalVelocity.GetValueOnAnyThread());
        const float SkipMaxInwardBodyNormalVelocity = FMath::Max(0.0f, CVarSkyLeagueSuspensionSkipOverextendedWheelContactMaxInwardBodyNormalVelocity.GetValueOnAnyThread());
        if (CVarSkyLeagueSuspensionSkipOverextendedWheelContact.GetValueOnAnyThread() != 0 &&
            QuantizeSuspensionDisplacement(SpringDisplacement()) < 0.0f &&
            ContactGroundDot >= CVarSkyLeagueSuspensionSkipOverextendedWheelContactMinGroundDot.GetValueOnAnyThread() &&
            CarUpGroundDot >= CVarSkyLeagueSuspensionSkipOverextendedWheelContactMinCarUpDot.GetValueOnAnyThread() &&
            vN >= -SkipMaxInwardNormalVelocity &&
            BodyVN >= -SkipMaxInwardBodyNormalVelocity)
        {
#if !(UE_BUILD_SHIPPING)
            if (CVarSkyLeagueSuspensionForceDebug.GetValueOnAnyThread() != 0)
            {
                UE_LOG(WheelSubBodyLog, Log,
                    TEXT("[SuspensionForce] Frame=%d Wheel=%d SkipOverextendedWheelContact Disp=%.3f ContactGroundDot=%.3f CarUpGroundDot=%.3f vN=%.3f BodyVN=%.3f VelZ=%.3f"),
                    WheelComponent->NumFrame(),
                    Idx(),
                    QuantizeSuspensionDisplacement(SpringDisplacement()),
                    ContactGroundDot,
                    CarUpGroundDot,
                    vN,
                    BodyVN,
                    WheelComponent->GetPhysCOMVelocity().Z);
            }
#endif
            return;
        }

        FVector N = ContactNormal;
        UpdateContactVelocityLock();

        const FVector ContactPoint = GetContactImpulseApplicationPoint();
        const FVector r = ContactPoint - WheelComponent->GetPhysCOM();
        const FMatrix InvI = WheelComponent->ComputeWorldInvInertiaTensor();
        const FVector rxn = FVector::CrossProduct(r, N);
        const FVector term = FVector::CrossProduct(
            InvI.TransformVector(rxn), r);

        const float invMassEff =
            (1.f / WheelComponent->GetPhysMass()) + FVector::DotProduct(N, term);

        // UE_LOG(WheelSubBodyLog, Log, TEXT("[CCDWheel(%d)] RegisterWheelGroundContact at NumFrame=%d"),
        //    Idx(), WheelComponent->NumFrame());
        WheelComponent->RegisterWheelGroundContact({
            this,
            CurrentHit.Component,
            CurrentHit.ImpactPoint,
            CurrentHit.FaceIndex,
			CurrentHit.SourceId,
			CurrentHit.SurfaceId,
			CurrentHit.FeatureId,
            ContactPoint,
            N,
            r,
            vN,
            invMassEff,
            QuantizeSuspensionDisplacement(SpringDisplacement()),
            IsContactVelocityLocked(),
            !bUseCompressionCrossingContactImpulse && !WasOnGroundPreviousFrame(),
            IsAtSuspensionBumpStop()
            });
	}
}

float USWheelSubBody::PredictNextDisplacement(const float& delta) const
{
    float DisplacementInput = ComputeNextAirLength(delta) - PSuspension->Setup().RaycastSafetyMargin - Radius();
    DisplacementInput = FMath::Max(0.f, DisplacementInput);
    return MaxLength() - DisplacementInput;
}

float USWheelSubBody::ComputeNextAirLength(const float& DeltaTime) const
{
    return MaxLength() + SuspensionMaxDrop() + Radius();
}


void USWheelSubBody::HandleTimers()
{
    if (bIsJumping > 0)
    {
        bIsJumping--;
    }
}

void USWheelSubBody::UpdatePhysicsState(const float& delta)
{
    // --- 1. Base axes from chassis ---
    const FVector CarUp = ParentComponent->GetPhysUpVector();
    const FVector CarFwd = ParentComponent->GetPhysForwardVector();
    const FVector CarRight = ParentComponent->GetPhysRightVector();

    UpAxis = CarUp; // stays constant

    // --- 2. Compute steering rotation around UpAxis ---
    // SteeringAngle in radians
    FQuat SteerQuat(UpAxis, SteeringAngle);

    // --- 3. Apply steering to forward axis ---
    ForwardAxis = SteerQuat.RotateVector(CarFwd).GetSafeNormal();

    // --- 4. Right axis = orthogonal ---
    RightAxis = FVector::CrossProduct(UpAxis, ForwardAxis).GetSafeNormal();

    // --- 5. Update rolling angle (rotation around RightAxis) ---
    // update omega
    Omega = ParentComponent->GetPhysForwardSpeed() / FMath::Max(Radius(), KINDA_SMALL_NUMBER);
    float angVel = AngularVelocity(); // rad/s
    RollAngle += angVel * delta;
    RollAngle = FMath::Fmod(RollAngle, 2.f * PI);

    // --- 6. World position from suspension ---
    FVector pos = WorldPos();

    // --- 7. Fill render data struct for the visual thread ---
    RenderData.WorldPosition = pos;
    RenderData.UpAxis = UpAxis;
    RenderData.ForwardAxis = ForwardAxis;
    RenderData.RightAxis = RightAxis;

    RenderData.SpringOffset = SuspensionRestLength() - SpringLength();

    RenderData.SteerRotation = FQuat(UpAxis, SteeringAngle);
    RenderData.RollRotation = FQuat(RightAxis, RollAngle);
}

void USWheelSubBody::UpdateSteerAngle(const float& delta)
{
    float steerInput = 0.0;
    if (WheelComponent)
    {
		steerInput = WheelComponent->GetPhysSteeringInput(); // expected to be in range [-1, 1]
    }

    if (IsSteeringEnabled())
    {
        float speed = ParentComponent->GetPhysCOMVelocity().Size();

        // saturation max speed
        float normSpeed = FMath::Clamp(speed / ParentComponent->GetPhysMaxSpeed(), 0.f, 1.f);

        // steering reduction curve
        float steerFactor =
            1.0f
            - 0.85f * normSpeed;  // 1.0 at low speeds, ~0.25 at max speed

        if (speed < 300.f)
            steerFactor *= 1.2f; // +20%

        // final angle
        SteeringAngle = FMath::DegreesToRadians(MaxSteeringAngle() * steerInput * steerFactor);
    }
    else
    {
        SteeringAngle = 0.0f;
    }
}

FVector USWheelSubBody::WorldPos() const
{
    FTransform ChassisTM(ParentComponent->GetPhysRotation(), ParentComponent->GetPhysLocation());
    return WorldPosFromCarTransform(ChassisTM);
}

FVector USWheelSubBody::SteeringPos() const
{
    const FVector ChassisUp = ParentComponent->GetPhysUpVector();

    // Compute world position of the wheel
    const FVector WheelPosWS = WorldPos();

    // Get the world center of mass of the vehicle
    const FVector CoMWorld = ParentComponent->GetPhysCOM();

    // Compute the vertical distance between the wheel and the center of mass
    const float VerticalDist = FVector::DotProduct((WheelPosWS - CoMWorld), ChassisUp);

    // Project the wheel onto the horizontal plane of the CoM
    const FVector SteeringPosWS = WheelPosWS - VerticalDist * ChassisUp;

    return SteeringPosWS;
}

FVector USWheelSubBody::WorldPosFromCarTransform(const FTransform& CarTransform) const
{
	return CarTransform.TransformPosition(GetLocalOffset() +
        SpringDisplacement() * FVector::UpVector);
}

FVector USWheelSubBody::GetSuspensionDirectionWS() const
{
    return -ParentComponent->GetPhysUpVector();
}

float USWheelSubBody::Radius() const
{
    // IAmSpeed models gameplay wheels as spheres. The serialized sub-body
    // radius is therefore authoritative; the Chaos wheel class only supplies
    // legacy vehicle/suspension setup and may intentionally use disk geometry.
    return GetRadius();
}

float USWheelSubBody::ChaosEffectiveRadius() const
{
    return PWheel ? PWheel->GetEffectiveRadius() : 0.0f;
}

float USWheelSubBody::AngularVelocity() const
{
    return Omega;
}

void USWheelSubBody::SetAngularVelocity(const float& InOmega)
{
    Omega = InOmega;
}

float USWheelSubBody::SpringDisplacement() const
{
    return PSuspension ? PSuspension->GetLastDisplacement() : 0.0f;
}

float USWheelSubBody::ContactSpringDisplacement() const
{
    if (!PSuspension || !ParentComponent || !IsOnGround())
    {
        return SpringDisplacement();
    }

    return ContactSpringDisplacement(CurrentHit);
}

float USWheelSubBody::ContactSpringDisplacement(const SHitResult& ContactHit) const
{
    if (!PSuspension || !ParentComponent)
    {
        return SpringDisplacement();
    }
    const FTransform ChassisTM(
        ParentComponent->GetPhysRotation(), ParentComponent->GetPhysLocation());
    const FVector Up = ChassisTM.GetUnitAxis(EAxis::Z);
    const FVector SuspensionAnchor = ChassisTM.TransformPosition(
        GetLocalOffset() + PSuspension->Setup().MaxLength * FVector::UpVector);
    const float ProjectedCompression = FVector::DotProduct(
        SuspensionAnchor - ContactHit.Location, Up);
    const float DisplacementInput = FMath::Max(
        0.0f, ProjectedCompression - PSuspension->Setup().RaycastSafetyMargin);
    return QuantizeSuspensionDisplacement(
        PSuspension->Setup().MaxLength - DisplacementInput);
}
float USWheelSubBody::SpringLength() const
{
    return PSuspension->GetSpringLength();
}

float USWheelSubBody::GetLastDisplacement() const
{
    return PSuspension->GetLastDisplacement();
}

void USWheelSubBody::SetLastDisplacement(const float& displacement)
{
    PSuspension->SetLastDisplacement(displacement);
}

float USWheelSubBody::MaxLength() const
{
    return PSuspension->Setup().MaxLength;
}

float USWheelSubBody::SuspensionRestLength() const
{
	return ChaosWheel->SuspensionMaxRaise;
}

float USWheelSubBody::SuspensionMaxRaise() const
{
    return SuspensionMaxRaiseOverride >= 0.0f
        ? SuspensionMaxRaiseOverride
        : ChaosWheel->SuspensionMaxRaise;
}

float USWheelSubBody::SuspensionMaxDrop() const
{
    return SuspensionMaxDropOverride >= 0.0f
        ? SuspensionMaxDropOverride
        : ChaosWheel->SuspensionMaxDrop;
}

void USWheelSubBody::ConfigureSuspensionTravel(const float MaxRaise, const float MaxDrop)
{
    SuspensionMaxRaiseOverride = FMath::Max(0.0f, MaxRaise);
    SuspensionMaxDropOverride = FMath::Max(0.0f, MaxDrop);
    if (ChaosWheel)
    {
        ChaosWheel->SuspensionMaxRaise = SuspensionMaxRaiseOverride;
        ChaosWheel->SuspensionMaxDrop = SuspensionMaxDropOverride;
    }
}

bool USWheelSubBody::HasConfiguredSuspensionTravel() const
{
    return SuspensionMaxRaiseOverride >= 0.0f && SuspensionMaxDropOverride >= 0.0f;
}

float USWheelSubBody::SuspensionSpringRateCm() const
{
    return bUseSuspensionForceModelOverride
        ? SuspensionSpringRateCmOverride
        : SuspensionSpringRate * 100.0f;
}

bool USWheelSubBody::IsAtSuspensionBumpStop() const
{
    if (bUseCompressionCrossingContactImpulse)
    {
        return bCrossedIntoCompressionThisFrame;
    }
    return ContactSpringDisplacement() >= FMath::Max(
        0.0f, CVarSkyLeagueSuspensionBumpStopStartCompression.GetValueOnAnyThread());
}

float USWheelSubBody::StaticSpringCompression() const
{
    return ConfiguredStaticSpringCompression;
}

void USWheelSubBody::ConfigureStaticSpringCompression(const float RestingForce)
{
    const float SpringRate = SuspensionSpringRateCm();
    ConfiguredStaticSpringCompression = SpringRate > SMALL_NUMBER
        ? QuantizeSuspensionDisplacement(RestingForce / SpringRate)
        : 0.0f;
}

float USWheelSubBody::SuspensionCompressionDamping() const
{
    return SuspensionCompressionDampingOverride;
}

float USWheelSubBody::SuspensionReboundDamping() const
{
    return SuspensionReboundDampingOverride;
}

bool USWheelSubBody::UsesDirectSuspensionDamping() const
{
    return bUseSuspensionForceModelOverride;
}

bool USWheelSubBody::ClampsSuspensionForceToPositive() const
{
    return bUseSuspensionForceModelOverride &&
		(bClampSuspensionForceToPositive ||
			(bClampPositiveUntilFirstCompression && !bContactVelocityLocked));
}

void USWheelSubBody::ConfigureSuspensionForceModel(const float SpringRateCm,
    const float CompressionDamping, const float ReboundDamping,
	const bool bClampForceToPositive)
{
    bUseSuspensionForceModelOverride = true;
    bClampSuspensionForceToPositive = bClampForceToPositive;
    SuspensionSpringRateCmOverride = FMath::Max(0.0f, SpringRateCm);
    SuspensionCompressionDampingOverride = FMath::Max(0.0f, CompressionDamping);
    SuspensionReboundDampingOverride = FMath::Max(0.0f, ReboundDamping);
}

void USWheelSubBody::SetUseEffectiveSuspensionSweepRadius(const bool bEnabled)
{
    bUseEffectiveSuspensionSweepRadius = bEnabled;
}

void USWheelSubBody::SetUseIncreasingDisplacementAsCompression(const bool bEnabled)
{
    bUseIncreasingDisplacementAsCompression = bEnabled;
}

void USWheelSubBody::SetClampPositiveUntilFirstCompression(const bool bEnabled)
{
    bClampPositiveUntilFirstCompression = bEnabled;
}

void USWheelSubBody::SetUseCompressionCrossingContactImpulse(const bool bEnabled)
{
	bUseCompressionCrossingContactImpulse = bEnabled;
}

void USWheelSubBody::SetGroundForceApplicationMode(const uint8 Mode)
{
	GroundForceApplicationMode = FMath::Min<uint8>(Mode, 3);
	ContactImpulseApplicationMode = GroundForceApplicationMode;
}

void USWheelSubBody::SetContactImpulseApplicationMode(const uint8 Mode)
{
	ContactImpulseApplicationMode = FMath::Min<uint8>(Mode, 3);
}

FVector USWheelSubBody::GetSuspensionForceApplicationPoint() const
{
	switch (GroundForceApplicationMode)
	{
	case 2:
		return WorldPos();
	case 3:
		return WorldPos() - SpringDisplacement() * ParentComponent->GetPhysUpVector();
	default:
		return CurrentHit.ImpactPoint;
	}
}

FVector USWheelSubBody::GetContactImpulseApplicationPoint() const
{
	switch (ContactImpulseApplicationMode)
	{
	case 1:
		return CurrentHit.ImpactPoint;
	case 3:
		return WorldPos() - SpringDisplacement() * ParentComponent->GetPhysUpVector();
	default:
		return WorldPos();
	}
}

void USWheelSubBody::ConfigureSuspensionForceBehavior(const float StiffnessScale,
    const float StiffnessReferenceDisplacement,
    const float PreRestCompressionDampingScale,
    const bool bClampNegativeDisplacement,
    const bool bDisableBumpStopForce)
{
    SuspensionStiffnessForceScale = FMath::Max(0.0f, StiffnessScale);
    SuspensionStiffnessReferenceDisplacement = StiffnessReferenceDisplacement;
    SuspensionPreRestCompressionDampingScale = FMath::Max(
        0.0f, PreRestCompressionDampingScale);
    bClampNegativeSuspensionDisplacement = bClampNegativeDisplacement;
    bDisableSuspensionBumpStopForce = bDisableBumpStopForce;
}

float USWheelSubBody::GetSuspensionDampingReboundRatio() const
{
    return SuspensionDampingReboundRatio;
}

float USWheelSubBody::GetSuspensionDampingCompressionRatio() const
{
    return SuspensionDampingCompressionRatio;
}

float USWheelSubBody::GetSuspensionForce() const
{
    return SuspensionForce;
}

bool USWheelSubBody::IsContactVelocityLocked() const
{
    return bContactVelocityLocked;
}

bool USWheelSubBody::WasOnGroundPreviousFrame() const
{
    return bWasOnGroundPrevFrame;
}

bool USWheelSubBody::IsOnGround() const
{
	if(PWheel == nullptr)
	{
		return false;
	}
    return PWheel->InContact();
}

bool USWheelSubBody::IsOnStaticObject() const
{
    const UPrimitiveComponent* Support = CurrentHit.Component.Get();
    return IsOnGround() && CurrentHit.bHit && IsValid(Support)
        && Support->GetMobility() == EComponentMobility::Static;
}

bool USWheelSubBody::LetsSpheresThrough() const
{
    return WheelComponent && WheelComponent->WheelsLetSpheresThrough();
}

float USWheelSubBody::SphereRestAcceleration() const
{
    return WheelComponent ? WheelComponent->GetWheelSphereRestAcceleration() : 0.0f;
}

bool USWheelSubBody::RestsOnSphereItLetsThrough() const
{
    return IsOnGround() && Cast<USphereSubBody>(CurrentHit.SubBody.Get()) && LetsSpheresThrough();
}

bool USWheelSubBody::IsOnDynamicObject() const
{
    const UPrimitiveComponent* Support = CurrentHit.Component.Get();
    return IsOnGround() && CurrentHit.bHit && IsValid(Support)
        && Support->GetMobility() == EComponentMobility::Movable;
}

void USWheelSubBody::SetOnGround(const bool& on_ground)
{
    if (on_ground) ClearPrimarySuspensionMiss();
    bool bWasOnGround = IsOnGround();

    if (!bWasOnGround && on_ground)
    {
        const float NormalSpeed = FVector::DotProduct(ParentComponent->GetPhysVelocityAtPoint(WorldPos()), CurrentHit.ImpactNormal);

        // Real impact
        if (NormalSpeed < -5.0f) // cm/s, to tune
        {
			ParentComponent->RcvImpactOnSubBody(*this, CurrentHit.ImpactPoint);
        }
    }

    // RegisterWheelContact
    if (on_ground)
    {
        if (!bCountedGroundFrame)
        {
            ConsecutiveGroundFrames = FMath::Min<uint8>(ConsecutiveGroundFrames + 1, 31);
            bCountedGroundFrame = true;
        }
        ApplyImpulse(FVector::UpVector, CurrentHit.ImpactPoint);
    }
    else
    {
        ConsecutiveGroundFrames = 0;
        ResetContactVelocityLock();
    }

    PWheel->SetOnGround(on_ground);
}

void USWheelSubBody::SetIsJumping(const uint8 NbFrames)
{
    bIsJumping = NbFrames;
    if (NbFrames > 0)
    {
        ConsecutiveGroundFrames = 0;
        ResetContactVelocityLock();
    }
}

uint8 USWheelSubBody::IsJumping() const
{
    return bIsJumping;
}

void USWheelSubBody::SetJumpUnilateralSupport(const bool bEnabled)
{
    bJumpUnilateralSupport = bEnabled;
}

bool USWheelSubBody::HasJumpUnilateralSupport() const
{
    return bJumpUnilateralSupport;
}

uint8 USWheelSubBody::GetConsecutiveGroundFrames() const
{
    return ConsecutiveGroundFrames;
}

void USWheelSubBody::SetConsecutiveGroundFrames(const uint8 Frames)
{
    ConsecutiveGroundFrames = FMath::Min<uint8>(Frames, 31);
}

void USWheelSubBody::UpdateContactVelocityLock()
{
    if (QuantizeSuspensionDisplacement(SpringDisplacement()) >= 0.0f)
    {
        bContactVelocityLocked = true;
    }
}

void USWheelSubBody::ResetContactVelocityLock()
{
    bContactVelocityLocked = false;
}

bool USWheelSubBody::IsSteeringEnabled() const
{
    return PWheel->SteeringEnabled;
}

float USWheelSubBody::MaxSteeringAngle() const
{
    return PWheel->MaxSteeringAngle;
}

float USWheelSubBody::GetSuspensionOffset() const
{
    return SpringDisplacement();
}

FVector USWheelSubBody::GetHitContactNormal() const
{
    if (IsOnGround())
    {
        return CurrentHit.ImpactNormal;
    }
    else
    {
        return FVector::ZeroVector;
    }
}

bool USWheelSubBody::TryGetSuspensionAxisContactPoint(FVector& OutPoint) const
{
    return IsOnGround() && TryGetSuspensionAxisPointOnPlane(GetHitContactPoint(), GetHitContactNormal(), OutPoint);
}

bool USWheelSubBody::TryGetSuspensionAxisPointOnPlane(const FVector& PlanePoint, const FVector& PlaneNormal, FVector& OutPoint) const
{
    if (!ParentComponent) return false;
    const FVector Up = ParentComponent->GetPhysUpVector().GetSafeNormal();
    const FVector Normal = PlaneNormal.GetSafeNormal();
    const double Slope = FVector::DotProduct(Up, Normal);
    if (Slope < 0.1) return false;
    const FVector Hub = WorldPos();
    OutPoint = Hub - Up * (FVector::DotProduct(Hub - PlanePoint, Normal) / Slope);
    return true;
}

bool USWheelSubBody::TryTraceSuspensionAxis(FVector& OutPoint, FVector& OutNormal) const
{
    // A steep axis meets the surface further than the radius; the contact below it is never two radii away in a normal climb.
    return IsOnGround() && !IsOnDynamicObject() && TryTraceSuspensionAxisOverLength(2.0 * Radius(), OutPoint, OutNormal);
}

bool USWheelSubBody::TryTraceSuspensionAxisOverLength(const double Length, FVector& OutPoint, FVector& OutNormal) const
{
    const Speed::IStaticCollisionWorld* World = ParentComponent ? ParentComponent->GetStaticCollisionWorldForFrame() : nullptr;
    if (!World) return false;
    const FVector Up = ParentComponent->GetPhysUpVector().GetSafeNormal();
    Speed::Analytic::FWorldQuery Query;
    Query.Shape = Speed::Analytic::EQueryShape::Ray;
    Query.Start = WorldPos();
    Query.End = Query.Start - Length * Up;
    Query.TraceChannel = static_cast<uint8>(GetCollisionChannel());
    Query.BlockingObjectTypes = Speed::GetBlockingResponseMask(GetResponseParams().CollisionResponse);
    Query.bApplyCollisionFilter = true;
    Query.bAuthorityOnly = true;
    Query.bIncludeCompactPatches = true;
    const Speed::Analytic::FWorldHit Hit = World->SweepSingle(Query);
    if (!Hit.bHit || Hit.bStartPenetrating || FVector::DotProduct(Up, FVector(Hit.Normal)) < 0.1) return false;
    OutPoint = FVector(Hit.Point);
    OutNormal = FVector(Hit.Normal).GetSafeNormal();
    return true;
}

FVector USWheelSubBody::GetHitContactPoint() const
{
    if (IsOnGround())
    {
        return CurrentHit.ImpactPoint;
    }

    return WorldPos();
}

void USWheelSubBody::SetHitContactNormal(const FVector& ImpactNormal)
{
    CurrentHit.ImpactNormal = ImpactNormal;
}

const SWheelRenderData& USWheelSubBody::GetRenderData() const
{
    return RenderData;
}

void USWheelSubBody::SetRollAngle(const float& angle)
{
    FRotator RollRot(RenderData.RollRotation);
    RollRot.Roll = FMath::RadiansToDegrees(angle);
    RenderData.RollRotation = FQuat(RollRot);
}

float USWheelSubBody::GetRollAngle() const
{
    FRotator RollRot(RenderData.RollRotation);
    return FMath::DegreesToRadians(RollRot.Roll);
}

void USWheelSubBody::SetChaosWheel(UChaosVehicleWheel* InChaosWheel)
{
    ChaosWheel = InChaosWheel;
    if (ChaosWheel && SuspensionMaxRaiseOverride >= 0.0f
        && SuspensionMaxDropOverride >= 0.0f)
    {
        ChaosWheel->SuspensionMaxRaise = SuspensionMaxRaiseOverride;
        ChaosWheel->SuspensionMaxDrop = SuspensionMaxDropOverride;
    }
}

void USWheelSubBody::SetWheelSim(Chaos::FSimpleWheelSim* InPWheel)
{
	PWheel = InPWheel;
	if (!PWheel)
	{
		return;
	}
	PWheel->SetMassPerWheel(WheelMass);
    SetMass(WheelMass);
}

void USWheelSubBody::SetSuspensionSim(Chaos::FSimpleSuspensionSim* InPSuspension)
{
    PSuspension = InPSuspension;
	// Print parameters for debug
	// UE_LOG(WheelSubBodyLog, Warning, TEXT("WheelSubBody %d Suspension parameters: MaxLength= %.2f, SpringRate= %.2f, CompressionDamping= %.2f, ReboundDamping= %.2f"),
    //    Idx(), PSuspension->Setup().MaxLength, PSuspension->Setup().SpringRate, PSuspension->Setup().CompressionDamping, PSuspension->Setup().ReboundDamping);
}

void USWheelSubBody::SetLocalOffset(const FVector& InLocalOffset)
{
    SetRelativeLocation(InLocalOffset);
}

// Same engine state type and the same existing quantization helpers as the
// actual native air branch. Only this copy's smoothing ring is ever touched.
#include "IAmSpeed/World/Collision/NativeSuspensionPrepareValues.h"
bool USWheelSubBody::PredictColdAirSuspensionPreparation(const Speed::FPreparedNativeOwnerBinding& binding,
    int32 index,float restoredLastDisplacement,float delta,Speed::FNativePrepareGTFields& expected,
    Speed::Analytic::Certified::FDistanceBudget& budget,FString& reason) const
{
    expected={};reason.Reset();
    if(!binding.NativeObject||!binding.Adapter||
        !Speed::MatchesNativePrepareGTBinding(*binding.NativeObject,*binding.Adapter,binding)||
        GetParentComponent()!=binding.Adapter||index!=Idx()||!PSuspension||!PSuspension->SetupPtr||
        !PWheel||!ChaosWheel||!ParentComponent||!ParentComponent->IsFrozen()||
        !Speed::IsEmptyNativeInitialHit(CurrentHit)||IsOnGround()||
        !FMath::IsFinite(restoredLastDisplacement)||!FMath::IsFinite(delta)||delta<=KINDA_SMALL_NUMBER)
    {reason=TEXT("Cold air copy predictor actual binding/domain unavailable");return false;}
    int32 matches=0;for(const auto& row:binding.Bodies)if(row.Body==this&&row.Class)++matches;
    const auto* debug=IConsoleManager::Get().FindConsoleVariable(TEXT("p.SkyLeague.Suspension.ForceDebug"));
    if(matches!=1||!debug||debug->GetInt()!=0)
    {reason=TEXT("Cold air copy requires complete child identity and no extra debug smoothing getter");return false;}
    Speed::PreparationValues::FSuspensionCopy copy(*PSuspension);
    const auto& setup=copy.Setup();
    if(setup.SuspensionSmoothing<0||setup.SuspensionSmoothing>NUM_SUS_AVERAGING||
        (setup.SuspensionSmoothing&&(copy.GetAveragingCount()<0||copy.GetAveragingCount()>=setup.SuspensionSmoothing||
            copy.GetAveragingNum()<0||copy.GetAveragingNum()>setup.SuspensionSmoothing)))
    {reason=TEXT("Actual smoothing ring is outside native array domain");return false;}
    // RecoverWheelState precedes UpdatePhysicsState. Rendering samples one
    // spring length BEFORE the real air branch sets length and simulates.
    copy.SetLastDisplacement(restoredLastDisplacement);
    const float renderOffset=SuspensionRestLength()-copy.GetSpringLength();
    // Technical conversion bounds, not a physical tolerance. Preserve the
    // exact native float expressions before calling the existing quantizers.
    const auto roundable=[](float v)
    {
        if(!FMath::IsFinite(v))return false;
        const double rounded=FMath::FloorToDouble(double(v)+0.5);
        return rounded>=double(MIN_int32)&&rounded<=double(MAX_int32);
    };
    const float maxLength=MaxLength(),maxDrop=SuspensionMaxDrop(),radius=Radius();
    if(!FMath::IsFinite(renderOffset)||!FMath::IsFinite(maxLength)||!FMath::IsFinite(maxDrop)||
        !FMath::IsFinite(radius)||radius<=0||!FMath::IsFinite(setup.MaxLength)||
        !FMath::IsFinite(setup.RaycastSafetyMargin)||!FMath::IsFinite(setup.SpringRate)||
        !FMath::IsFinite(setup.CompressionDamping)||!FMath::IsFinite(setup.ReboundDamping))
    {reason=TEXT("Cold air copy contains non-finite consumed configuration");return false;}
    const float nextAirLength=maxLength+maxDrop+radius;
    const float rawInput=nextAirLength-setup.RaycastSafetyMargin-radius;
    const float displacementInput=FMath::Max(0.f,rawInput);
    const float springDisplacement=setup.MaxLength-displacementInput;
    const float scaledDisplacement=springDisplacement*SpeedConstants::SuspScale;
    const float reciprocalDelta=1.f/FMath::Max(delta,SMALL_NUMBER);
    if(!FMath::IsFinite(nextAirLength)||!FMath::IsFinite(rawInput)||
        !roundable(scaledDisplacement)||!roundable(reciprocalDelta))
    {reason=TEXT("Cold air copy quantizer input is outside native int32 conversion domain");return false;}
    SetQuantizedSuspensionLength(copy,nextAirLength,radius);
    copy.Simulate(QuantizeSuspensionDelta(delta));
    if(!FMath::IsFinite(copy.GetSuspensionForce())||
        !roundable(copy.GetLastDisplacement()*SpeedConstants::SuspScale))
    {reason=TEXT("Cold air copy simulation output is non-finite or not quantizable");return false;}
    copy.SetLastDisplacement(QuantizeSuspensionDisplacement(copy.GetLastDisplacement()));
    const FString k=FString::Printf(TEXT("car.wheel[%d]"),index);
    bool ok=copy.Append(k+TEXT(".suspension"),expected,budget);
    ok=expected.Float(k+TEXT(".native.render_spring_offset"),renderOffset,budget)&&ok;
    ok=expected.Float(k+TEXT(".native.SuspensionForce"),0.f,budget)&&ok;
    ok=expected.Scalar(k+TEXT(".native.bCrossedIntoCompressionThisFrame"),false,budget)&&ok;
    ok=expected.Float(k+TEXT(".wheel_sim.ForceIntoSurface"),0.f,budget)&&ok;
    ok=expected.Scalar(k+TEXT(".wheel_sim.bInContact"),false,budget)&&ok;
    ok=expected.Scalar(k+TEXT(".in_contact"),false,budget)&&ok;
    if(!ok){expected={};reason=TEXT("Cold air copy predictor budget exhausted");}return ok;
}

// This projection reads the same owner getters and preserves the native float
// assignment order. In particular rendering uses OLD SteeringAngle, while
// UpdateSuspension computes the NEW angle only afterwards. SetRollAngle's
// restored render quaternion is overwritten; it does not write RollAngle.
bool USWheelSubBody::PredictColdAirWheelPreparation(const Speed::FPreparedNativeOwnerBinding& binding,
    int32 index,float restoredLastDisplacement,uint8 restoredJump,uint8 restoredGroundFrames,float delta,
    Speed::FNativePrepareGTFields& expected,Speed::Analytic::Certified::FDistanceBudget& budget,FString& reason) const
{
    expected={};reason.Reset();
    if(restoredJump!=0||!PredictColdAirSuspensionPreparation(binding,index,restoredLastDisplacement,delta,expected,budget,reason))
    {expected={};if(reason.IsEmpty())reason=TEXT("Cold wheel projection excludes contact-lock reset by a jumping wheel");return false;}
    if(!WheelComponent||!FMath::IsFinite(SteeringAngle)||!FMath::IsFinite(RollAngle))
    {expected={};reason=TEXT("Cold wheel render/control inputs unavailable");return false;}
    const FVector carUp=ParentComponent->GetPhysUpVector();
    const FVector carForward=ParentComponent->GetPhysForwardVector();
    const FVector carRight=ParentComponent->GetPhysRightVector();
    const float maxSpeed=ParentComponent->GetPhysMaxSpeed();
    const float forwardSpeed=ParentComponent->GetPhysForwardSpeed();
    const float wheelRadius=Radius();
    if(carUp.ContainsNaN()||carForward.ContainsNaN()||carRight.ContainsNaN()||
        !FMath::IsFinite(maxSpeed)||maxSpeed<=0||!FMath::IsFinite(forwardSpeed))
    {expected={};reason=TEXT("Cold wheel owner getters are outside finite projection domain");return false;}
    const FQuat steerQuat(carUp,SteeringAngle);
    const FVector forwardAxis=steerQuat.RotateVector(carForward).GetSafeNormal();
    const FVector rightAxis=FVector::CrossProduct(carUp,forwardAxis).GetSafeNormal();
    const float omega=forwardSpeed/FMath::Max(wheelRadius,KINDA_SMALL_NUMBER);
    float roll=RollAngle;
    roll+=omega*delta;
    roll=FMath::Fmod(roll,2.f*PI);
    const FTransform chassis(ParentComponent->GetPhysRotation(),ParentComponent->GetPhysLocation());
    const FVector position=chassis.TransformPosition(GetLocalOffset()+restoredLastDisplacement*FVector::UpVector);
    const FQuat renderSteer(carUp,SteeringAngle),renderRoll(rightAxis,roll);
    float newSteering=0.0f;
    float steerInput=0.0;
    steerInput=WheelComponent->GetPhysSteeringInput();
    if(IsSteeringEnabled())
    {
        float speed=ParentComponent->GetPhysCOMVelocity().Size();
        float normSpeed=FMath::Clamp(speed/ParentComponent->GetPhysMaxSpeed(),0.f,1.f);
        float steerFactor=1.0f-0.85f*normSpeed;
        if(speed<300.f)steerFactor*=1.2f;
        newSteering=FMath::DegreesToRadians(MaxSteeringAngle()*steerInput*steerFactor);
    }
    if(!FMath::IsFinite(omega)||!FMath::IsFinite(roll)||!FMath::IsFinite(newSteering)||
        forwardAxis.ContainsNaN()||rightAxis.ContainsNaN()||position.ContainsNaN()||renderSteer.ContainsNaN()||renderRoll.ContainsNaN())
    {expected={};reason=TEXT("Cold wheel projection output is not finite");return false;}
    const FString k=FString::Printf(TEXT("car.wheel[%d].native"),index);
    bool ok=expected.Scalar(k+TEXT(".bIsJumping"),uint8(0),budget);
    ok=expected.Scalar(k+TEXT(".ConsecutiveGroundFrames"),FMath::Min<uint8>(restoredGroundFrames,31),budget)&&ok;
    ok=expected.Float(k+TEXT(".Omega"),omega,budget)&&ok;
    ok=expected.Float(k+TEXT(".RollAngle"),roll,budget)&&ok;
    ok=expected.Float(k+TEXT(".SteeringAngle"),newSteering,budget)&&ok;
    ok=expected.Vector(k+TEXT(".UpAxis"),carUp,budget)&&ok;
    ok=expected.Vector(k+TEXT(".ForwardAxis"),forwardAxis,budget)&&ok;
    ok=expected.Vector(k+TEXT(".RightAxis"),rightAxis,budget)&&ok;
    ok=expected.Vector(k+TEXT(".RenderData.WorldPosition"),position,budget)&&ok;
    ok=expected.Vector(k+TEXT(".RenderData.UpAxis"),carUp,budget)&&ok;
    ok=expected.Vector(k+TEXT(".RenderData.ForwardAxis"),forwardAxis,budget)&&ok;
    ok=expected.Vector(k+TEXT(".RenderData.RightAxis"),rightAxis,budget)&&ok;
    ok=expected.Quat(k+TEXT(".render_steer"),renderSteer,budget)&&ok;
    ok=expected.Quat(k+TEXT(".render_roll"),renderRoll,budget)&&ok;
    if(!ok){expected={};reason=TEXT("Cold wheel projection budget exhausted");}return ok;
}
