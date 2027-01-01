// Fill out your copyright notice in the Description page of Project Settings.


#include "SphereSubBody.h"
#include "IAmSpeed/SubBodies/Common/SweepTOISelection.h"
#include "CarBallContactImpulse.h"
#include "IAmSpeed/World/Collision/WorldStaticSphereGTInspection.h"
#include "IAmSpeed/World/Collision/NativePostPrepareInitialPositionValues.h"
#include "IAmSpeed/World/Collision/NativeInitialHitCache.h"
#include "IAmSpeed/World/Collision/NativePrepareGTInspection.h"
#include <stdexcept>
#include "IAmSpeed/World/Collision/PreparedPhysicalExecution.h"
#include "IAmSpeed/World/Collision/PreparedNativeWheelProbe.h"
#include "IAmSpeed/World/Collision/PreparedSphereRsTrajectoryCapture.h"
#include "IAmSpeed/World/Collision/SphereStaticResponsePoint.h"
#include "Engine/World.h"
#include "PrimitiveViewRelevance.h"
#include "PrimitiveSceneProxy.h"
#include "SceneManagement.h"
#include "SceneView.h"
#include "IAmSpeed/World/Analytic/StaticWorldQueryAudit.h"
#include "IAmSpeed/World/Collision/StaticCollisionWorld.h"
#include "Misc/ScopeExit.h"
#if PLATFORM_WINDOWS && defined(_MSC_VER) && defined(_M_X64)
#include <immintrin.h>
#endif
#include "BoxSubBody.h"
#include "SWheelSubBody.h"
#include "IAmSpeed/Base/SpeedConstant.h"
#include "IAmSpeed/Components/ISpeedComponent.h"
#include "IAmSpeed/World/Subsystem/SpeedWorldSubsystem.h"
#include "Configs/SubBodyConfig.h"
#include "PhysicsEngine/BodySetup.h"
#include "HAL/IConsoleManager.h"
#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#endif

DEFINE_LOG_CATEGORY(SphereSubBodyLog);

static TAutoConsoleVariable<int32> CVarIAmSpeedAerialShotSpinCapCompensation(
    TEXT("p.IAmSpeed.Collision.AerialShotSpinCapCompensation"), 0,
    TEXT("1: re-solve the Aerial car/ball impulse for zero slip after the angular speed limits.\n")
    TEXT("0 (default): keep the coupled impulse; the angular limits are only applied afterwards.\n")
    TEXT("2: like 1, faded out before the friction limit.\n")
    TEXT("Startup-only: server and clients must use the same value."),
    ECVF_ReadOnly);

static TAutoConsoleVariable<float> CVarCarBallContactGapCm(
    TEXT("p.IAmSpeed.Collision.CarBallContactGapCm"), 0.0f,
    TEXT("Distance in cm at which the ball meets a car hitbox. 0 (default): the surfaces touch. Startup-only."),
    ECVF_ReadOnly);

static TAutoConsoleVariable<float> CVarCarBallContactGapTickShare(
    TEXT("p.IAmSpeed.Collision.CarBallContactGapTickShare"), 0.5f,
    TEXT("Share of one 120 Hz step of closing motion taken off CarBallContactGapCm. 0: same gap at every speed. Startup-only."),
    ECVF_ReadOnly);

static TAutoConsoleVariable<int32> CVarCarBallContactGapRoofOnly(
    TEXT("p.IAmSpeed.Collision.CarBallContactGapRoofOnly"), 0,
    TEXT("1: CarBallContactGapCm acts in full within 20 degrees of the hitbox roof normal and fades to 0 at 35 degrees. 2: as 1, and fades to 0 while the car rises along its up axis at 100 to 280 cm/s (jump). 0 (default): on every face. Startup-only."),
    ECVF_ReadOnly);

static TAutoConsoleVariable<float> CVarCarBallContactGapEdgeRounding(
    TEXT("p.IAmSpeed.Collision.CarBallContactGapEdgeRounding"), 0.0f,
    TEXT("Radius in cm of the edges of the hitbox where CarBallContactGapCm is measured: past an edge the ball comes closer to the sharp box before it touches, as with a box whose edges are rounded. Nothing changes on a flat face. 0 (default): sharp edges. Startup-only."),
    ECVF_ReadOnly);

static float RoundedGap(const float Gap, const FVector& Normal, const FQuat& BoxRotation)
{
    const float Rounding = FMath::Clamp(CVarCarBallContactGapEdgeRounding.GetValueOnAnyThread(), 0.0f, 5.0f);
    return Rounding > 0.0f ? FMath::Max(0.0f, Gap - float(Speed::CarBallContact::RoundedEdgeLoss(Normal, BoxRotation, Rounding))) : Gap;
}

float Speed::CarBallContact::ContactGapCm(const SSphere& Sphere, const SBox& Box, const ISpeedComponent* BoxOwner, const bool bKeepLeaving)
{
    // Both flags are set only by the ball and by a car hitbox.
    if (!Sphere.bProductionNonpenetratingBoxContacts || !Box.bProductionNonpenetratingSphereContacts) return 0.0f;
    float Gap = FMath::Clamp(CVarCarBallContactGapCm.GetValueOnAnyThread(), 0.0f, 5.0f);
    if (Gap <= 0.0f) return 0.0f;
    // A ball that already is inside the gap touches where it is: no overlap, so nothing pushes it out.
    FVector Surface = Box.WorldCenter;
    const float Separation = Box.SphereOBBSeparation(Box.Rot, Box.WorldCenter, Sphere.Center, Sphere.Radius, &Surface, true);
    const FVector Normal = (Sphere.Center - Surface).GetSafeNormal();
    const int32 RoofOnly = CVarCarBallContactGapRoofOnly.GetValueOnAnyThread();
    const FVector Up = Box.Rot.GetUpVector();
    Gap = RoundedGap(Gap, Normal, Box.Rot);
    if (Gap <= 0.0f) return 0.0f;
    if (RoofOnly != 0)
    {
        Gap *= float(RoofShare(Normal, Up));
        if (Gap <= 0.0f) return 0.0f;
    }
    const float Share = FMath::Clamp(CVarCarBallContactGapTickShare.GetValueOnAnyThread(), 0.0f, 1.0f);
    const FVector Turning = FVector::CrossProduct(Box.AngVel, Surface - Box.WorldCenter);
    const auto ClosingAt = [&](const FVector& BoxVelocity) { return float(FVector::DotProduct(BoxVelocity + Turning - Sphere.Vel, Normal)); };
    const auto GapAt = [&](const FVector& BoxVelocity)
    {
        const float Rising = RoofOnly == 2 ? float(NotRisingShare(BoxVelocity, Up)) : 1.0f;
        return FMath::Max(0.0f, Gap * Rising - FMath::Max(0.0f, ClosingAt(BoxVelocity)) * Share / 120.0f);
    };
    const float ClosingNow = ClosingAt(Box.Vel);
    if (!bKeepLeaving && ClosingNow < 0.0f) return 0.0f;
    float Reach = GapAt(Box.Vel);
    double Age = 0.0;
    const FVector Gain = BoxOwner ? BoxOwner->GetSpeedGainOfStep(Age) : FVector::ZeroVector;
    if (!Gain.IsZero())
    {
        const double Unseen = BoxOwner->GetUnseenShareOfGain(Separation + ClosingNow * Age);
        Reach += float(Unseen) * (GapAt(Box.Vel - Gain) - Reach);
    }
    return FMath::Clamp(Separation, 0.0f, Reach);
}

static TAutoConsoleVariable<int32> CVarCarBallContactStepMean(
    TEXT("p.IAmSpeed.Collision.CarBallContactStepMean"), 0,
    TEXT("1: solve a ball-hitbox hit away from the roof at the mean pose of an engine that detects it once per 120 Hz step, half a step after the surfaces are 1.9 cm apart. The bodies stay where they touch. 2: as 1, only for a hitbox whose wheels stand on the ground. 0 (default): at the touching pose. Startup-only."),
    ECVF_ReadOnly);

bool Speed::CarBallContact::ReadTurnAhead(const SKinematic& Box, const ISpeedComponent* BoxOwner, const FVector& Point, const FVector& NormalBoxToSphere, SKinematic& Out)
{
    const FVector Turn = BoxOwner ? BoxOwner->GetTurnAheadOfSphereHit() : FVector::ZeroVector;
    if (Turn.IsZero() || Turn.ContainsNaN()) return false;
    Out = Box;
    Out.Velocity += TurnAheadAtPoint(Turn, Point - BoxOwner->GetPhysCOM(), NormalBoxToSphere); // a box may stand away from the centre its owner turns around
    return true;
}

Speed::CarBallContact::FStepMeanHit Speed::CarBallContact::StepMeanHit(const SSphere& Sphere, const FVector& SphereSpin, const SBox& Box, const ISpeedComponent* BoxOwner)
{
    FStepMeanHit Out;
    if (CVarCarBallContactStepMean.GetValueOnAnyThread() == 0 ||
        !Sphere.bProductionNonpenetratingBoxContacts || !Box.bProductionNonpenetratingSphereContacts) return Out;
    constexpr double Step = 1.0 / 120.0, Detection = 1.9;
    const FVector Relative = Sphere.Vel - Box.Vel;
    const auto Separation = [&](const double Time, FVector& Surface)
    {
        return double(Box.SphereOBBSeparation(Box.Rot, Box.WorldCenter, Sphere.Center + Relative * Time, Sphere.Radius, &Surface, true));
    };
    const auto Closing = [&](const double Time)
    {
        FVector Surface = Box.WorldCenter;
        Separation(Time, Surface);
        return -FVector::DotProduct(Relative, (Sphere.Center + Relative * Time - Surface).GetSafeNormal());
    };
    FVector Surface = Box.WorldCenter;
    Separation(0.0, Surface);
    double Share = 1.0 - RoofShare((Sphere.Center - Surface).GetSafeNormal(), Box.Rot.GetUpVector());
    if (CVarCarBallContactStepMean.GetValueOnAnyThread() == 2) Share *= BoxOwner ? BoxOwner->GetStaticWheelSupportShare() : 0.0;
    if (Share <= 0.0 || Closing(0.0) <= 0.0) return Out;
    // The distance to a box is convex along a straight line, so both searches have one crossing.
    double Early = -Step, Late = 0.0;
    if (Separation(Early, Surface) > Detection)
    {
        for (int32 I = 0; I < 40; ++I)
        {
            const double Middle = 0.5 * (Early + Late);
            (Separation(Middle, Surface) > Detection ? Early : Late) = Middle;
        }
    }
    double Time = Early + 0.5 * Step;
    if (Time > 0.0)
    {
        // A grazing ball stops closing before the half step: stay in the first half of what is left.
        double Near = 0.0, Far = Step;
        if (Closing(Far) <= 0.0)
        {
            for (int32 I = 0; I < 40; ++I)
            {
                const double Middle = 0.5 * (Near + Far);
                (Closing(Middle) > 0.0 ? Near : Far) = Middle;
            }
            Time = FMath::Min(Time, 0.5 * Near);
        }
    }
    Out.Shift = Relative * (Time * Share);
    Separation(Time * Share, Surface);
    const FVector Center = Sphere.Center + Out.Shift;
    Out.Point = Surface;
    Out.Normal = (Center - Surface).GetSafeNormal();
    const FVector SphereAt = Sphere.Vel + FVector::CrossProduct(SphereSpin, Surface - Center);
    const FVector BoxAt = Box.Vel + FVector::CrossProduct(Box.AngVel, Surface - Box.WorldCenter);
    Out.bActive = !Out.Normal.IsNearlyZero() && FVector::DotProduct(SphereAt - BoxAt, Out.Normal) < 0.0;
    return Out;
}

bool Speed::CarBallContact::IsSpinCapCompensationEnabled()
{
    return CVarIAmSpeedAerialShotSpinCapCompensation.GetValueOnAnyThread() != 0;
}

double Speed::CarBallContact::SpinCapConeFadeShare()
{
    return CVarIAmSpeedAerialShotSpinCapCompensation.GetValueOnAnyThread() == 2 ? 0.5 : 0.0;
}

static TAutoConsoleVariable<int32> CVarIAmSpeedAerialShotCorrectionFade(
    TEXT("p.IAmSpeed.Collision.AerialShotCorrectionFade"), 1,
    TEXT("0: the Aerial car/ball correction starts at once at 200 cm/s and stops at once at the sticking limit.\n")
    TEXT("1 (default): it fades in and out there, and where the spin compensation starts.\n")
    TEXT("Startup-only: server and clients must use the same value."),
    ECVF_ReadOnly);

bool Speed::CarBallContact::IsAerialShotCorrectionFadeEnabled()
{
    return CVarIAmSpeedAerialShotCorrectionFade.GetValueOnAnyThread() != 0;
}

static TAutoConsoleVariable<int32> CVarIAmSpeedAerialShotSlipFriction(
    TEXT("p.IAmSpeed.Collision.AerialShotSlipFriction"), 0,
    TEXT("0 (default): Aerial car/ball friction acts in the whole contact plane, with the spin compensation and the correction.\n")
    TEXT("1: it acts only along the initial slip direction, as in Rocket League; no spin compensation, no correction.\n")
    TEXT("Startup-only: server and clients must use the same value."),
    ECVF_ReadOnly);

bool Speed::CarBallContact::IsAerialShotSlipFrictionEnabled()
{
    return CVarIAmSpeedAerialShotSlipFriction.GetValueOnAnyThread() != 0;
}

static TAutoConsoleVariable<int32> CVarCarBallContactSlipFriction(
    TEXT("p.IAmSpeed.Collision.CarBallContactSlipFriction"), 0,
    TEXT("Friction of a ball-hitbox hit. 0 (default): in the whole contact plane, with the correction. 1: only along the slip before the hit, solved together with the normal; fades out under 300 cm/s of slip. 2: as 1, only for a hitbox whose wheels stand on the ground, and away from its roof. Startup-only."),
    ECVF_ReadOnly);

double Speed::CarBallContact::SlipFrictionShare(const FVector& NormalBoxToSphere, const FVector& BoxUp, const ISpeedComponent* BoxOwner)
{
    const int32 Mode = CVarCarBallContactSlipFriction.GetValueOnAnyThread();
    if (Mode != 2) return Mode == 1 ? 1.0 : 0.0;
    return BoxOwner ? (1.0 - RoofShare(NormalBoxToSphere, BoxUp)) * BoxOwner->GetStaticWheelSupportShare() : 0.0;
}

namespace
{
	TAutoConsoleVariable<int32> CVarIAmSpeedSphereWorldProjection(
		TEXT("p.IAmSpeed.Collision.SphereWorldProjection"), 1,
		TEXT("Enforces positional sphere/world-static non-penetration."));
	TAutoConsoleVariable<int32> CVarIAmSpeedSphereSolidEdges(
		TEXT("p.IAmSpeed.Collision.SphereSolidEdges"), 0,
		TEXT("1: a main sphere also touches the edges and corners of static faces marked as a solid. ")
		TEXT("0: it touches only their flat part, and sinks in when it arrives in front of an edge. ")
		TEXT("Acts only with the strict SurfaceAnalytic backend (p.IAmSpeed.StaticCollision.Backend 2); the hybrid backend ignores it. ")
		TEXT("Must match on every simulating peer."),
		ECVF_Default);
	TAutoConsoleVariable<int32> CVarIAmSpeedSphereCurvedProjectionKeepsVelocity(
		TEXT("p.IAmSpeed.Collision.SphereCurvedProjectionKeepsVelocity"), 1,
		TEXT("1: on a curved static surface, the sphere projection corrects only the position. ")
		TEXT("The next swept contact owns the velocity change, with its restitution. ")
		TEXT("0: the projection also removes the inward velocity. Must match on every simulating peer."),
		ECVF_Default);
	TAutoConsoleVariable<int32> CVarIAmSpeedSphereSettlesOnResolvedContact(
		TEXT("p.IAmSpeed.Collision.SphereSettlesOnResolvedContact"), 0,
		TEXT("A box resolves its contact with a sphere. 0 (default): the sphere is then placed on its own next contact, which can be later in the step.\n")
		TEXT("1: it is placed on the contact that was resolved. Startup-only: server and clients must use the same value."),
		ECVF_ReadOnly);
	TAutoConsoleVariable<int32> CVarIAmSpeedSphereBoxProjection(
		TEXT("p.IAmSpeed.Collision.SphereBoxProjection"), 1,
		TEXT("Enforces positional sphere/box non-penetration."));
    bool IAmSpeedSphereBoxImpulseDebugEnabled()
    {
        const IConsoleVariable* DebugCVar =
            IConsoleManager::Get().FindConsoleVariable(TEXT("p.IAmSpeed.Collision.DebugSphereBoxImpulse"));
        return DebugCVar && DebugCVar->GetInt() != 0;
    }

    bool IAmSpeedUnilateralRollingPairsEnabled()
    {
        return USpeedWorldSubsystem::AreUnilateralRollingPairsEnabled();
    }

    FVector IAmSpeedSphereStaticResponsePoint(
        const FVector& SphereCenter, const float Radius, const SHitResult& Hit,
        const float StaticContactOffsetCm = 0.0f)
    {
        return Speed::SphereStaticResponse::Point(SphereCenter, Radius,
            Hit.ImpactPoint, Hit.ImpactNormal, Hit.SurfaceId,
            Hit.bSurfaceNormalMayVary, Hit.bStartPenetrating, StaticContactOffsetCm);
    }

    FVector IAmSpeedSphereVelocityAtPointFromKS(const SKinematic& KS, const FVector& Point)
    {
        return KS.Velocity + FVector::CrossProduct(KS.AngularVelocity, Point - KS.Location);
    }
}

bool USphereSubBody::HasWorldStaticGTInspectionOwner(const ISpeedComponent& owner) const
{
    if(IsInGameThread())return GetClass()==USphereSubBody::StaticClass()&&GetParentComponent()==&owner;
    const auto* b=Speed::PreparationPrefix::FindCurrentPrivateSourceObservation(&owner);
    return b&&b->Bodies.Num()==1&&b->Bodies[0].Body==this&&b->Bodies[0].Class==USphereSubBody::StaticClass()&&GetParentComponent()==&owner;
}

bool USphereSubBody::ReadWorldStaticShapeForGTInspection(const ISpeedComponent& owner,
    Speed::FWorldStaticSphereGTInspection& out,FString& reason) const
{
    out={};reason.Reset();
    // No worker-side Cast/weak lookup and no fabricated CCD/Step scope. A GT
    // diagnostic remains independent of the physical execution capability.
    if(!IsInGameThread()||GetParentComponent()!=&owner||!GetWorld()||GetWorld()->bIsTearingDown)
    {reason=TEXT("Actual sphere GT member/parent/World unavailable");return false;}
    if(!HasWorldStaticGTInspectionOwner(owner))
    {reason=TEXT("Actual sphere inspection private owner link is not qualified");return false;}
    auto capture=[&](Speed::FWorldStaticSphereGTInspection& v)
    {
        v.PhysicalRadius=GetRadius();v.StaticContactOffset=GetWorldStaticContactOffsetCm();
        v.VirtualMargin=CollisionMargin();v.SupportRadius=GetWorldStaticSupportRadius();
        const auto shape=GetWorldStaticCollisionShape();if(!shape.IsSphere())return false;
        v.ActualQueryRadius=shape.GetSphereRadius();
        v.BodyState=GetKinematicState();v.OwnerState=owner.GetKinematicState();
        v.LocalOffset=GetLocalOffset();v.LocalRotation=GetLocalRotation();
        v.OwnerFrame=owner.NumFrame();v.OwnerFrozen=owner.IsFrozen();
        v.NoInitialContactCaches=Speed::IsEmptyNativeInitialHit(CurrentHit)&&Speed::IsEmptyNativeInitialHit(FutureHit)&&
            Speed::IsEmptyNativeInitialHit(GroundHit)&&Speed::IsEmptyNativeInitialHit(BoxHit)&&
            Speed::IsEmptyNativeInitialHit(SphereHit)&&Speed::IsEmptyNativeInitialHit(WheelHit);
        // Pointer membership is tested BEFORE dereferencing an exclusion.
        // The closed GT caller pins and reauthenticates this complete current
        // owner/body census. No stale external contact is looked up here.
        if(AlwaysIgnoredComponents.Num()!=1||AlwaysIgnoredComponents[0]!=this)return false;
        for(const auto* ignored:IgnoredComponents)if(ignored!=this)return false;
        FCollisionQueryParams trace=BuildTraceParams();v.IgnoreBlocks=trace.bIgnoreBlocks;
        const auto& sources=trace.GetIgnoredSourceObjects();v.IgnoredSourceObjectIds.Append(sources.GetData(),sources.Num());
        const auto& components=trace.GetIgnoredComponents();v.IgnoredComponentIds.Append(components.GetData(),components.Num());
        v.TraceChannel=uint8(USSubBody::GetCollisionChannel());v.BlockingObjectTypes=0;
        const auto& response=USSubBody::GetResponseParams();
        for(int32 channel=0;channel<UE_ARRAY_COUNT(FCollisionResponseContainer::EnumArray);++channel)
            if(response.CollisionResponse.GetResponse(ECollisionChannel(channel))==ECR_Block)v.BlockingObjectTypes|=uint64(1)<<channel;
        auto finite=[](const Speed::FKinematicState& s)
        {return !s.Location.ContainsNaN()&&!s.Velocity.ContainsNaN()&&!s.Acceleration.ContainsNaN()&&!s.Rotation.ContainsNaN()&&!s.AngularVelocity.ContainsNaN()&&!s.AngularAcceleration.ContainsNaN();};
        return FMath::IsFinite(v.PhysicalRadius)&&v.PhysicalRadius>0&&FMath::IsFinite(v.StaticContactOffset)&&v.StaticContactOffset>=0&&
            FMath::IsFinite(v.SupportRadius)&&v.SupportRadius>0&&FMath::IsFinite(v.ActualQueryRadius)&&v.ActualQueryRadius>0&&
            Speed::PreparedExecution::IsSupportedSphereResponseMargin(v.VirtualMargin)&&finite(v.BodyState)&&finite(v.OwnerState)&&
            !v.LocalOffset.ContainsNaN()&&!v.LocalRotation.ContainsNaN();
    };
    Speed::FWorldStaticSphereGTInspection a,b;
    if(!capture(a)||!HasWorldStaticGTInspectionOwner(owner)||!capture(b)||!HasWorldStaticGTInspectionOwner(owner)||
        a.ExactInitialOperationBits()!=b.ExactInitialOperationBits())
    {reason=TEXT("Actual sphere static shape/margin/state changed or unsupported during GT reread");return false;}
    out=MoveTemp(a);return true;
}

bool USphereSubBody::ReadCanonicalPreparationSphereValues(const Speed::FPreparedNativeOwnerBinding& binding,
    Speed::FNativePrepareGTFields& out,Speed::Analytic::Certified::FDistanceBudget& budget,FString& reason) const
{
    out={};reason.Reset();
    if(!binding.NativeObject||!binding.Adapter||
        !Speed::MatchesNativePrepareGTBinding(*binding.NativeObject,*binding.Adapter,binding)||
        binding.Bodies.Num()!=1||binding.Bodies[0].Body!=this||binding.Bodies[0].Index!=0||
        !binding.Bodies[0].Class||GetParentComponent()!=binding.Adapter||!HasWorldStaticGTInspectionOwner(*binding.Adapter))
    {reason=TEXT("Sphere preparation values require the exact retained native owner/body link");return false;}
    if(IsInGameThread()&&(GetClass()!=binding.Bodies[0].Class||!binding.Bodies[0].Object.HasSameIndexAndSerialNumber(FWeakObjectPtr(this))))return false;
    bool ok=true;const auto scalar=[&](const TCHAR* n,auto v){ok=out.Scalar(FString(TEXT("sphere."))+n,v,budget)&&ok;};
    scalar(TEXT("radius"),GetRadius());scalar(TEXT("static_offset"),GetWorldStaticContactOffsetCm());
    scalar(TEXT("virtual_margin"),CollisionMargin());scalar(TEXT("support_radius"),GetWorldStaticSupportRadius());
    const auto shape=GetWorldStaticCollisionShape();if(!shape.IsSphere())return false;
    scalar(TEXT("query_radius"),shape.GetSphereRadius());
    ok=out.Vector(TEXT("sphere.local_offset"),GetLocalOffset(),budget)&&ok;
    ok=out.Quat(TEXT("sphere.local_rotation"),GetLocalRotation(),budget)&&ok;
    ok=out.Kinematic(TEXT("sphere.state"),GetKinematicState(),budget)&&ok;
    ok=out.Hit(TEXT("sphere.current_hit"),CurrentHit,budget)&&ok;
    ok=out.Hit(TEXT("sphere.future_hit"),FutureHit,budget)&&ok;
    ok=out.Hit(TEXT("sphere.ground_hit"),GroundHit,budget)&&ok;
    ok=out.Hit(TEXT("sphere.box_hit"),BoxHit,budget)&&ok;
    ok=out.Hit(TEXT("sphere.sphere_hit"),SphereHit,budget)&&ok;
    ok=out.Hit(TEXT("sphere.wheel_hit"),WheelHit,budget)&&ok;
    scalar(TEXT("all_caches_empty"),Speed::IsEmptyNativeInitialHit(CurrentHit)&&Speed::IsEmptyNativeInitialHit(FutureHit)&&
        Speed::IsEmptyNativeInitialHit(GroundHit)&&Speed::IsEmptyNativeInitialHit(BoxHit)&&Speed::IsEmptyNativeInitialHit(SphereHit)&&Speed::IsEmptyNativeInitialHit(WheelHit));
    if(!ok){out={};reason=TEXT("Sphere preparation values budget exhausted");}return ok;
}
bool USphereSubBody::ReadPostPrepareInitialPositionValues(const Speed::FPreparedNativeOwnerBinding& binding,
    Speed::PreparationPrefix::FPostPrepareInitialPositionSphereValues& out,
    Speed::Analytic::Certified::FDistanceBudget& budget,FString& reason) const
{
    using namespace Speed::PreparationPrefix;
    out={};reason.Reset();
    const auto fail=[&](const TCHAR* why){out={};reason=why;return false;};
    const auto context=[&](FContext& actual)
    {
        return !IsInGameThread()&&binding.Adapter&&
            (ReadInitialPositionObservationContext(binding.Adapter,this,actual)||
             ReadInitialPositionMutationContext(binding.Adapter,this,actual));
    };
    const auto associated=[&]()
    {
        return binding.NativeObject&&binding.Adapter&&
            Speed::MatchesNativePrepareGTBinding(*binding.NativeObject,*binding.Adapter,binding)&&
            binding.Bodies.Num()==1&&binding.Bodies[0].Body==this&&binding.Bodies[0].Index==0&&
            binding.Bodies[0].Class&&GetParentComponent()==binding.Adapter&&
            HasWorldStaticGTInspectionOwner(*binding.Adapter);
    };
    FContext before;
    // No virtual shape getter precedes authentic current scope and private Move.
    if(!context(before)||!associated())return fail(TEXT("Position sphere requires the actual new-purpose member context/private owner link"));
    const auto capture=[&](FPostPrepareInitialPositionSphereValues& v)
    {
        if(!context(v.Context)||!associated())return false;
        const auto& owner=*binding.Adapter;
        v.Binding=&binding;v.Body=this;
        auto& s=v.Shape;
        s.PhysicalRadius=GetRadius();s.StaticContactOffset=GetWorldStaticContactOffsetCm();
        s.VirtualMargin=CollisionMargin();s.SupportRadius=GetWorldStaticSupportRadius();
        const auto shape=GetWorldStaticCollisionShape();if(!shape.IsSphere())return false;
        s.ActualQueryRadius=shape.GetSphereRadius();
        v.BodyStorage=&USSubBody::GetKinematicState();v.OwnerStorage=&owner.GetKinematicState();
        s.BodyState=*v.BodyStorage;s.OwnerState=*v.OwnerStorage;
        s.LocalOffset=GetLocalOffset();s.LocalRotation=GetLocalRotation();
        s.OwnerFrame=owner.NumFrame();s.OwnerFrozen=owner.IsFrozen();
        if(!Speed::PreparedExecution::JoinCanonicalPreparedFrameClock(v.Context.Frame,owner.NumFrame(),v.Clock))return false;
        v.OwnerFrameStorage=&owner.GetKinematicStateForFrame(owner.NumFrame());
        v.OwnerCenterOfMassLocal=owner.GetPhysCenterOfMassLocal();
        v.OwnerPrescribed=owner.IsPrescribedMotion();v.OwnerSleeping=owner.IsPhysicsSleeping();
        v.ConstraintsEmpty=owner.GetPhysicalConstraints().IsEmpty();
        v.StaticWorld=owner.GetStaticCollisionWorldForFrame();
        v.StaticSupportFrameHorizon=owner.GetStaticSupportFrameHorizon();
        s.NoInitialContactCaches=Speed::IsEmptyNativeInitialHit(CurrentHit)&&Speed::IsEmptyNativeInitialHit(FutureHit)&&
            Speed::IsEmptyNativeInitialHit(GroundHit)&&Speed::IsEmptyNativeInitialHit(BoxHit)&&
            Speed::IsEmptyNativeInitialHit(SphereHit)&&Speed::IsEmptyNativeInitialHit(WheelHit);
        if(AlwaysIgnoredComponents.Num()!=1||AlwaysIgnoredComponents[0]!=this)return false;
        for(const auto* ignored:IgnoredComponents)if(!budget.Consume()||ignored!=this)return false;
        const FCollisionQueryParams trace=BuildTraceParams();s.IgnoreBlocks=trace.bIgnoreBlocks;
        const auto& sources=trace.GetIgnoredSourceObjects();
        for(int32 i=0;i<sources.Num();++i)if(!budget.Consume())return false;
        s.IgnoredSourceObjectIds.Append(sources.GetData(),sources.Num());
        const auto& components=trace.GetIgnoredComponents();
        for(int32 i=0;i<components.Num();++i)if(!budget.Consume())return false;
        s.IgnoredComponentIds.Append(components.GetData(),components.Num());
        s.TraceChannel=uint8(USSubBody::GetCollisionChannel());
        const auto& response=USSubBody::GetResponseParams();
        for(int32 channel=0;channel<UE_ARRAY_COUNT(FCollisionResponseContainer::EnumArray);++channel)
        {
            const auto value=response.CollisionResponse.GetResponse(ECollisionChannel(channel));
            if(!v.ExactFields.Scalar(FString::Printf(TEXT("position.response[%d]"),channel),value,budget))return false;
            if(value==ECR_Block)s.BlockingObjectTypes|=uint64(1)<<channel;
        }
        // Capture the actual trace's physical flags/mask and exclusion lists;
        // profiling/diagnostic tags grant no geometry or collision semantics.
        const auto scalar=[&](const TCHAR* name,auto value){return v.ExactFields.Scalar(FString(TEXT("position."))+name,value,budget);};
        if(!scalar(TEXT("trace_complex"),trace.bTraceComplex)||!scalar(TEXT("find_initial_overlaps"),trace.bFindInitialOverlaps)||
            !scalar(TEXT("return_face_index"),trace.bReturnFaceIndex)||!scalar(TEXT("return_physical_material"),trace.bReturnPhysicalMaterial)||
            !scalar(TEXT("ignore_blocks"),trace.bIgnoreBlocks)||!scalar(TEXT("ignore_touches"),trace.bIgnoreTouches)||
            !scalar(TEXT("skip_narrow_phase"),trace.bSkipNarrowPhase)||!scalar(TEXT("trace_into_subcomponents"),trace.bTraceIntoSubComponents)||
            !scalar(TEXT("replace_hit_with_subcomponents"),trace.bReplaceHitWithSubComponents)||
            !scalar(TEXT("mobility"),trace.MobilityType)||!scalar(TEXT("ignore_mask"),trace.IgnoreMask)||
            !scalar(TEXT("prescribed"),v.OwnerPrescribed)||!scalar(TEXT("sleeping"),v.OwnerSleeping)||
            !scalar(TEXT("constraints_empty"),v.ConstraintsEmpty)||!scalar(TEXT("static_horizon"),v.StaticSupportFrameHorizon)||
            !v.ExactFields.Vector(TEXT("position.com_local"),v.OwnerCenterOfMassLocal,budget)||
            !v.ExactFields.Kinematic(TEXT("position.owner_state"),s.OwnerState,budget))return false;
        Speed::FNativePrepareGTFields actualShape;
        if(!ReadCanonicalPreparationSphereValues(binding,actualShape,budget,reason)||
            !v.ExactFields.Append(actualShape,budget))return false;
        const auto finite=[](const Speed::FKinematicState& k)
        {return !k.Location.ContainsNaN()&&!k.Velocity.ContainsNaN()&&!k.Acceleration.ContainsNaN()&&!k.Rotation.ContainsNaN()&&!k.AngularVelocity.ContainsNaN()&&!k.AngularAcceleration.ContainsNaN();};
        return FMath::IsFinite(s.PhysicalRadius)&&s.PhysicalRadius>0&&FMath::IsFinite(s.StaticContactOffset)&&s.StaticContactOffset>=0&&
            FMath::IsFinite(s.SupportRadius)&&s.SupportRadius>0&&FMath::IsFinite(s.ActualQueryRadius)&&s.ActualQueryRadius>0&&
            Speed::PreparedExecution::IsSupportedSphereResponseMargin(s.VirtualMargin)&&finite(s.OwnerState)&&finite(s.BodyState)&&
            !s.LocalOffset.ContainsNaN()&&!s.LocalRotation.ContainsNaN()&&!v.OwnerCenterOfMassLocal.ContainsNaN()&&
            FMath::IsFinite(v.StaticSupportFrameHorizon)&&v.StaticSupportFrameHorizon>=0;
    };
    FPostPrepareInitialPositionSphereValues a,b;
    if(!capture(a)||!associated()||!capture(b)||!associated()||!a.HasSameContext(before)||!b.HasSameContext(before)||!a.SameValues(b))
        return fail(TEXT("Position sphere state/filter/private link/context changed or member capture refused"));
    FContext after;if(!context(after)||!a.HasSameContext(after))return fail(TEXT("Position sphere lost its actual context after reread"));
    out=MoveTemp(a);return true;
}

USphereSubBody::USphereSubBody(const FObjectInitializer& ObjectInitializer):
	Super(ObjectInitializer)
{
	SubBodyType = ESubBodyType::Sphere;
    SetRadius(32.0f);
    InvInertiaLocal = InitInvInertiaTensor();
    ShapeColor = FColor(255, 0, 0, 255);

    bUseEditorCompositing = true;
}

void USphereSubBody::Initialize(ISpeedComponent* InParentComponent)
{
	Super::Initialize(InParentComponent);
    if (ParentComponent)
    {
        SubBodyConfig Config = ParentComponent->GetSubBodyConfig(*this);
        if (Config.bValid)
        {
            SetRadius(FMath::Max(Config.Radius, KINDA_SMALL_NUMBER));
            InvInertiaLocal = InitInvInertiaTensor();
        }
        else
        {
            InvInertiaLocal = InitInvInertiaTensor();
        }
	}
}

void USphereSubBody::ResetForFrame(const float& Delta)
{
    Super::ResetForFrame(Delta);
    GroundHit = SHitResult();
    BoxHit = SHitResult();
    SphereHit = SHitResult();
	WheelHit = SHitResult();
}

bool USphereSubBody::IsSphereBoxProjectionEnabled()
{
	return CVarIAmSpeedSphereBoxProjection.GetValueOnAnyThread() != 0;
}

bool USphereSubBody::IsWorldStaticProjectionEnabled()
{
	return CVarIAmSpeedSphereWorldProjection.GetValueOnAnyThread() != 0;
}

bool USphereSubBody::UsesSolidEdges() const
{
	return CVarIAmSpeedSphereSolidEdges.GetValueOnAnyThread() != 0 &&
		IsMainSubBody() && !IsA<USWheelSubBody>();
}

void USphereSubBody::PostPhysicsUpdate()
{
    if (ProjectOutOfWorldStatic() && ParentComponent)
    {
        ParentComponent->UpdateSubBodiesKinematics();
    }
}

void USphereSubBody::AcceptHit()
{
    Super::AcceptHit();

    // A stadium is commonly one component containing several adjacent faces.
    // Ignoring that whole component after the first hit lets a sphere enter a
    // second face (notably in gutters) during the remaining part of the frame.
    // Static separation below makes the same face safe to query again.
    if (CurrentHit.Component.IsValid() &&
        CurrentHit.Component->GetCollisionObjectType() == ECC_WorldStatic &&
		IsWorldStaticProjectionEnabled())
    {
        IgnoredComponents.Remove(CurrentHit.Component.Get());
    }
}

//======================================================
// Sweep Methods
//======================================================

bool USphereSubBody::SweepTOI(const float& RemainingDelta, float& OutTOI)
{
    if (!ParentComponent)
    {
        return false;
    }

    float TOI_ground = RemainingDelta;
    float TOI_Box = RemainingDelta;
    float TOI_Sphere = RemainingDelta;
	float TOI_Wheel = RemainingDelta;
    FutureHit = SHitResult();

    SHitResult GroundHitresult;
	SHitResult BoxHitresult;
	SHitResult SphereHitresult;
	SHitResult WheelHitresult;
    bool bHitGround=false;
    if(Speed::PreparedExecution::Requested())
    {
        // Both protected virtual reads occur in the actual sphere member.
        // Ball's override uses its live movement margin, not Rc-Rp.
        const auto readTrace=[this]()
        {
            Speed::PreparedExecution::FNativeRsTraceValues out;const auto params=BuildTraceParams();
            out.TraceComplex=params.bTraceComplex;out.FindInitialOverlaps=params.bFindInitialOverlaps;
            out.ReturnFaceIndex=params.bReturnFaceIndex;out.ReturnPhysicalMaterial=params.bReturnPhysicalMaterial;
            out.IgnoreBlocks=params.bIgnoreBlocks;out.IgnoreTouches=params.bIgnoreTouches;
            out.SkipNarrowPhase=params.bSkipNarrowPhase;out.TraceIntoSubComponents=params.bTraceIntoSubComponents;
            out.ReplaceHitWithSubComponents=params.bReplaceHitWithSubComponents;
            out.IgnoreMask=uint64(params.IgnoreMask);out.Mobility=uint8(params.MobilityType);
            out.TraceChannel=uint8(GetCollisionChannel());
            for(int32 c=0;c<UE_ARRAY_COUNT(FCollisionResponseContainer::EnumArray);++c)
                out.Responses.Add(uint8(GetResponseParams().CollisionResponse.GetResponse(ECollisionChannel(c))));
            const auto& sources=params.GetIgnoredSourceObjects();out.IgnoredSourceObjects.Append(sources.GetData(),sources.Num());
            const auto& ignored=params.GetIgnoredComponents();out.IgnoredComponents.Append(ignored.GetData(),ignored.Num());return out;
        };
        const bool terminal=Speed::PreparedExecution::FSphereMemberSweepScope::IsTerminalRsCaptureRequested();
        Speed::PreparedExecution::FNativeRsTraceValues trace;if(terminal)trace=readTrace();
        Speed::PreparedExecution::FSphereMemberSweepScope memberScope(this,ParentComponent,CollisionMargin(),terminal?&trace:nullptr);
        try {bHitGround=SweepVsGround(GetWorld(),GroundHitresult,RemainingDelta,TOI_ground);}
        catch(const Speed::PreparedExecution::FTerminalRsCaptureStop& stop)
        {
            memberScope.CloseTerminalRsCapture(stop,CollisionMargin(),readTrace());throw;
        }
        memberScope.Finish(CollisionMargin(),bHitGround,GroundHitresult,TOI_ground);
    }
    else bHitGround=SweepVsGround(GetWorld(),GroundHitresult,RemainingDelta,TOI_ground);
	if (WorldStaticPenetrationDiagnostics.bEnabled && bHitGround &&
		GroundHitresult.bStartPenetrating && GroundHitresult.PenetrationDepth > 0.0f)
	{
		++WorldStaticPenetrationDiagnostics.SweepInitialOverlapSamples;
		if (GroundHitresult.PenetrationDepth >
			WorldStaticPenetrationDiagnostics.MaximumSweepInitialOverlapCm)
		{
			WorldStaticPenetrationDiagnostics.MaximumSweepInitialOverlapCm =
				GroundHitresult.PenetrationDepth;
			WorldStaticPenetrationDiagnostics.MaximumSweepInitialOverlapFrame =
				ParentComponent ? int32(ParentComponent->NumFrame()) : INDEX_NONE;
		}
	}
    bool bHitBox = SweepVsBoxes(GetWorld(), BoxHitresult, RemainingDelta, TOI_Box);
    bool bHitSphere = SweepVsSpheres(GetWorld(), SphereHitresult, RemainingDelta, TOI_Sphere);
	bool bHitWheel = SweepVsWheels(GetWorld(), WheelHitresult, RemainingDelta, TOI_Wheel);

    if (!bHitGround && !bHitBox && !bHitSphere && !bHitWheel)
        return false;

    OutTOI = RemainingDelta;
    bool bHasSelection = false;

    if (bHitGround && Speed::ShouldSelectSweepTOI(TOI_ground, OutTOI, bHasSelection))
    {
        OutTOI = TOI_ground;
		GroundHit = GroundHitresult;
        FutureHit = GroundHit;
        bHasSelection = true;
    }

    if (bHitBox && Speed::ShouldSelectSweepTOI(TOI_Box, OutTOI, bHasSelection))
    {
        OutTOI = TOI_Box;
		BoxHit = BoxHitresult;
        FutureHit = BoxHit;
        bHasSelection = true;
    }

    if (bHitSphere && Speed::ShouldSelectSweepTOI(TOI_Sphere, OutTOI, bHasSelection))
    {
        OutTOI = TOI_Sphere;
		SphereHit = SphereHitresult;
        FutureHit = SphereHit;
        bHasSelection = true;
    }

    if (bHitWheel && Speed::ShouldSelectSweepTOI(TOI_Wheel, OutTOI, bHasSelection))
    {
		OutTOI = TOI_Wheel;
        WheelHit = WheelHitresult;
        FutureHit = WheelHit;
        bHasSelection = true;
	}

    return bHasSelection;
}


//======================================================
// Hit resolution
//======================================================

void USphereSubBody::ResolveCurrentHitPrv(const float& delta, const float& SimTime)
{
    if(CurrentHit.FirstRsResponseData)
        Speed::PreparedExecution::RequireFirstRsResponseHit(this,CurrentHit,Speed::PreparedExecution::EFirstRsResponseCall::Resolve,delta,SimTime);
    if(CurrentHit.PreparedGroundEvidence)
        throw std::runtime_error("Prepared static response/constraint/advance consumer is not installed");
    if (!HasHit() || !ParentComponent)
    {
        return;
    }

    const bool bWorldStaticContact = CurrentHit.SurfaceId != 0 ||
        (CurrentHit.Component.IsValid() &&
         CurrentHit.Component->GetCollisionObjectType() == ECC_WorldStatic);
    if (bWorldStaticContact && Speed::SphereStaticResponse::UsesRadialPoint(
        CurrentHit.SurfaceId, CurrentHit.bSurfaceNormalMayVary, CurrentHit.bStartPenetrating,
        GetWorldStaticContactOffsetCm()))
    {
        RegisterContactAsConstraint(
            IAmSpeedSphereStaticResponsePoint(GetKinematicState().Location,
                GetRadius(), CurrentHit, GetWorldStaticContactOffsetCm()),
            CurrentHit.ImpactNormal, CurrentHit.Component.Get(), nullptr,
            CurrentHit.PenetrationDepth, CurrentHit.TOI, false);
    }
    else
    {
        RegisterCurrentHitAsConstraint();
    }

    UPrimitiveComponent* OtherComponent = CurrentHit.Component.Get();
    USSubBody* OtherSubBody = Cast<USSubBody>(OtherComponent);
	UBoxSubBody* Box = Cast<UBoxSubBody>(OtherSubBody);
	USphereSubBody* Sphere = Cast<USphereSubBody>(OtherSubBody);

    if (Sphere)
    {
        ResolveHitVsSphere(*Sphere, delta, SimTime);
    }
    else if (Box)
    {
        ResolveHitVsBox(*Box, delta, SimTime);
    }
    // Analytical static-world hits intentionally carry no UObject component.
    // SurfaceId is the engine-independent static-provider identity, so it must
    // enter the same sphere/static restitution and support response as an
    // Unreal WorldStatic component.
    else if (CurrentHit.SurfaceId != 0 ||
        (OtherComponent && OtherComponent->GetCollisionObjectType() == ECC_WorldStatic))
    {
        ResolveHitVsGround(delta, SimTime);
    }
}

void USphereSubBody::ResolveHitVsGround(const float& delta, const float& SimTime)
{
    const FVector N = CurrentHit.ImpactNormal.GetSafeNormal();
    const FVector P = IAmSpeedSphereStaticResponsePoint(
        GetKinematicState().Location, GetRadius(), CurrentHit, GetWorldStaticContactOffsetCm());

    // Velocity at contact point
    const FVector Vp = ParentComponent->GetPhysVelocityAtPoint(P);
    const float vN = FVector::DotProduct(Vp, N);

    // ------------------------------------------------------------------
    // IMPACT / SUPPORT SEPARATION
    // ------------------------------------------------------------------

    // if it is a real impact
    if (vN < - GetImpactThreshold())
    {
        // ------------------------------------------------------------------
        // 1) NORMAL IMPULSE (bounce)
        // ------------------------------------------------------------------
		const float Rest = GetRestitution();

        // For a sphere vs plane: no angular coupling on normal
        struct FReboundDirection
        {
            FVector Normal;
            FVector Point;
            float Approach;
        };
        const auto ReboundDirection = [&]() -> TOptional<FReboundDirection>
        {
            const auto& Hit = CurrentHit;
            const float Threshold = GetImpactThreshold();
            if (!Hit.AnalyticProviderId || !FMath::IsFinite(vN) || !FMath::IsFinite(Threshold) ||
                Threshold <= 0.f || !Hit.bHit || !Hit.bBlockingHit || !Hit.bSurfaceNormalMayVary ||
                Hit.bStartPenetrating || Hit.PenetrationDepth != 0.f ||
                !(Hit.TOI > 0.f && Hit.TOI == delta) || Hit.SubBody.IsValid() ||
                !Hit.Component.IsValid() || Hit.Component->GetCollisionObjectType() != ECC_WorldStatic ||
                Hit.ContactFeatureOther != Speed::EContactFeatureKind::Face ||
                Hit.ContactFeatureThis != Speed::EContactFeatureKind::Vertex ||
                !Hit.SourceId || !Hit.SurfaceId || !Hit.CanonicalGroupId || !Hit.FeatureId || !Hit.PrimitiveId ||
                Hit.Location.ContainsNaN() || Hit.ImpactPoint.ContainsNaN() || Hit.ContactPointThis.ContainsNaN() ||
                !IsMainSubBody() || ParentComponent->IsFrozen() || ParentComponent->IsPrescribedMotion() ||
                !GetLocalOffset().IsZero() || !ParentComponent->GetPhysCenterOfMassLocal().IsZero() ||
                ParentComponent->GetSubBodies().Num() != 1)
            {
                return {};
            }

            const auto Angle = ParentComponent->GetStaticSphereReboundAngleDegrees(Hit, N, vN);
            if (!Angle || !FMath::IsFinite(Angle.GetValue()))
            {
                return {};
            }
            using FAudit = Speed::Analytic::FStaticWorldQueryAudit;
            const uint64 OwnerFrame = ParentComponent->NumFrame();
            const auto* World = FAudit::ReadStrictProviderForPhysics(GetWorld(), OwnerFrame);
            if (!World || World != ParentComponent->GetStaticCollisionWorldForFrame())
            {
                return {};
            }
            const auto Identity = World->GetImmutableQueryIdentity1075();
            if (!Identity.IsValid())
            {
                return {};
            }

#if PLATFORM_WINDOWS && defined(_MSC_VER) && defined(_M_X64)
            const uint32 SavedMxcsr = _mm_getcsr();
            ON_SCOPE_EXIT { _mm_setcsr(SavedMxcsr); };
#endif
            const float Mass = GetMass();
            const float SweepRadius = GetRadius();
            const float E = GetRestitution();
            const float Mu = GetWorldStaticImpactFriction();
            const FVector Center = ParentComponent->GetPhysCOM();
            const FVector Velocity = ParentComponent->GetPhysCOMVelocity();
            const FVector Spin = ParentComponent->GetPhysAngularVelocity();
            if (!FMath::IsFinite(Mass) || Mass <= 0.f || ParentComponent->GetPhysMass() != Mass ||
                !FMath::IsFinite(SweepRadius) || SweepRadius <= 0.f || !FMath::IsFinite(E) || E < 0.f || E > 1.f ||
                !FMath::IsFinite(Mu) || Mu < 0.f || Center.ContainsNaN() || Velocity.ContainsNaN() ||
                Spin.ContainsNaN() || Spin.IsZero() || P.ContainsNaN() || N.ContainsNaN() || N.IsZero())
            {
                return {};
            }

            struct FImpactModel
            {
                FVector V = FVector::ZeroVector;
                FVector W = FVector::ZeroVector;
                float Vn = 0.f, Jn = 0.f, Jt = 0.f;
                bool Strong = false, Capped = false;
            };
            const FMatrix InvInertia = ComputeWorldInvInertiaTensor();
            const auto Predict = [&](const FVector& Normal, const FVector& Point)
            {
                FImpactModel Model;
                Model.V = Velocity;
                Model.W = Spin;
                const FVector Arm = Point - Center;
                const FVector PointVelocity = Velocity + FVector::CrossProduct(Spin, Arm);
                Model.Vn = float(FVector::DotProduct(PointVelocity, Normal));
                Model.Strong = FMath::IsFinite(Model.Vn) && Model.Vn < -Threshold;
                if (!Model.Strong) return Model;
                const auto Add = [&](const FVector& Impulse)
                {
                    Model.V += Impulse / Mass;
                    Model.W += InvInertia.TransformVector(FVector::CrossProduct(Arm, Impulse));
                };
                Model.Jn = -(1.f + E) * Model.Vn * Mass;
                Add(Model.Jn * Normal);
                const FVector AfterNormal = Model.V + FVector::CrossProduct(Model.W, Arm);
                const float AfterNormalSpeed = FVector::DotProduct(AfterNormal, Normal);
                const FVector Tangent = AfterNormal - AfterNormalSpeed * Normal;
                const float Slip = Tangent.Size();
                if (Slip > KINDA_SMALL_NUMBER)
                {
                    const float Unclamped = -Slip * ((2.f / 7.f) * Mass);
                    const float Cap = Mu * Model.Jn;
                    Model.Capped = -Unclamped > Cap;
                    Model.Jt = FMath::Clamp(Unclamped, -Cap, Cap);
                    Add(Model.Jt * (Tangent / Slip));
                }
                return Model;
            };
            const FImpactModel Stock = Predict(N, P);
            if (!Stock.Strong || Stock.Vn != vN || Stock.V.ContainsNaN() || Stock.W.ContainsNaN() ||
                !FMath::IsFinite(Stock.Jn) || !FMath::IsFinite(Stock.Jt))
            {
                return {};
            }
            const double Pitch = FMath::DegreesToRadians(Angle.GetValue());
            const FVector Normal(FMath::Sign(N.X) * FMath::Sin(Pitch), 0., FMath::Cos(Pitch));
            const FVector Point = Center - SweepRadius * Normal;
            const FImpactModel Trial = Predict(Normal, Point);
            const FVector ContactVelocity = Trial.V + FVector::CrossProduct(Trial.W, P - Center);
            const double InitialEnergy = Velocity.SquaredLength() + 0.4 * FMath::Square(double(SweepRadius)) * Spin.SquaredLength();
            const double FinalEnergy = Trial.V.SquaredLength() + 0.4 * FMath::Square(double(SweepRadius)) * Trial.W.SquaredLength();
            if (!Trial.Strong || Trial.Capped || Trial.V.ContainsNaN() || Trial.W.ContainsNaN() ||
                !(FVector::DotProduct(Normal, N) > 0.99) || !(FVector::DotProduct(Trial.V, N) > Threshold) ||
                !(FVector::DotProduct(ContactVelocity, N) > Threshold) || !FMath::IsFinite(InitialEnergy) ||
                !FMath::IsFinite(FinalEnergy) || FinalEnergy > InitialEnergy ||
                !(World->GetImmutableQueryIdentity1075() == Identity) ||
                FAudit::ReadStrictProviderForPhysics(GetWorld(), OwnerFrame) != World)
            {
                return {};
            }
            return FReboundDirection{Normal, Point, Trial.Vn};
        }();
        const FVector& BounceNormal = ReboundDirection ? ReboundDirection->Normal : N;
        const FVector& BouncePoint = ReboundDirection ? ReboundDirection->Point : P;
        const float BounceApproach = ReboundDirection ? ReboundDirection->Approach : vN;
        const float jn = -(1.f + Rest) * BounceApproach * GetMass();
        ApplyImpulse(jn * BounceNormal, BouncePoint);
        // ParentComponent->NotifyLocalImpulseEvent();

        // ------------------------------------------------------------------
        // 2) TANGENTIAL IMPULSE (impact friction -> spin transfer)
        // ------------------------------------------------------------------
        const FVector VpPostN = ParentComponent->GetPhysVelocityAtPoint(BouncePoint);
        const float vNpost = FVector::DotProduct(VpPostN, BounceNormal);
        const FVector vT = VpPostN - vNpost * BounceNormal;
        const float vTmag = vT.Size();

        if (vTmag > KINDA_SMALL_NUMBER)
        {
            const FVector T = vT / vTmag;

            // Effective mass for solid sphere rolling friction impulse
            // m_eff = 2m / 7
            const float mEff = (2.f / 7.f) * GetMass();

            float jt = -vTmag * mEff;

            // Coulomb clamp
            const float mu = GetWorldStaticImpactFriction();
            const float jtMax = mu * jn;
            jt = FMath::Clamp(jt, -jtMax, jtMax);

            ApplyImpulse(jt * T, BouncePoint);
        }
        if (ReboundDirection)
        {
            UE_LOG(SphereSubBodyLog, Display,
                TEXT("[StaticSphereReboundAngle] Applied=1 Owner=%u Body=%llu Leaf=%016llX Provider=%016llX TOI=%.17g"),
                ParentComponent->NumFrame(), ParentComponent->GetPublishedSimulationStableId(),
                CurrentHit.PrimitiveId, CurrentHit.AnalyticProviderId, double(CurrentHit.TOI));
        }
    }

    // ------------------------------------------------------------------
    // 3) MICRO-OSCILLATION PREVENTION (VERY IMPORTANT)
    // ------------------------------------------------------------------
    HandleMicroOscillation();

	// A supporting TOI can occur at the very beginning of a frame, after
	// gravity has already been accumulated by the parent component. The world
	// contact is then ignored for the rest of that frame, so leaving the inward
	// normal acceleration active would integrate the sphere through the
	// surface before the next frame can apply its rest force. Cancel only the
	// constrained normal acceleration when the resolved contact is not a
	// separating bounce; tangential acceleration and genuine rebounds remain.
	const float PostNormalSpeed = FVector::DotProduct(
		ParentComponent->GetPhysVelocityAtPoint(P), N);
	const float NormalAcceleration = FVector::DotProduct(
		ParentComponent->GetPhysAcceleration(), N);
	if (PostNormalSpeed <= GetImpactThreshold() && NormalAcceleration < 0.0f)
	{
		ParentComponent->AddPhysAcceleration(-NormalAcceleration * N);
	}
}

void USphereSubBody::ResolveHitVsBox(UBoxSubBody& OtherBox, const float& delta, const float& SimTime)
{
    //===============================
    // 1) Access kinematics at TOI
    //===============================
    // Box state at TOI (its PhysicsTick may not have run yet)
	SSBox BBox = OtherBox.MakeBox();
    SKinematic BoxKSAtTOI;
    BoxKSAtTOI.Location = BBox.WorldCenter;
    BoxKSAtTOI.Velocity = BBox.Vel;
    BoxKSAtTOI.Acceleration = BBox.Accel;
    BoxKSAtTOI.Rotation = BBox.Rot;
    BoxKSAtTOI.AngularVelocity = BBox.AngVel;
    BoxKSAtTOI.AngularAcceleration = BBox.AngAccel;

    // Sphere state at TOI (already integrated)
    const SHitResult TouchingHit = CurrentHit;
    const Speed::CarBallContact::FStepMeanHit StepMean = Speed::CarBallContact::StepMeanHit(MakeSphere(), Kinematics.AngularVelocity, BBox, OtherBox.GetParentComponent());
    SKinematic ShiftedSphereKS;
    if (StepMean.bActive)
    {
        ShiftedSphereKS = Kinematics;
        ShiftedSphereKS.Location += StepMean.Shift;
        CurrentHit.ImpactPoint = StepMean.Point;
        CurrentHit.ImpactNormal = StepMean.Normal;
    }
    const SKinematic& SphereKS = StepMean.bActive ? ShiftedSphereKS : Kinematics;
    FFakePhysicsImpactContext FakePhysicsContext;
    FakePhysicsContext.SelfParentKinematics = ParentComponent->GetKinematicState();
    FakePhysicsContext.SelfParentKinematics.Location += StepMean.Shift;
    if (const ISpeedComponent* BoxParent = OtherBox.GetParentComponent())
    {
        FakePhysicsContext.OtherParentKinematics = BoxParent->GetKinematicState();
    }
    /*
    // --- Overlap branch sphere-box ---
    {
        const float epsTOI = 1e-6f;

        FVector Cp;
        const float sep = BBox.SphereOBBSeparation(BBox.Rot, BBox.WorldCenter, SphereKS.Location, GetRadius(), &Cp);
        const float pen = FMath::Max(0.f, -sep);

        if (pen > MinSlopCm)
        {
            FVector N = (SphereKS.Location - Cp); // Box -> Sphere
            if (!N.Normalize())
                N = BBox.UpVector();

            const FVector P = SphereKS.Location - N * GetRadius();

            ISpeedComponent* OtherComp = OtherBox.GetParentComponent(); // needs access; ok if you add getter

            SolveOverlap(
                *ParentComponent, GetMass(), ComputeWorldInvInertiaTensor(), SphereKS,
                OtherComp, OtherBox.GetMass(), OtherBox.ComputeWorldInvInertiaTensor(), BoxKSAtTOI,
                P, N,
                pen,
                0.05f, 0.8f,
                GetImpactThreshold()
            );

            if (IsFakePhysicsEnabled())
            {
				// UpdateKinematicsFromOwner(frame); // update kinematics to current frame before applying fake physics
				// OtherBox.UpdateKinematicsFromOwner(frame);
                ApplyFakePhysicsOn(OtherBox, CurrentHit, delta);
            }
            if (OtherBox.IsFakePhysicsEnabled())
            {
                SHitResult Inv = CurrentHit; Inv.ImpactNormal *= -1.f;
				// UpdateKinematicsFromOwner(frame); // update kinematics to current frame before applying fake physics
				// OtherBox.UpdateKinematicsFromOwner(frame);
                OtherBox.ApplyFakePhysicsOn(*this, Inv, delta);
            }
            return;
        }
    }*/

    const FVector BoxLocalContactNormal = BoxKSAtTOI.Rotation.UnrotateVector(CurrentHit.ImpactNormal.GetSafeNormal());
    const FVector BoxLocalContactPoint = BoxKSAtTOI.Rotation.UnrotateVector(CurrentHit.ImpactPoint - BoxKSAtTOI.Location);
    const float MixedRestitution = ResolveSphereBoxRestitution(
        *this,
        OtherBox,
        MixRestitution(GetRestitution(), OtherBox.GetRestitution(), EMixMode::E_Max));
    const bool bAerialContact = UsesAerialShotContactModel() &&
        OtherBox.UsesAerialShotContactModel();
    const float MixedFriction = ResolveSphereBoxFriction(*this, OtherBox,
        bAerialContact
            ? MixFriction(GetDynamicFriction(), OtherBox.GetDynamicFriction(), EMixMode::E_Max)
            : MixFriction(GetStaticFriction(), OtherBox.GetStaticFriction(), EMixMode::E_Max));
	const FVector PreSpherePointVelocity = IAmSpeedSphereVelocityAtPointFromKS(
		SphereKS, CurrentHit.ImpactPoint);
	const FVector PreBoxPointVelocity = IAmSpeedSphereVelocityAtPointFromKS(
		BoxKSAtTOI, CurrentHit.ImpactPoint);
	const float PreRelativeNormalSpeed = FMath::Abs(FVector::DotProduct(
		PreSpherePointVelocity - PreBoxPointVelocity,
		CurrentHit.ImpactNormal.GetSafeNormal()));

	// Compute collision impulse at TOI
    const bool bUsePostNormalFriction = bAerialContact ||
        UsesPostNormalFrictionImpulse() || OtherBox.UsesPostNormalFrictionImpulse();
    const SKinematic& ImpulseSphereKS = bUsePostNormalFriction
        ? FakePhysicsContext.SelfParentKinematics
        : SphereKS;
    const SKinematic& HitBoxKS = bUsePostNormalFriction
        ? FakePhysicsContext.OtherParentKinematics
        : BoxKSAtTOI;
    SKinematic AheadBoxKS;
    const SKinematic& ImpulseBoxKS = Speed::CarBallContact::ReadTurnAhead(HitBoxKS, OtherBox.GetParentComponent(),
        CurrentHit.ImpactPoint, CurrentHit.ImpactNormal, AheadBoxKS) ? AheadBoxKS : HitBoxKS;
    FVector ImpThis, ImpOther;
    bool ok = Speed::SImpulseSolver::ComputeCollisionImpulse(
        CurrentHit.ImpactPoint,
        CurrentHit.ImpactNormal,   // Other -> Sphere

        ImpulseSphereKS, GetMass(), ComputeWorldInvInertiaTensor(),
        ImpulseBoxKS, OtherBox.GetMass(), OtherBox.ComputeWorldInvInertiaTensor(),

		MixedRestitution,
        MixedFriction,

        ImpThis,
        ImpOther,
        GetImpactThreshold(),
        bAerialContact || ((UsesCoupledContactImpulse() || OtherBox.UsesCoupledContactImpulse()) &&
        AllowsCoupledContactImpulseFor(SphereKS) &&
        OtherBox.AllowsCoupledContactNormal(BoxLocalContactNormal)),
        bUsePostNormalFriction && !bAerialContact
    );

    if (ok)
    {
        const bool bSlipFriction = bAerialContact && Speed::CarBallContact::IsAerialShotSlipFrictionEnabled();
        if (bSlipFriction && Speed::CarBallContact::SlipDirectionFriction(
            ImpulseBoxKS, OtherBox.GetMass(), OtherBox.ComputeWorldInvInertiaTensor(),
            ImpulseSphereKS, GetMass(), ComputeWorldInvInertiaTensor(),
            CurrentHit.ImpactPoint, CurrentHit.ImpactNormal, MixedRestitution, MixedFriction, ImpThis))
        {
            ImpOther = -ImpThis;
        }
        if (!bSlipFriction && bAerialContact && Speed::CarBallContact::IsSpinCapCompensationEnabled() &&
            ParentComponent && OtherBox.GetParentComponent())
        {
            Speed::CarBallContact::FCapAware576Diagnostic Diagnostic;
            if (Speed::CarBallContact::CapAwareFullStick576(
                ImpulseBoxKS, OtherBox.GetMass(), OtherBox.ComputeWorldInvInertiaTensor(),
                OtherBox.GetParentComponent()->GetPhysMaxAngularSpeed(),
                ImpulseSphereKS, GetMass(), ComputeWorldInvInertiaTensor(),
                ParentComponent->GetPhysMaxAngularSpeed(),
                CurrentHit.ImpactPoint, CurrentHit.ImpactNormal.GetSafeNormal(),
                MixedRestitution, MixedFriction, ImpThis, Diagnostic))
            {
                ImpOther = -ImpThis;
            }
        }
        if (const double SlipShare = bSlipFriction ? 0.0 : Speed::CarBallContact::SlipFrictionShare(
            CurrentHit.ImpactNormal.GetSafeNormal(), BoxKSAtTOI.Rotation.GetUpVector(), OtherBox.GetParentComponent()); SlipShare > 0.0)
        {
            FVector AlongSlip = ImpThis;
            if (Speed::CarBallContact::SlipDirectionFriction(
                ImpulseBoxKS, OtherBox.GetMass(), OtherBox.ComputeWorldInvInertiaTensor(),
                ImpulseSphereKS, GetMass(), ComputeWorldInvInertiaTensor(),
                CurrentHit.ImpactPoint, CurrentHit.ImpactNormal, MixedRestitution, MixedFriction, AlongSlip))
            {
                ImpThis += SlipShare * (AlongSlip - ImpThis);
                ImpOther = -ImpThis;
            }
        }
#if !UE_BUILD_SHIPPING
        if (IAmSpeedSphereBoxImpulseDebugEnabled())
        {
            const FVector N = CurrentHit.ImpactNormal.GetSafeNormal();
            const FVector SphereVp = IAmSpeedSphereVelocityAtPointFromKS(SphereKS, CurrentHit.ImpactPoint);
            const FVector BoxVp = IAmSpeedSphereVelocityAtPointFromKS(BoxKSAtTOI, CurrentHit.ImpactPoint);
            const FVector RelVp = SphereVp - BoxVp;
            const float RelNormalSpeed = FVector::DotProduct(RelVp, N);
            const FVector LocalNormal = BoxLocalContactNormal;
            const FVector BoxForward = BoxKSAtTOI.Rotation.GetForwardVector();
            const FVector BoxRight = BoxKSAtTOI.Rotation.GetRightVector();
            const FVector BoxUp = BoxKSAtTOI.Rotation.GetUpVector();

            UE_LOG(
                SphereSubBodyLog,
                Warning,
                TEXT("[SphereBoxImpulse][SphereResolve] Frame=%d Delta=%.6f SimTime=%.6f TOI=%.6f Sphere=%s Box=%s Point=%s LocalPoint=%s Normal(BoxToSphere)=%s LocalNormal=%s Restitution=%.3f Friction=%.3f Threshold=%.3f RelN(SphereMinusBox)=%.3f RelVp=%s SphereImpulse=%s BoxImpulse=%s SphereLoc=%s SphereV=%s SphereW=%s BoxLoc=%s BoxRot=%s BoxForward=%s BoxRight=%s BoxUp=%s BoxV=%s BoxW=%s SphereVp=%s BoxVp=%s SphereMass=%.3f BoxMass=%.3f"),
                ParentComponent ? ParentComponent->NumFrame() : -1,
                delta,
                SimTime,
                CurrentHit.TOI,
                GetOwner() ? *GetOwner()->GetName() : TEXT("<NoSphereOwner>"),
                OtherBox.GetOwner() ? *OtherBox.GetOwner()->GetName() : TEXT("<NoBoxOwner>"),
                *CurrentHit.ImpactPoint.ToString(),
                *BoxLocalContactPoint.ToString(),
                *N.ToString(),
                *LocalNormal.ToString(),
				MixedRestitution,
                MixedFriction,
                GetImpactThreshold(),
                RelNormalSpeed,
                *RelVp.ToString(),
                *ImpThis.ToString(),
                *ImpOther.ToString(),
                *SphereKS.Location.ToString(),
                *SphereKS.Velocity.ToString(),
                *SphereKS.AngularVelocity.ToString(),
                *BoxKSAtTOI.Location.ToString(),
                *BoxKSAtTOI.Rotation.ToString(),
                *BoxForward.ToString(),
                *BoxRight.ToString(),
                *BoxUp.ToString(),
                *BoxKSAtTOI.Velocity.ToString(),
                *BoxKSAtTOI.AngularVelocity.ToString(),
                *SphereVp.ToString(),
                *BoxVp.ToString(),
                GetMass(),
                OtherBox.GetMass());
        }
#endif

        // Debug
        /*UE_LOG(SphereSubBodyLog, Log, TEXT("[CCDSphere] Resolving Box hit for frame = %d, with ImpactPoint = %s, ImpactNormal = %s, at TOI = %fs"),
            ParentComponent->NumFrame(), *CurrentHit.ImpactPoint.ToString(), *CurrentHit.ImpactNormal.ToString(), TimePassed);
        UE_LOG(SphereSubBodyLog, Log, TEXT("[CCDSphere] Box KS at TOI: %s"), *BoxKSAtTOI.ToString());
        UE_LOG(SphereSubBodyLog, Log, TEXT("[CCDSphere] Sphere KS at TOI: %s"), *SphereKS.ToString());*/
        // UE_LOG(SphereSubBodyLog, Log, TEXT("[%s][CCDSphere] Sphere applies impulse %s at TOI = %fs at frame=%d"), *ParentComponent->GetRole(),
        //    *ImpThis.ToString(), TimePassed, ParentComponent->NumFrame());

#if !UE_BUILD_SHIPPING
        const ISpeedComponent* BoxParentForDebug = OtherBox.GetParentComponent();
        const FVector SphereCOMVPre = ParentComponent ? ParentComponent->GetPhysCOMVelocity() : FVector::ZeroVector;
        const FVector SphereWPre = ParentComponent ? ParentComponent->GetPhysAngularVelocity() : FVector::ZeroVector;
        const FVector BoxCOMVPre = BoxParentForDebug ? BoxParentForDebug->GetPhysCOMVelocity() : FVector::ZeroVector;
        const FVector BoxWPre = BoxParentForDebug ? BoxParentForDebug->GetPhysAngularVelocity() : FVector::ZeroVector;
#endif
        // Apply impulses
		ApplySphereBoxImpulse(
			ImpThis,
			CurrentHit.ImpactPoint - StepMean.Shift, // same arm on the ball where it is
			CurrentHit.ImpactNormal,
			PreRelativeNormalSpeed,
			SphereKS,
			BoxKSAtTOI);
		OtherBox.ApplyImpulse(ImpOther, CurrentHit.ImpactPoint);
		OtherBox.HoldByWorldDuringSphereImpact(*this, CurrentHit.ImpactPoint, CurrentHit.ImpactNormal.GetSafeNormal(), FakePhysicsContext.OtherParentKinematics);

#if !UE_BUILD_SHIPPING
        if (IAmSpeedSphereBoxImpulseDebugEnabled())
        {
            const FVector SphereCOMVPost = ParentComponent ? ParentComponent->GetPhysCOMVelocity() : FVector::ZeroVector;
            const FVector SphereWPost = ParentComponent ? ParentComponent->GetPhysAngularVelocity() : FVector::ZeroVector;
            const FVector BoxCOMVPost = BoxParentForDebug ? BoxParentForDebug->GetPhysCOMVelocity() : FVector::ZeroVector;
            const FVector BoxWPost = BoxParentForDebug ? BoxParentForDebug->GetPhysAngularVelocity() : FVector::ZeroVector;

            UE_LOG(
                SphereSubBodyLog,
                Warning,
                TEXT("[SphereBoxImpulse][SphereResolvePost] Frame=%d Sphere=%s Box=%s Point=%s SphereCOMVPost=%s SphereWPost=%s BoxCOMVPost=%s BoxWPost=%s DeltaSphereCOMV=%s DeltaSphereW=%s DeltaBoxCOMV=%s DeltaBoxW=%s SphereImpulse=%s BoxImpulse=%s"),
                ParentComponent ? ParentComponent->NumFrame() : -1,
                GetOwner() ? *GetOwner()->GetName() : TEXT("<NoSphereOwner>"),
                OtherBox.GetOwner() ? *OtherBox.GetOwner()->GetName() : TEXT("<NoBoxOwner>"),
                *CurrentHit.ImpactPoint.ToString(),
                *SphereCOMVPost.ToString(),
                *SphereWPost.ToString(),
                *BoxCOMVPost.ToString(),
                *BoxWPost.ToString(),
                *(SphereCOMVPost - SphereCOMVPre).ToString(),
                *(SphereWPost - SphereWPre).ToString(),
                *(BoxCOMVPost - BoxCOMVPre).ToString(),
                *(BoxWPost - BoxWPre).ToString(),
                *ImpThis.ToString(),
                *ImpOther.ToString());
        }
#endif

        // apply fake physics
        if (IsFakePhysicsEnabled())
        {
			// UpdateKinematicsFromOwner(frame); // update kinematics to current frame before applying fake physics
			// OtherBox.UpdateKinematicsFromOwner(frame);
            ApplyFakePhysicsOn(OtherBox, CurrentHit, delta, &FakePhysicsContext);
        }
        if (OtherBox.IsFakePhysicsEnabled())
        {
			SHitResult InvertedHit = CurrentHit;
			InvertedHit.ImpactNormal *= -1.f; // invert normal for correct fake physics application on the box
			// UpdateKinematicsFromOwner(frame); // update kinematics to current frame before applying fake physics
			// OtherBox.UpdateKinematicsFromOwner(frame);
            const FFakePhysicsImpactContext InvertedContext = FakePhysicsContext.Inverted();
            OtherBox.ApplyFakePhysicsOn(*this, InvertedHit, delta, &InvertedContext);
		}
    }

    // ------------------------------------------------------------------
	// 3) MICRO-OSCILLATION PREVENTION (VERY IMPORTANT)
	// ------------------------------------------------------------------
	if (StepMean.bActive)
	{
		CurrentHit = TouchingHit;
		FakePhysicsContext.SelfParentKinematics.Location -= StepMean.Shift;
	}
	HandleMicroOscillation();
	ProjectOutOfBox(OtherBox);
	if (ShouldMaintainSphereBoxContact(
		PreRelativeNormalSpeed,
		CurrentHit.ImpactNormal,
		FakePhysicsContext.SelfParentKinematics,
		FakePhysicsContext.OtherParentKinematics))
	{
		if (UWorld* World = GetWorld())
		{
			if (USpeedWorldSubsystem* SpeedWorld = World->GetSubsystem<USpeedWorldSubsystem>())
			{
				SpeedWorld->RegisterDynamicContactPair(
					*this, OtherBox, CurrentHit.ImpactPoint, CurrentHit.ImpactNormal,
					PreRelativeNormalSpeed);
			}
		}
	}
}

void USphereSubBody::ResolveHitVsSphere(USphereSubBody& OtherSphere, const float& delta, const float& SimTime)
{
    const float TOI = CurrentHit.TOI;

    // --- Sphere kinematics at TOI (already advanced) ---
    const SKinematic& ThisKS = Kinematics;

    // --- Sphere kinematics at TOI ---
    SSphere OSSphere = OtherSphere.MakeSphere();
    SKinematic OtherKS;
    OtherKS.Location = OSSphere.Center;
    OtherKS.Velocity = OSSphere.Vel;
    OtherKS.Acceleration = OSSphere.Accel;
    FVector ImpThis, ImpOther;

    // --- Overlap branch ---
    /* {
        const float epsTOI = 1e-6f;

        const FVector pA = ThisKS.Location;
        const FVector pB = OtherKS.Location;
        const float rA = GetRadius();
        const float rB = OtherSphere.GetRadius();
        const float rSum = rA + rB;

        FVector N = (pA - pB); // Other -> This
        float dist = N.Size();
        if (dist > KINDA_SMALL_NUMBER) N /= dist;
        else {
            const FVector vRel = ThisKS.Velocity - OtherKS.Velocity;
            N = vRel.SizeSquared() > KINDA_SMALL_NUMBER ? vRel.GetSafeNormal() : FVector::UpVector;
            dist = 0.f;
        }

        const float pen = rSum - dist;
        if (pen > MinSlopCm)
        {
            const FVector P = pA - N * rA;

            // Need access to other component to move it too.
            ISpeedComponent* OtherComp = OtherSphere.ParentComponent;

            SolveOverlap(
                *ParentComponent, GetMass(), ComputeWorldInvInertiaTensor(), ThisKS,
                OtherComp, OtherSphere.GetMass(), OtherSphere.ComputeWorldInvInertiaTensor(), OtherKS,
                P, N,
                pen,
                0.05f, // Slop
                0.8f, // percent
                GetImpactThreshold() // KillVelThreshold or 5..20
            );

            // Optional: small symmetric position correction already done; now fake physics
            if (IsFakePhysicsEnabled())
            {
				// UpdateKinematicsFromOwner(ParentComponent->NumFrame()); // update kinematics with latest position/velocity from physics (important for correct fake physics application)
				// OtherSphere.UpdateKinematicsFromOwner(ParentComponent->NumFrame());
                ApplyFakePhysicsOn(OtherSphere, CurrentHit, delta);
            }
            if (OtherSphere.IsFakePhysicsEnabled())
            {
                SHitResult Inv = CurrentHit; Inv.ImpactNormal *= -1.f;
				// UpdateKinematicsFromOwner(ParentComponent->NumFrame()); // update kinematics with latest position/velocity from physics (important for correct fake physics application)
				// OtherSphere.UpdateKinematicsFromOwner(ParentComponent->NumFrame());
                OtherSphere.ApplyFakePhysicsOn(*this, Inv, delta);
            }
            return;
        }
    }*/

	// --- Compute impulse ---
    const bool bOk = Speed::SImpulseSolver::ComputeCollisionImpulse(
        CurrentHit.ImpactPoint,
        CurrentHit.ImpactNormal, // Other -> This

        ThisKS, GetMass(), ComputeWorldInvInertiaTensor(),
        OtherKS, OtherSphere.GetMass(), OtherSphere.ComputeWorldInvInertiaTensor(),

        MixRestitution(GetRestitution(), OtherSphere.GetRestitution(), EMixMode::E_Min),
        MixFriction(GetStaticFriction(), OtherSphere.GetStaticFriction(), EMixMode::E_Min),
        ImpThis, ImpOther,
        GetImpactThreshold()
    );

    if (IsMainSubBody())
    {
        // Small position correction
        FVector correctPos = CurrentHit.ImpactPoint + CurrentHit.ImpactNormal * GetRadius();
        ParentComponent->SetPhysLocation(correctPos);
    }

    if (!bOk)
        return;

    /*UE_LOG(SphereSubBodyLog, Log, TEXT("[CCDSphere] Resolving Sphere(%d) hit for frame = %d, with ImpactPoint = %s, ImpactNormal = %s, at TOI = %fs"),
        OtherSphere.Idx(), ParentComponent->NumFrame(), *CurrentHit.ImpactPoint.ToString(), *CurrentHit.ImpactNormal.ToString(), TimePassed);
    UE_LOG(SphereSubBodyLog, Log, TEXT("[CCDSphere] Sphere KS at TOI: %s"),
        *ThisKS.ToString());
    UE_LOG(SphereSubBodyLog, Log, TEXT("[CCDSphere] Other KS at TOI: %s"),
        *OtherKS.ToString());
    UE_LOG(SphereSubBodyLog, Log, TEXT("[CCDSphere] Sphere applies impulse %s on OtherSphere at TOI = %fs"),
        *ImpThis.ToString(), TimePassed);*/

        // --- Apply impulse on Sphere only ---
    ApplyImpulse(ImpThis, CurrentHit.ImpactPoint);
	OtherSphere.ApplyImpulse(ImpOther, CurrentHit.ImpactPoint);

	// apply fake physics
    if (IsFakePhysicsEnabled())
    {
		// UpdateKinematicsFromOwner(ParentComponent->NumFrame()); // update kinematics with latest position/velocity from physics (important for correct fake physics application)
		// OtherSphere.UpdateKinematicsFromOwner(ParentComponent->NumFrame());
        ApplyFakePhysicsOn(OtherSphere, CurrentHit, delta);
    }
    if (OtherSphere.IsFakePhysicsEnabled())
    {
		// UpdateKinematicsFromOwner(ParentComponent->NumFrame()); // update kinematics with latest position/velocity from physics (important for correct fake physics application)
		// OtherSphere.UpdateKinematicsFromOwner(ParentComponent->NumFrame());
        OtherSphere.ApplyFakePhysicsOn(*this, OtherSphere.GetHit(), delta);
	}
}

void USphereSubBody::HandleMicroOscillation(const SHitResult* Resolved)
{
    const SHitResult& Hit = Resolved && CVarIAmSpeedSphereSettlesOnResolvedContact.GetValueOnAnyThread() != 0 ? *Resolved : CurrentHit;
    if (!ParentComponent || !IsMainSubBody() || !Hit.Component.IsValid())
    {
        return;
    }
    /*if (CurrentHit.Component->GetCollisionObjectType() != ECC_WorldStatic)
    {
        return;
    }*/

    FVector vel = ParentComponent->GetPhysCOMVelocity();
    float vN = FVector::DotProduct(vel, Hit.ImpactNormal);
    FVector VelN = vN * Hit.ImpactNormal;
    if (vel.Size() < 0.01f)
    {
        ParentComponent->AddPhysVelocity(-vel);
    }
    else if (FMath::Abs(vN) <= GetImpactThreshold())
    {
        // Remove tiny separating normal velocity
        ParentComponent->AddPhysVelocity(-VelN);
    }

    // For Unreal world sweeps, Location is the collision-shape center at the
    // TOI. Rebuilding it from ImpactPoint is not equivalent on complex
    // collision meshes and can move the sphere back inside the surface.
    const bool bWorldStaticHit =
        Hit.Component->GetCollisionObjectType() == ECC_WorldStatic;
    // A ball stopped at the car contact gap stays there; the real surface is not where it touched.
    float ContactRadius = GetRadius();
    const UBoxSubBody* GapBox = bWorldStaticHit ? nullptr : Cast<UBoxSubBody>(Hit.SubBody.Get());
    float Gap = CVarCarBallContactGapCm.GetValueOnAnyThread();
    if (Gap > 0.0f && GapBox)
    {
        Gap = RoundedGap(Gap, Hit.ImpactNormal, GapBox->MakeBox().Rot);
    }
    // A face without gap keeps the exact radius.
    if (Gap > 0.0f && GapBox && CVarCarBallContactGapRoofOnly.GetValueOnAnyThread() != 0)
    {
        Gap *= float(Speed::CarBallContact::RoofShare(Hit.ImpactNormal, GapBox->MakeBox().Rot.GetUpVector()));
    }
    if (Gap > 0.0f && GapBox && bProductionNonpenetratingBoxContacts && GapBox->MakeBox().bProductionNonpenetratingSphereContacts)
    {
        ContactRadius = FMath::Clamp(float(FVector::Distance(ParentComponent->GetPhysLocation(), Hit.ImpactPoint)),
            GetRadius(), GetRadius() + FMath::Min(Gap, 5.0f));
    }
    const FVector correctPos = bWorldStaticHit
        ? Hit.Location
        : Hit.ImpactPoint + Hit.ImpactNormal * ContactRadius;
    ParentComponent->SetPhysLocation(correctPos);
    if (bWorldStaticHit)
    {
        ProjectOutOfWorldStatic();
    }
}

bool USphereSubBody::ProjectOutOfBox(UBoxSubBody& OtherBox)
{
    if (!IsSphereBoxProjectionEnabled() || !ParentComponent || !IsMainSubBody())
    {
        return false;
    }

    // The world solver may call this after both parents have advanced beyond
    // the cached TOI sub-body states. Refresh the box before measuring; using
    // its stale TOI pose manufactures an overlap that does not exist now.
    if (ISpeedComponent* BoxParent = OtherBox.GetParentComponent())
    {
        BoxParent->UpdateSubBodiesKinematics();
    }
    const Speed::SBox BoxShape = OtherBox.MakeBox();
    const FVector SphereCenter = ParentComponent->GetPhysLocation();
    FVector ClosestPoint = FVector::ZeroVector;
    const float Separation = BoxShape.SphereOBBSeparation(
        BoxShape.Rot,
        BoxShape.AbsoluteCenter(),
        SphereCenter,
        GetRadius(),
        &ClosestPoint,
        bProductionNonpenetratingBoxContacts);
    // Project every negative signed separation. The blocker still carries a
    // measured numerical allowance, but production should minimize the state
    // before that allowance is evaluated.
    constexpr float ProjectionSlopCm = 0.0f;
    if (Separation >= -ProjectionSlopCm)
    {
        return false;
    }

    const FVector LocalCenter = BoxShape.Rot.UnrotateVector(
        SphereCenter - BoxShape.AbsoluteCenter());
    const FVector Extent = BoxShape.Extent();
    const bool bCenterInside =
        FMath::Abs(LocalCenter.X) <= Extent.X &&
        FMath::Abs(LocalCenter.Y) <= Extent.Y &&
        FMath::Abs(LocalCenter.Z) <= Extent.Z;
    FVector ProjectionNormal = bCenterInside
        ? (ClosestPoint - SphereCenter).GetSafeNormal()
        : (SphereCenter - ClosestPoint).GetSafeNormal();
    if (ProjectionNormal.IsNearlyZero())
    {
        ProjectionNormal = CurrentHit.ImpactNormal.GetSafeNormal();
    }
    if (ProjectionNormal.IsNearlyZero())
    {
        return false;
    }

    ParentComponent->SetPhysLocation(
        SphereCenter + ProjectionNormal *
            (-Separation + 5.0f * CollisionMargin()));
    ParentComponent->UpdateSubBodiesKinematics();
    return true;
}

bool USphereSubBody::ProjectOutOfWorldStatic()
{
    if (!IsWorldStaticProjectionEnabled() || !ParentComponent ||
		!IsMainSubBody() || !GetWorld())
    {
        return false;
    }

    constexpr int32 MaxProjectionPasses = 8;
    constexpr float DepthTieToleranceCm = 1.0e-6f;
    // FKinematicState publishes positions on a 0.01 cm Cartesian grid.
    // Half a quantum on all three axes can move a rounded point inward by
    // sqrt(3) * 0.005 cm along an arbitrary normal. Project an inflated
    // certificate shape so even a currently separated pose reserves enough
    // room for its subsequent quantization. Residual checks below keep using
    // the physical radius.
    constexpr float PublishedPoseQuantizationClearanceCm = 0.015f;
    const FCollisionShape ProjectionShape = FCollisionShape::MakeSphere(
        GetWorldStaticSupportRadius() + PublishedPoseQuantizationClearanceCm);
    FVector Center = ParentComponent->GetPhysLocation();
    FVector CorrectedVelocity = ParentComponent->GetPhysCOMVelocity();
    bool bMoved = false;

    FCollisionQueryParams QueryParams(
        SCENE_QUERY_STAT(IAmSpeedSphereWorldStaticProjection), false);
    QueryParams.bFindInitialOverlaps = true;
    if (const AActor* Owner = GetOwner())
    {
        QueryParams.AddIgnoredActor(Owner);
    }
    FCollisionObjectQueryParams ObjectQuery;
    ObjectQuery.AddObjectTypesToQuery(ECC_WorldStatic);

    for (int32 Pass = 0; Pass < MaxProjectionPasses; ++Pass)
    {
        TArray<FHitResult> Hits;
		Speed::Analytic::FWorldHit AnalyticHit;
		const Speed::PreparedExecution::FNativeSphereProjectionScope Projection(
			*this, *ParentComponent, Center, ProjectionShape.GetSphereRadius(), Pass);
		if (!Speed::Analytic::FStaticWorldQueryAudit::TryCompactAuthorityMulti(
			GetWorld(),
			Center, Center, FQuat::Identity,
			ProjectionShape,
			1ull << static_cast<uint8>(ECC_WorldStatic), Hits,
			&AnalyticHit, &Projection, UsesSolidEdges()))
		{
			Speed::Analytic::FStaticWorldQueryAudit::RecordLegacySweep();
			GetWorld()->SweepMultiByObjectType(Hits, Center, Center,
				FQuat::Identity, ObjectQuery,
				ProjectionShape, QueryParams);
		}
		Speed::Analytic::FStaticWorldQueryAudit::RecordMulti(
			Speed::Analytic::EStaticQuerySite::SpherePenetrationProjection,
			Center, Center, FQuat::Identity,
			ProjectionShape,
			1ull << static_cast<uint8>(ECC_WorldStatic), Hits);

        const FHitResult* DeepestHit = nullptr;
        for (const FHitResult& Hit : Hits)
        {
            if (!Hit.bStartPenetrating || Hit.PenetrationDepth <= 0.0f)
            {
                continue;
            }

            const bool bIsDeeper = !DeepestHit ||
                Hit.PenetrationDepth >
                    DeepestHit->PenetrationDepth + DepthTieToleranceCm;
            const bool bDepthTie = DeepestHit && FMath::IsNearlyEqual(
                Hit.PenetrationDepth,
                DeepestHit->PenetrationDepth,
                DepthTieToleranceCm);
            const uint32 HitId = Hit.Component.IsValid()
                ? Hit.Component->GetUniqueID() : 0u;
            const uint32 DeepestId = DeepestHit && DeepestHit->Component.IsValid()
                ? DeepestHit->Component->GetUniqueID() : 0u;
            if (bIsDeeper || (bDepthTie && HitId < DeepestId))
            {
                DeepestHit = &Hit;
            }
        }

        if (!DeepestHit)
        {
            break;
        }

        FVector ProjectionNormal = DeepestHit->Normal.GetSafeNormal();
        if (ProjectionNormal.IsNearlyZero())
        {
            ProjectionNormal = DeepestHit->ImpactNormal.GetSafeNormal();
        }
        if (ProjectionNormal.IsNearlyZero())
        {
            break;
        }

        const float PhysicalPenetrationDepth = FMath::Max(
            0.0f,
            DeepestHit->PenetrationDepth -
                PublishedPoseQuantizationClearanceCm - GetWorldStaticContactOffsetCm());
		if (WorldStaticPenetrationDiagnostics.bEnabled &&
			PhysicalPenetrationDepth > 0.0f)
		{
			++WorldStaticPenetrationDiagnostics.ProjectionInputSamples;
			if (PhysicalPenetrationDepth >
				WorldStaticPenetrationDiagnostics.MaximumProjectionInputDepthCm)
			{
				WorldStaticPenetrationDiagnostics.MaximumProjectionInputDepthCm =
					PhysicalPenetrationDepth;
				WorldStaticPenetrationDiagnostics.MaximumProjectionInputFrame =
					ParentComponent ? int32(ParentComponent->NumFrame()) : INDEX_NONE;
			}
		}

        const bool bVariableAnalyticNormal =
            AnalyticHit.bHit && AnalyticHit.bSurfaceNormalMayVary;
        FVector ProjectedCenter = Center;
        const double MaximumNormalAxis = FMath::Max3(
            FMath::Abs(ProjectionNormal.X),
            FMath::Abs(ProjectionNormal.Y),
            FMath::Abs(ProjectionNormal.Z));
        constexpr double AxisAlignedNormalTolerance = 1.0e-6;
        if (!bVariableAnalyticNormal &&
            MaximumNormalAxis >= 1.0 - AxisAlignedNormalTolerance)
        {
            const int32 Axis = FMath::Abs(ProjectionNormal.X) == MaximumNormalAxis
                ? 0
                : (FMath::Abs(ProjectionNormal.Y) == MaximumNormalAxis ? 1 : 2);
            const FVector TangentCenter =
                DeepestHit->ImpactPoint + ProjectionNormal * GetWorldStaticSupportRadius();
            constexpr double PositionQuantizationScale = 100.0;
            const double ScaledTangent =
                TangentCenter[Axis] * PositionQuantizationScale;
            const double NearestGridIndex = FMath::RoundToDouble(ScaledTangent);
            constexpr double GridAlignmentTolerance = 1.0e-5;
            const double OutwardGridIndex = FMath::IsNearlyEqual(
                ScaledTangent, NearestGridIndex, GridAlignmentTolerance)
                ? NearestGridIndex
                : (ProjectionNormal[Axis] > 0.0
                    ? FMath::CeilToDouble(ScaledTangent)
                    : FMath::FloorToDouble(ScaledTangent));
            ProjectedCenter[Axis] =
                OutwardGridIndex / PositionQuantizationScale;
        }
        else
        {
            // Variable-normal providers need the inflated certificate depth;
            // a non-axial plane uses the same conservative fallback because
            // Cartesian component rounding cannot represent its tangent plane
            // exactly.
            ProjectedCenter += ProjectionNormal *
                (DeepestHit->PenetrationDepth + CollisionMargin());
        }
        const float CorrectionDepth = FVector::DotProduct(
            ProjectedCenter - Center, ProjectionNormal);
        constexpr float ProjectionSlopCm = 1.0e-5f;
        if (CorrectionDepth <= ProjectionSlopCm)
        {
            break;
        }

        Center = ProjectedCenter;
        const float InwardSpeed = FVector::DotProduct(
            CorrectedVelocity, ProjectionNormal);
        const bool bSweptContactOwnsVelocity = bVariableAnalyticNormal &&
            CVarIAmSpeedSphereCurvedProjectionKeepsVelocity.GetValueOnAnyThread() != 0;
        if (InwardSpeed < 0.0f && !bSweptContactOwnsVelocity)
        {
            CorrectedVelocity -= InwardSpeed * ProjectionNormal;
        }
        bMoved = true;
    }

    if (bMoved)
    {
        ParentComponent->SetPhysLocation(Center);
        ParentComponent->SetPhysCOMVelocity(CorrectedVelocity);
    }

	if (WorldStaticPenetrationDiagnostics.bEnabled)
	{
		TArray<FHitResult> ResidualHits;
		if (!Speed::Analytic::FStaticWorldQueryAudit::TryCompactAuthorityMulti(
			GetWorld(),
			Center, Center, FQuat::Identity,
			FCollisionShape::MakeSphere(GetRadius()),
			1ull << static_cast<uint8>(ECC_WorldStatic), ResidualHits,
			nullptr, nullptr, UsesSolidEdges()))
		{
			Speed::Analytic::FStaticWorldQueryAudit::RecordLegacySweep();
			GetWorld()->SweepMultiByObjectType(ResidualHits, Center, Center,
				FQuat::Identity, ObjectQuery,
				FCollisionShape::MakeSphere(GetRadius()), QueryParams);
		}
		Speed::Analytic::FStaticWorldQueryAudit::RecordMulti(
			Speed::Analytic::EStaticQuerySite::SpherePenetrationResidual,
			Center, Center, FQuat::Identity,
			FCollisionShape::MakeSphere(GetRadius()),
			1ull << static_cast<uint8>(ECC_WorldStatic), ResidualHits);
		float MaximumResidualDepth = 0.0f;
		for (const FHitResult& ResidualHit : ResidualHits)
		{
			if (ResidualHit.bStartPenetrating)
			{
				MaximumResidualDepth = FMath::Max(
					MaximumResidualDepth, ResidualHit.PenetrationDepth);
			}
		}
		++WorldStaticPenetrationDiagnostics.ProjectionResidualSamples;
		if (MaximumResidualDepth >
			WorldStaticPenetrationDiagnostics.MaximumProjectionResidualDepthCm)
		{
			WorldStaticPenetrationDiagnostics.MaximumProjectionResidualDepthCm =
				MaximumResidualDepth;
			WorldStaticPenetrationDiagnostics.MaximumProjectionResidualFrame =
				ParentComponent ? int32(ParentComponent->NumFrame()) : INDEX_NONE;
		}
	}
    return bMoved;
}

void USphereSubBody::BeginWorldStaticPenetrationDiagnostics()
{
	WorldStaticPenetrationDiagnostics = FSphereWorldStaticPenetrationDiagnostics();
	WorldStaticPenetrationDiagnostics.bEnabled = true;
	WorldStaticPenetrationDiagnostics.StartFrame =
		ParentComponent ? int32(ParentComponent->NumFrame()) : INDEX_NONE;
}


//======================================================
// Helpers
//======================================================

FCollisionShape USphereSubBody::GetCollisionShape(float Inflation) const
{
    return FCollisionShape::MakeSphere(GetRadiusWithMargin());
}

SSphere USphereSubBody::MakeSphere() const
{
    const SKinematic& KS = Kinematics;
    SSphere SphereShape(
        KS.Location,
        GetRadiusWithMargin(),
        KS.Velocity,
        KS.Acceleration
    );
    SphereShape.bProductionNonpenetratingBoxContacts = bProductionNonpenetratingBoxContacts;
    return SphereShape;
}

SKinematic USphereSubBody::GetKinematicsFromOwner(const unsigned int& NumFrame) const
{
	SKinematic K;
    if (!ParentComponent)
    {
		return K;
    }

    return ParentComponent->GetKinematicsOfSubBody(*this, NumFrame);
}

float USphereSubBody::GetRadiusWithMargin() const
{
    return GetRadius() + CollisionMargin();
}

void USphereSubBody::ApplySphereBoxImpulse(
	const FVector& LinearImpulse,
	const FVector& WorldPoint,
	const FVector& ContactNormal,
	const float RelativeNormalSpeed,
	const SKinematic& SphereState,
	const SKinematic& BoxState)
{
	// SphereState can alias this subbody's live kinematics. Snapshot eligibility
	// before applying the rigid impulse.
	// The Aerial solve already uses the full physical contact arm and native
    // angular limits. Do not apply the old fitted torque reduction afterwards.
    const bool bEligible = !UsesAerialShotContactModel() &&
        IsTangentialContactArmEligible(SphereState, BoxState);

	ApplyImpulse(LinearImpulse, WorldPoint);

	if (!ParentComponent || !bEligible ||
		FMath::IsNearlyEqual(SphereBoxTangentialContactArmScale, 1.0f))
	{
		return;
	}

	const FVector N = ContactNormal.GetSafeNormal();
	if (N.IsNearlyZero())
	{
		return;
	}

	const FVector TangentialImpulse = LinearImpulse - FVector::DotProduct(LinearImpulse, N) * N;
	if (TangentialImpulse.IsNearlyZero())
	{
		return;
	}

	float Blend = 1.0f;
	if (SphereBoxTangentialContactArmFullSpeed > SphereBoxTangentialContactArmStartSpeed)
	{
		Blend = FMath::SmoothStep(
			0.0f,
			1.0f,
			FMath::Clamp(
				(RelativeNormalSpeed - SphereBoxTangentialContactArmStartSpeed) /
				(SphereBoxTangentialContactArmFullSpeed - SphereBoxTangentialContactArmStartSpeed),
				0.0f,
				1.0f));
	}
	const float EffectiveScale = FMath::Lerp(1.0f, SphereBoxTangentialContactArmScale, Blend);
	if (FMath::IsNearlyEqual(EffectiveScale, 1.0f))
	{
		return;
	}

	const FVector Lever = WorldPoint - ParentComponent->GetPhysCOM();
	const FVector TangentialDeltaW = ComputeWorldInvInertiaTensor().TransformVector(
		FVector::CrossProduct(Lever, TangentialImpulse));
	ParentComponent->SetPhysAngularVelocity(
		ParentComponent->GetPhysAngularVelocity() +
		(EffectiveScale - 1.0f) * TangentialDeltaW);
}

bool USphereSubBody::IsTangentialContactArmEligible(
	const SKinematic& SphereState,
	const SKinematic& BoxState) const
{
	const float SphereSpeed = SphereState.Velocity.Size();
	const float SphereAngularSpeed = SphereState.AngularVelocity.Size();
	const float BoxSpeed = BoxState.Velocity.Size();
	return !((SphereBoxTangentialArmMinSphereSpeed >= 0.0f &&
		SphereSpeed < SphereBoxTangentialArmMinSphereSpeed) ||
		(SphereBoxTangentialArmMaxSphereSpeed >= 0.0f &&
		SphereSpeed > SphereBoxTangentialArmMaxSphereSpeed) ||
		(SphereBoxTangentialArmMinSphereAngularSpeed >= 0.0f &&
		SphereAngularSpeed < SphereBoxTangentialArmMinSphereAngularSpeed) ||
		(SphereBoxTangentialArmMaxSphereAngularSpeed >= 0.0f &&
		SphereAngularSpeed > SphereBoxTangentialArmMaxSphereAngularSpeed) ||
		(SphereBoxTangentialArmMinBoxSpeed >= 0.0f &&
		BoxSpeed < SphereBoxTangentialArmMinBoxSpeed));
}

bool USphereSubBody::ShouldMaintainSphereBoxContact(
	const float RelativeNormalSpeed,
	const FVector& ContactNormal,
	const SKinematic& SphereState,
	const SKinematic& BoxState) const
{
	const FVector BoxUp = BoxState.Rotation.GetUpVector();
	if (IAmSpeedUnilateralRollingPairsEnabled())
	{
		// The geometric manifold is valid on faces, edges and corners. Its
		// acquisition is determined by the measured pre-impact normal speed;
		// later geometry and signed separation own release.
		return USpeedWorldSubsystem::ShouldAcquireUnilateralRollingPair(
			RelativeNormalSpeed);
	}

	const bool bHasSupportComponent =
		FMath::Abs(FVector::DotProduct(ContactNormal.GetSafeNormal(), BoxUp)) >= 0.2f;
	if (!bHasSupportComponent)
	{
		return false;
	}
	const bool bSlowSupport = RelativeNormalSpeed <= 50.0f &&
		BoxState.Velocity.Size() <= 100.0f;
	return bSlowSupport ||
		IsTangentialContactArmEligible(SphereState, BoxState);
}

bool USphereSubBody::ShouldSkipWheelSweep(const USWheelSubBody& Wheel) const
{
    return Wheel.LetsSpheresThrough();
}

FVector USphereSubBody::GetWheelRestAcceleration() const
{
    // The supports published at the end of the previous step, which also give the suspension force of this one.
    FVector Total = FVector::ZeroVector;
    for (const auto& Reference : GetExternalWheelSubBodies())
    {
        const USWheelSubBody* Wheel = Reference.Get();
        if (Wheel && Wheel->LetsSpheresThrough() && Wheel->IsOnGround() && Wheel->GetHit().SubBody.Get() == this)
            Total -= Wheel->GetHitContactNormal().GetSafeNormal() * Wheel->SphereRestAcceleration();
    }
    return Total;
}

bool USphereSubBody::ShouldSkipBoxSweep(const UBoxSubBody& Box) const
{
	// The box resolves sphere-box pairs first and can consume the pair for
	// this frame without changing the sphere's own ignored-component list.
	if (Box.USSubBody::ComponentHasBeenIgnored(*this))
	{
		return true;
	}

	UWorld* World = GetWorld();
	const USpeedWorldSubsystem* SpeedWorld = World
		? World->GetSubsystem<USpeedWorldSubsystem>()
		: nullptr;
	return SpeedWorld &&
		SpeedWorld->IsDynamicContactPairOwnedByRollingManifold(*this, Box);
}

FMatrix USphereSubBody::InitInvInertiaTensor() const
{
    // Inertia tensor for solid sphere: I = 2/5 m r^2
    const float I = (2.f / 5.f) * GetMass() * GetRadius() * GetRadius();
    const float InvI = I > KINDA_SMALL_NUMBER ? 1.f / I : 0.f;
    return FMatrix(
        FPlane(InvI, 0.f, 0.f, 0.f),
        FPlane(0.f, InvI, 0.f, 0.f),
        FPlane(0.f, 0.f, InvI, 0.f),
        FPlane(0.f, 0.f, 0.f, 1.f)
	);
}

FMatrix USphereSubBody::ComputeWorldInvInertiaTensor() const
{
    Speed::PreparedExecution::FStepScope::ObserveOrdinaryBodyInertiaValue(this,InvInertiaLocal,
        Speed::PreparedExecution::EOrdinaryBodyInertiaOrigin::SphereCachedOperator,FQuat::Identity);
    return InvInertiaLocal;
}

template <EShapeBodySetupHelper UpdateBodySetupAction, typename BodySetupType>
bool InvalidateOrUpdateSphereBodySetup(BodySetupType& ShapeBodySetup, bool bUseArchetypeBodySetup, float SphereRadius)
{
    check((bUseArchetypeBodySetup && UpdateBodySetupAction == EShapeBodySetupHelper::InvalidateSharingIfStale) || (!bUseArchetypeBodySetup && UpdateBodySetupAction == EShapeBodySetupHelper::UpdateBodySetup));
    check(ShapeBodySetup->AggGeom.SphereElems.Num() == 1);
    FKSphereElem* SphereElem = ShapeBodySetup->AggGeom.SphereElems.GetData();

    // check for mal formed values
    float Radius = SphereRadius;
    if (Radius < UE_KINDA_SMALL_NUMBER)
    {
        Radius = 0.1f;
    }

    if (UpdateBodySetupAction == EShapeBodySetupHelper::UpdateBodySetup)
    {
        // now set the PhysX data values
        SphereElem->Center = FVector::ZeroVector;
        SphereElem->Radius = Radius;
    }
    else
    {
        if (SphereElem->Radius != Radius)
        {
            ShapeBodySetup = nullptr;
            bUseArchetypeBodySetup = false;
        }
    }

    return bUseArchetypeBodySetup;
}

FPrimitiveSceneProxy* USphereSubBody::CreateSceneProxy()
{
    /** Represents a DrawLightRadiusComponent to the scene manager. */
    class FSphereSceneProxy final : public FPrimitiveSceneProxy
    {
    public:
        SIZE_T GetTypeHash() const override
        {
            static size_t UniquePointer;
            return reinterpret_cast<size_t>(&UniquePointer);
        }

        /** Initialization constructor. */
        FSphereSceneProxy(const USphereSubBody* InComponent)
            : FPrimitiveSceneProxy(InComponent)
            , bDrawOnlyIfSelected(InComponent->bDrawOnlyIfSelected)
            , SphereColor(InComponent->ShapeColor)
            , SphereRadius(InComponent->Radius)
            , LineThickness(InComponent->LineThickness)
        {
            bWillEverBeLit = false;
        }

        // FPrimitiveSceneProxy interface.

        virtual void GetDynamicMeshElements(const TArray<const FSceneView*>& Views, const FSceneViewFamily& ViewFamily, uint32 VisibilityMap, FMeshElementCollector& Collector) const override
        {
            QUICK_SCOPE_CYCLE_COUNTER(STAT_SphereSceneProxy_GetDynamicMeshElements);

            for (int32 ViewIndex = 0; ViewIndex < Views.Num(); ViewIndex++)
            {
                if (VisibilityMap & (1 << ViewIndex))
                {
                    const FSceneView* View = Views[ViewIndex];
                    FPrimitiveDrawInterface* PDI = Collector.GetPDI(ViewIndex);

                    const FMatrix& LocalToWorld = GetLocalToWorld();
                    const FLinearColor DrawSphereColor = GetViewSelectionColor(SphereColor, *View, IsSelected(), IsHovered(), false, IsIndividuallySelected());

                    // Taking into account the min and maximum drawing distance
                    const float DistanceSqr = (View->ViewMatrices.GetViewOrigin() - LocalToWorld.GetOrigin()).SizeSquared();
                    if (DistanceSqr < FMath::Square(GetMinDrawDistance()) || DistanceSqr > FMath::Square(GetMaxDrawDistance()))
                    {
                        continue;
                    }

                    float AbsScaleX = LocalToWorld.GetScaledAxis(EAxis::X).Size();
                    float AbsScaleY = LocalToWorld.GetScaledAxis(EAxis::Y).Size();
                    float AbsScaleZ = LocalToWorld.GetScaledAxis(EAxis::Z).Size();
                    float MinAbsScale = FMath::Min3(AbsScaleX, AbsScaleY, AbsScaleZ);

                    FVector ScaledX = LocalToWorld.GetUnitAxis(EAxis::X) * MinAbsScale;
                    FVector ScaledY = LocalToWorld.GetUnitAxis(EAxis::Y) * MinAbsScale;
                    FVector ScaledZ = LocalToWorld.GetUnitAxis(EAxis::Z) * MinAbsScale;

                    const int32 SphereSides = FMath::Clamp<int32>(SphereRadius / 4.f, 16, 64);
                    DrawCircle(PDI, LocalToWorld.GetOrigin(), ScaledX, ScaledY, DrawSphereColor, SphereRadius, SphereSides, SDPG_World, LineThickness);
                    DrawCircle(PDI, LocalToWorld.GetOrigin(), ScaledX, ScaledZ, DrawSphereColor, SphereRadius, SphereSides, SDPG_World, LineThickness);
                    DrawCircle(PDI, LocalToWorld.GetOrigin(), ScaledY, ScaledZ, DrawSphereColor, SphereRadius, SphereSides, SDPG_World, LineThickness);
                }
            }
        }

        virtual FPrimitiveViewRelevance GetViewRelevance(const FSceneView* View) const override
        {
            const bool bVisibleForSelection = !bDrawOnlyIfSelected || IsSelected();
            const bool bVisibleForShowFlags = true; // @TODO

            // Should we draw this because collision drawing is enabled, and we have collision
            const bool bShowForCollision = View->Family->EngineShowFlags.Collision && IsCollisionEnabled();

            FPrimitiveViewRelevance Result;
            Result.bDrawRelevance = (IsShown(View) && bVisibleForSelection && bVisibleForShowFlags) || bShowForCollision;
            Result.bDynamicRelevance = true;
            Result.bShadowRelevance = IsShadowCast(View);
            Result.bEditorPrimitiveRelevance = UseEditorCompositing(View);
            return Result;
        }

        virtual uint32 GetMemoryFootprint(void) const override { return(sizeof(*this) + GetAllocatedSize()); }
        uint32 GetAllocatedSize(void) const { return(FPrimitiveSceneProxy::GetAllocatedSize()); }

    private:
        const uint32				bDrawOnlyIfSelected : 1;
        const FColor				SphereColor;
        const float					SphereRadius;
        const float					LineThickness;
    };

    return new FSphereSceneProxy(this);
}

FBoxSphereBounds USphereSubBody::CalcBounds(const FTransform& LocalToWorld) const
{
    return FBoxSphereBounds(FVector::ZeroVector, FVector(Radius), Radius).TransformBy(LocalToWorld);
}

void USphereSubBody::UpdateBodySetup()
{
    if (PrepareSharedBodySetup<USphereSubBody>())
    {
        bUseArchetypeBodySetup = InvalidateOrUpdateSphereBodySetup<EShapeBodySetupHelper::InvalidateSharingIfStale>(ShapeBodySetup, bUseArchetypeBodySetup, Radius);
    }

    CreateShapeBodySetupIfNeeded<FKSphereElem>();

    if (!bUseArchetypeBodySetup)
    {
        InvalidateOrUpdateSphereBodySetup<EShapeBodySetupHelper::UpdateBodySetup>(ShapeBodySetup, bUseArchetypeBodySetup, Radius);
    }
}

void USphereSubBody::SetRadius(const float& NewRadius)
{
    Radius = NewRadius;
}

#if WITH_DEV_AUTOMATION_TESTS
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FIAmSpeedSphereStaticResponseWitnessTest,
    "IAmSpeed.Sphere.StaticResponseWitness",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FIAmSpeedSphereStaticResponseWitnessTest::RunTest(const FString& Parameters)
{
    const FVector Center(0.0, 4480.0, 405.0);
    const float Radius = 109.51f;
    const FVector N = FVector(0.0, -0.9905936416030726,
        0.13683653465198337).GetSafeNormal();
    const FVector T(0.0, N.Z, -N.Y);
    SHitResult Hit;
    Hit.bBlockingHit = true;
    Hit.SurfaceId = 1;
    Hit.bSurfaceNormalMayVary = true;
    Hit.ImpactNormal = N;
    for (const double ChordOffset : {-0.02, 0.0, 0.02})
    {
        Hit.ImpactPoint = Center - Radius * N + ChordOffset * T;
        const FVector OriginalWitness = Hit.ImpactPoint;
        const FVector Response = IAmSpeedSphereStaticResponsePoint(Center, Radius, Hit);
        const FVector Arm = Response - Center;
        TestTrue(TEXT("normal impulse has no artificial sphere torque"),
            FVector::CrossProduct(Arm, N).Size() < 1.0e-9);
        TestTrue(TEXT("sphere response lies at the physical radius"),
            FMath::Abs(Arm.Size() - Radius) < 1.0e-9);
        const double FrictionImpulsePerMass = 0.4 * Radius * 1.5;
        const FVector DeltaAngular = FVector::CrossProduct(Arm,
            FrictionImpulsePerMass * T) / (0.4 * Radius * Radius);
        TestTrue(TEXT("spin transfer is independent of chord witness offset"),
            FMath::Abs(DeltaAngular.X - 1.5) < 1.0e-9);
        TestTrue(TEXT("provider witness is preserved"), Hit.ImpactPoint == OriginalWitness);
    }
    // Static skin must not extend the physical torque arm, even for a flat
    // plane or an initial overlap. The mesh witness itself remains untouched.
    Hit.bSurfaceNormalMayVary = false;
    for (const bool bOverlap : {false, true})
    {
        Hit.bStartPenetrating = bOverlap;
        Hit.ImpactPoint = Center - (Radius + 1.9f) * N;
        const FVector Witness = Hit.ImpactPoint;
        const FVector Response = IAmSpeedSphereStaticResponsePoint(Center, Radius, Hit, 1.9f);
        TestTrue(TEXT("static skin retains physical response radius"),
            FMath::Abs((Response - Center).Size() - Radius) < 1.0e-9);
        TestTrue(TEXT("static skin retains actual surface witness"), Hit.ImpactPoint == Witness);
    }
    Hit.bSurfaceNormalMayVary = true;
    Hit.bStartPenetrating = true;
    TestTrue(TEXT("initial overlap keeps its measured MTD witness"),
        IAmSpeedSphereStaticResponsePoint(Center, Radius, Hit) == Hit.ImpactPoint);
    Hit.bStartPenetrating = false;
    Hit.bSurfaceNormalMayVary = false;
    TestTrue(TEXT("exact static primitive response remains unchanged"),
        IAmSpeedSphereStaticResponsePoint(Center, Radius, Hit) == Hit.ImpactPoint);
    Hit.bSurfaceNormalMayVary = true;
    Hit.SurfaceId = 0;
    TestTrue(TEXT("legacy and dynamic response remains unchanged"),
        IAmSpeedSphereStaticResponsePoint(Center, Radius, Hit) == Hit.ImpactPoint);
    return true;
}
#endif
