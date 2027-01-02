#include "IAmSpeed/Components/SpeedWheeledComponent.h"
#include "IAmSpeed/Base/CanonicalAngularPreparation.h"

#if !UE_BUILD_SHIPPING
#include "HAL/PlatformTime.h"
namespace RoofPostProfile
{
struct FCallbackRecord;
extern thread_local FCallbackRecord* CallbackCurrent;
void ObserveCallbackStage(uint32 stage,uint64 start);
}
#endif
#include "Components/SkeletalMeshComponent.h"
#include "Engine/Engine.h"
#include "IAmSpeed/World/ReplayInertWorld.h"
#include "IAmSpeed/World/Collision/PreparedNativeOwnerPoseMutation.h"
// Fill out your copyright notice in the Description page of Project Settings.

#include "IAmSpeed/Components/SpeedWheeledComponent.h"
#include "IAmSpeed/Controllers/PrivateInputFailureFile.h"
#include "IAmSpeed/Base/CarBumpCooldown.h"
#include "IAmSpeed/World/Simulation/ReplayFieldArchive.h"
#include "IAmSpeed/World/Simulation/ReplayBaseStateFields.h"
#include "IAmSpeed/Input/DrivingInputTargets.h"
#include "IAmSpeed/Components/SpeedWheeledSteeringMath.h"
#include "IAmSpeed/IAmSpeed.h"
#include "IAmSpeed/World/Simulation/CanonicalFrameContext.h"
#include "IAmSpeed/World/Simulation/CanonicalFrameDriver.h"
#include "IAmSpeed/World/Simulation/SimulationActorDiagnostics.h"
#include "ChaosVehicleManager.h"
#include "IAmSpeed/Base/SpeedConstant.h"
#include "IAmSpeed/SubBodies/Configs/WheelSubBodyConfig.h"
#include "IAmSpeed/SubBodies/Solid/BoxSubBody.h"
#include "IAmSpeed/SubBodies/Solid/SWheelSubBody.h"
#include "IAmSpeed/World/Subsystem/SpeedWorldSubsystem.h"
#include "IAmSpeed/World/Collision/BoxRestingSupport.h"
#include "IAmSpeed/Actors/SpeedCar.h"
#include "IAmSpeed/Components/SafeNetworkPhysicsComponent.h"
#include "ChaosVehicleWheel.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformProcess.h"
#include "HAL/PlatformTime.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "UObject/UnrealType.h"
#include "Misc/ScopeLock.h"
#include "EngineUtils.h"
#include "IAmSpeed/World/Simulation/SpeedPhysicsSimulation.h"
#include "IAmSpeed/Camera/SpeedCarCameraPresentation.h"
#include "Math/QuatRotationTranslationMatrix.h"

DEFINE_LOG_CATEGORY(WheelNetcodeLog);
DEFINE_LOG_CATEGORY(SpeedInputLog);

static TAutoConsoleVariable<float> CVarIAmSpeedWheelFrameNormalInputFullFraction(
	TEXT("p.IAmSpeed.WheelFrame.NormalInputFullFraction"),
	-1.0f,
	TEXT("Normal wheel-angle fraction at full input. Negative uses the component property; two negative values preserve inherited calibration. Nonnegative endpoints clamp between the inherited three-quarter-input fraction and 1. Active and residual handbrake bypass this option. Set only at a quiescent physics boundary."),
	ECVF_Default);

static TAutoConsoleVariable<float> CVarIAmSpeedWheelFrameNormalHalfInputFraction(
	TEXT("p.IAmSpeed.WheelFrame.NormalHalfInputFraction"),
	-1.0f,
	TEXT("Normal wheel-angle fraction at half input. Negative uses the component property; two negative values preserve inherited calibration. Nonnegative values clamp to [0.50,0.60]. Active and residual handbrake bypass this option. Change only at a quiescent physics boundary."),
	ECVF_Default);

static TAutoConsoleVariable<float> CVarIAmSpeedWheelFrameHandbrakeHalfInputFraction(
	TEXT("p.IAmSpeed.WheelFrame.HandbrakeHalfInputFraction"),
	-1.0f,
	TEXT("Handbrake angle fraction at decoded input 64/127. Negative uses the component property; a negative or nonfinite effective value preserves the current path. Nonnegative values clamp to [0.50,0.60]; correction vanishes at input 32/127 and 95/127. Only the handbrake endpoint of blend model 1 changes. Set before physics admission."),
	ECVF_Default);

static TAutoConsoleVariable<float> CVarIAmSpeedWheelFrameHandbrakeQuarterInputFraction(
	TEXT("p.IAmSpeed.WheelFrame.HandbrakeQuarterInputFraction"),
	-1.0f,
	TEXT("Handbrake angle fraction at decoded input 32/127. Negative uses the component property; a negative or nonfinite effective value preserves the current path. Nonnegative values clamp to [0.25,0.45]; correction vanishes at zero and input 64/127. Only the handbrake endpoint of blend model 1 changes. Set before physics admission."),
	ECVF_Default);

static TAutoConsoleVariable<float> CVarIAmSpeedWheelFrameSteeringRearLateralFrictionReverseScale(
	TEXT("p.IAmSpeed.WheelFrame.SteeringRearLateralFrictionReverseScale"),
	-1.0f,
	TEXT("Overrides only the normal rear steering scale while body-forward speed is negative. Negative preserves the shared forward/reverse scale. Handbrake is unchanged."),
	ECVF_Default);

static TAutoConsoleVariable<int32> CVarIAmSpeedWheelFrameUnsteeredAligningYawResidualDamping(
	TEXT("p.IAmSpeed.WheelFrame.UnsteeredAligningYawResidualDamping"),
	0,
	TEXT("Diagnostic A/B: 0 retains scaled correction; 1 preserves residual yaw damping with the slip-scaled target. Set before the run."),
	ECVF_Default);

static TAutoConsoleVariable<int32> CVarIAmSpeedHullContactContinuousAngularDrag(
	TEXT("p.IAmSpeed.Suspension.HullContactContinuousAngularDrag"),
	0,
	TEXT("Experimental: preserve small real hull-contact angular response through continuous air drag."));

static float SteeringInputCalibrationScale(const float Input)
{
	// RL steering capture calibration: preserve the signed input and apply the
	// same magnitude law to both turn directions. Values are fitted at the four
	// captured steering magnitudes (0.25, 0.50, 0.75 and 1.00).
	const float A = FMath::Abs(FMath::Clamp(Input, -1.0f, 1.0f));
	if (A <= 0.25f)
		return FMath::Lerp(1.0f, 1.10f, A / 0.25f);
	if (A <= 0.50f)
		return FMath::Lerp(1.10f, 1.08f, (A - 0.25f) / 0.25f);
	if (A <= 0.75f)
		return FMath::Lerp(1.08f, 1.00f, (A - 0.50f) / 0.25f);
	// Preserve the existing partial gains, but keep input * scale monotone.
	// A falling scale here previously made full input turn less than 75% input.
	// Identity above 75% also preserves the configured full-steer endpoint.
	return 1.0f;
}

// Optional component-specific handbrake contact-response denominator.
static TAutoConsoleVariable<int32> CVarIAmSpeedHBContactResponseModel(
	TEXT("p.IAmSpeed.WheelFrame.HBContactResponseModel"), -1,
	TEXT("Overrides WheelFrameHBContactResponseModel: negative uses the component property; 0 legacy, 1 mixed application/contact arms. Other values retain legacy."),
	ECVF_Default);

static TAutoConsoleVariable<int32> CVarIAmSpeedCovariantVehicleInertia(
	TEXT("p.IAmSpeed.VehicleInertia.CovariantFrame"), 1,
	TEXT("Covariant chassis-to-world inertia conversion. Default 1 is the retained vehicle model; 0 preserves the legacy conversion for comparison."),
	ECVF_Default);

static TAutoConsoleVariable<int32> CVarIAmSpeedDebugKinematics(
	TEXT("p.IAmSpeed.DebugKinematics"),
	0,
	TEXT("Logs wheeled component kinematic state each physics frame when non-zero."),
	ECVF_Default);

static TAutoConsoleVariable<int32> CVarIAmSpeedDebugSteering(
	TEXT("p.IAmSpeed.DebugSteering"),
	0,
	TEXT("Logs wheeled component steering state each physics frame when non-zero."),
	ECVF_Default);

static TAutoConsoleVariable<int32> CVarIAmSpeedDebugWheelFriction(
	TEXT("p.IAmSpeed.DebugWheelFriction"),
	0,
	TEXT("Logs aggregate wheel-frame drive and lateral friction forces each physics frame when non-zero."),
	ECVF_Default);

static TAutoConsoleVariable<int32> CVarIAmSpeedDebugWheelFrictionDetailed(
	TEXT("p.IAmSpeed.DebugWheelFrictionDetailed"),
	0,
	TEXT("Logs wheel-frame lateral friction inputs and impulses for every grounded wheel when non-zero."),
	ECVF_Default);

static TAutoConsoleVariable<float> CVarIAmSpeedWheelFrameLateralFrictionScale(
	TEXT("p.IAmSpeed.WheelFrame.LateralFrictionScale"),
	-1.0f,
	TEXT("Overrides WheelFrameLateralFrictionScale when >= 0. Negative values keep the Blueprint/component value."),
	ECVF_Default);

static TAutoConsoleVariable<float> CVarIAmSpeedWheelFrameZeroSteerLateralFrictionScale(
	TEXT("p.IAmSpeed.WheelFrame.ZeroSteerLateralFrictionScale"),
	-1.0f,
	TEXT("Overrides WheelFrameZeroSteerLateralFrictionScale when >= 0. Negative values keep the Blueprint/component value."),
	ECVF_Default);

static TAutoConsoleVariable<float> CVarIAmSpeedWheelFrameUnsteeredAligningYawMaxRate(
	TEXT("p.IAmSpeed.WheelFrame.UnsteeredAligningYawMaxRate"),
	-1.0f,
	TEXT("Diagnostic maximum yaw rate in rad/s generated by high lateral slip at zero steering."),
	ECVF_Default);

static TAutoConsoleVariable<float> CVarIAmSpeedWheelFrameUnsteeredAligningYawFullSlipSpeed(
	TEXT("p.IAmSpeed.WheelFrame.UnsteeredAligningYawFullSlipSpeed"),
	-1.0f,
	TEXT("Diagnostic lateral speed in cm/s that reaches the full unsteered aligning yaw rate."),
	ECVF_Default);

static TAutoConsoleVariable<float> CVarIAmSpeedWheelFrameUnsteeredAligningYawMinSlipSpeed(
	TEXT("p.IAmSpeed.WheelFrame.UnsteeredAligningYawMinSlipSpeed"),
	-1.0f,
	TEXT("Diagnostic lateral speed in cm/s below which unsteered aligning yaw is disabled."),
	ECVF_Default);

static TAutoConsoleVariable<float> CVarIAmSpeedWheelFrameUnsteeredAligningYawTimeConstant(
	TEXT("p.IAmSpeed.WheelFrame.UnsteeredAligningYawTimeConstant"),
	-1.0f,
	TEXT("Diagnostic response time in seconds for unsteered high-slip yaw alignment."),
	ECVF_Default);

static TAutoConsoleVariable<float> CVarIAmSpeedWheelFrameSteeringRearLateralFrictionScale(
	TEXT("p.IAmSpeed.WheelFrame.SteeringRearLateralFrictionScale"),
	-1.0f,
	TEXT("Overrides WheelFrameSteeringRearLateralFrictionScale when >= 0. Negative values keep the Blueprint/component value."),
	ECVF_Default);

static TAutoConsoleVariable<int32> CVarIAmSpeedWheelFrameClampLateralImpulse(
	TEXT("p.IAmSpeed.WheelFrame.ClampLateralImpulse"),
	-1,
	TEXT("Overrides bClampWheelFrameLateralImpulse when >= 0. Set 0 to leave wheel-frame lateral impulses unclamped."),
	ECVF_Default);
static TAutoConsoleVariable<float> CVarIAmSpeedWheelFrameLongitudinalScrubScale(
	TEXT("p.IAmSpeed.WheelFrame.LongitudinalScrubScale"),
	-1.0f,
	TEXT("Overrides WheelFrameLongitudinalScrubScale when >= 0. Negative values keep the Blueprint/component value."),
	ECVF_Default);

static TAutoConsoleVariable<int32> CVarIAmSpeedWheelFrameHandbrakeDriveModel(
	TEXT("p.IAmSpeed.WheelFrame.HandbrakeDriveModel"),
	0,
	TEXT("Experimental: retain signed engine throttle without opposition/coasting brake while raw handbrake is held in the wheel-frame model. 0 keeps inherited behavior."),
	ECVF_Default);

static TAutoConsoleVariable<float> CVarIAmSpeedWheelFrameHandbrakeDriveForceScale(
	TEXT("p.IAmSpeed.WheelFrame.HandbrakeDriveForceScale"),
	-1.0f,
	TEXT("Ground-engine traction multiplier at full handbrake, blended by the tire handbrake value while HandbrakeDriveModel is active. Negative uses WheelFrameHandbrakeDriveForceScale."),
	ECVF_Default);
static TAutoConsoleVariable<int32> CVarIAmSpeedWheelFrameHandbrakeDriveForceBlendModel(
	TEXT("p.IAmSpeed.WheelFrame.HandbrakeDriveForceBlendModel"),
	0,
	TEXT("Experimental drive-force scale onset: 0 blends by tire handbrake value; 1 applies the configured scale immediately while the raw-handbrake drive branch is selected."),
	ECVF_Default);

static TAutoConsoleVariable<int32> CVarIAmSpeedWheelFrameHandbrakeSupportProjectionGuard(
	TEXT("p.IAmSpeed.WheelFrame.HandbrakeSupportProjectionGuard"),
	0,
	TEXT("Experimental stricter support eligibility: reject canonical projection during raw/residual handbrake if an unconfirmed startup support would erase nonzero normal-axis angular motion. 0 keeps inherited eligibility."),
	ECVF_Default);

static TAutoConsoleVariable<int32> CVarIAmSpeedWheelFrameHandbrakeSteeringBlendModel(
	TEXT("p.IAmSpeed.WheelFrame.HandbrakeSteeringBlendModel"),
	0,
	TEXT("Experimental: blend the accepted normal commanded wheel angle into the handbrake wheel angle, without reconstructing normal curvature. 0 keeps inherited handbrake steering."),
	ECVF_Default);

static TAutoConsoleVariable<int32> CVarIAmSpeedWheelFrameHandbrakeFullInputCOMSpeedModel(
	TEXT("p.IAmSpeed.WheelFrame.HandbrakeFullInputCOMSpeedModel"),
	0,
	TEXT("Experimental bounded handbrake angle-endpoint ablation. 1 evaluates the full endpoint at COM planar speed, preserving physical input magnitudes <=0.75 and interpolating commanded angle monotonically above that anchor. 0 keeps inherited behavior. Freeze before physics admission; not an RL qualification."),
	ECVF_Default);

static TAutoConsoleVariable<float> CVarIAmSpeedWheelFrameHandbrakeLateralImpulseScale(
	TEXT("p.IAmSpeed.WheelFrame.HandbrakeLateralImpulseScale"),
	-1.0f,
	TEXT("Overrides WheelFrameHandbrakeLateralImpulseScale when >= 0. Negative values keep the Blueprint/component value."),
	ECVF_Default);

static TAutoConsoleVariable<float> CVarIAmSpeedWheelFrameHandbrakeFrontLateralFrictionFactor(
	TEXT("p.IAmSpeed.WheelFrame.HandbrakeFrontLateralFrictionFactor"),
	-1.0f,
	TEXT("Overrides the handbrake front lateral-friction curve when >= 0. Negative values keep the component curve."),
	ECVF_Default);

static TAutoConsoleVariable<float> CVarIAmSpeedWheelFrameHandbrakeRearLateralFrictionFactor(
	TEXT("p.IAmSpeed.WheelFrame.HandbrakeRearLateralFrictionFactor"),
	-1.0f,
	TEXT("Overrides the handbrake rear lateral-friction curve when >= 0. Negative values keep the component curve."),
	ECVF_Default);
static TAutoConsoleVariable<float> CVarIAmSpeedWheelFrameSteeringCurvatureScale(
	TEXT("p.IAmSpeed.WheelFrame.SteeringCurvatureScale"),
	-1.0f,
	TEXT("Overrides WheelFrameSteeringCurvatureScale when >= 0. Negative values keep the Blueprint/component value."),
	ECVF_Default);

static TAutoConsoleVariable<float> CVarIAmSpeedWheelFrameLateralForwardLossScale(
	TEXT("p.IAmSpeed.WheelFrame.LateralForwardLossScale"),
	-1.0f,
	TEXT("Overrides the WheelFrameLateralForwardLossScale multiplier when >= 0. Negative values keep the Blueprint/component value."),
	ECVF_Default);

static TAutoConsoleVariable<int32> CVarIAmSpeedWheelFrameTurnSummaryIntervalFrames(
	TEXT("p.IAmSpeed.WheelFrame.TurnSummaryIntervalFrames"),
	30,
	TEXT("Frame interval between WheelTurnSummary logs when wheel friction debug is enabled."),
	ECVF_Default);

static TAutoConsoleVariable<int32> CVarIAmSpeedWheelFrameDebugIntervalFrames(
	TEXT("p.IAmSpeed.WheelFrame.DebugIntervalFrames"),
	30,
	TEXT("Frame interval between detailed WheelFrameFriction logs when wheel friction debug is enabled."),
	ECVF_Default);

static TAutoConsoleVariable<float> CVarSkyLeagueSteeringTimeConstant(
	TEXT("p.SkyLeague.Steering.TimeConstant"),
	0.075f,
	TEXT("Time constant, in seconds, used to blend toward the steering target yaw velocity. Higher values make steering less twitchy."),
	ECVF_Default);

static TAutoConsoleVariable<float> CVarSkyLeagueSteeringYawScale(
	TEXT("p.SkyLeague.Steering.YawScale"),
	1.0f,
	TEXT("Scale applied to the target steering yaw velocity. Lower values increase the effective turn time without changing the turn radius curve."),
	ECVF_Default);
static TAutoConsoleVariable<float> CVarSkyLeagueSteeringThrottleTimeConstant(
	TEXT("p.SkyLeague.Steering.ThrottleTimeConstant"),
	0.85f,
	TEXT("Time constant used to reduce throttle acceleration while steering."),
	ECVF_Default);
static TAutoConsoleVariable<float> CVarSkyLeagueSteeringMinForwardSpeed(
	TEXT("p.SkyLeague.Steering.MinForwardSpeed"),
	0.01f,
	TEXT("Minimum absolute forward speed, in cm/s, required before ground steering starts."),
	ECVF_Default);

static TAutoConsoleVariable<float> CVarSkyLeagueSteeringReleaseInterpSpeed(
	TEXT("p.SkyLeague.Steering.ReleaseInterpSpeed"),
	16.0f,
	TEXT("Interp speed used to bring allowed steering side and yaw velocities back to zero when steering is released or the car is too slow."),
	ECVF_Default);

static TAutoConsoleVariable<float> CVarSkyLeagueSuspensionNormalBlend(
	TEXT("p.SkyLeague.Suspension.NormalBlend"),
	1.0f,
	TEXT("Blend between chassis up force direction (0) and contact normal force direction (1)."),
	ECVF_Default);

static TAutoConsoleVariable<float> CVarSkyLeagueSuspensionInvDotBlend(
	TEXT("p.SkyLeague.Suspension.InvDotBlend"),
	0.0f,
	TEXT("Blend between legacy dot scaling (0) and RocketSim-style inverse contact dot scaling (1)."),
	ECVF_Default);


static TAutoConsoleVariable<int32> CVarSkyLeagueSuspensionDebug(
	TEXT("p.SkyLeague.Suspension.Debug"),
	0,
	TEXT("Logs suspension force application when non-zero."),
	ECVF_Default);

const FName USpeedWheeledComponent::HitboxName = TEXT("Hitbox");
const TArray<FName> USpeedWheeledComponent::WheelNames = { TEXT("Wheel_0"), TEXT("Wheel_1"), TEXT("Wheel_2"), TEXT("Wheel_3")};
static float EvaluateLinearFloatCurve(const TArray<FVector2D>& Curve, const float Input, const float Fallback)
{
	if (Curve.Num() == 0)
	{
		return Fallback;
	}

	if (Input <= Curve[0].X)
	{
		return Curve[0].Y;
	}

	for (int32 Idx = 1; Idx < Curve.Num(); ++Idx)
	{
		if (Input <= Curve[Idx].X)
		{
			const float Denom = Curve[Idx].X - Curve[Idx - 1].X;
			if (FMath::Abs(Denom) <= KINDA_SMALL_NUMBER)
			{
				return Curve[Idx].Y;
			}
			const float T = (Input - Curve[Idx - 1].X) / Denom;
			return FMath::Lerp(Curve[Idx - 1].Y, Curve[Idx].Y, T);
		}
	}

	return Curve.Last().Y;
}

namespace
{
void ConfigureWheeledSpeedNetworkPhysicsSettings(UNetworkPhysicsSettingsDataAsset* DataAsset)
{
	if (!DataAsset)
	{
		return;
	}

	FStructProperty* SettingsProperty = FindFProperty<FStructProperty>(
		UNetworkPhysicsSettingsDataAsset::StaticClass(),
		TEXT("Settings"));
	if (!SettingsProperty)
	{
		return;
	}

	FNetworkPhysicsSettingsData* Settings = SettingsProperty->ContainerPtrToValuePtr<FNetworkPhysicsSettingsData>(DataAsset);
	if (!Settings)
	{
		return;
	}

	Settings->NetworkPhysicsComponentSettings.bOverrideEnableReliableFlow = true;
	Settings->NetworkPhysicsComponentSettings.bEnableReliableFlow = true;
	Settings->NetworkPhysicsComponentSettings.bOverrideRedundantInputs = true;
	Settings->NetworkPhysicsComponentSettings.RedundantInputs = 11;
	Settings->NetworkPhysicsComponentSettings.bOverrideRedundantRemoteInputs = true;
	Settings->NetworkPhysicsComponentSettings.RedundantRemoteInputs = 16;
	Settings->NetworkPhysicsComponentSettings.bOverrideRedundantStates = true;
	Settings->NetworkPhysicsComponentSettings.RedundantStates = 1;
	Settings->NetworkPhysicsComponentSettings.bOverrideCompareInputToTriggerRewind = true;
	Settings->NetworkPhysicsComponentSettings.bCompareInputToTriggerRewind = true;
	Settings->NetworkPhysicsComponentSettings.bOverrideCompareStateToTriggerRewind = true;
	Settings->NetworkPhysicsComponentSettings.bCompareStateToTriggerRewind = true;
	Settings->NetworkPhysicsComponentSettings.bOverrideAllowInputExtrapolation = true;
	Settings->NetworkPhysicsComponentSettings.bAllowInputExtrapolation = true;
	Settings->NetworkPhysicsComponentSettings.bOverrideApplyDataInsteadOfMergeData = true;
	Settings->NetworkPhysicsComponentSettings.bApplyDataInsteadOfMergeData = true;

	// Simulated Proxy settings
	Settings->NetworkPhysicsComponentSettings.bOverrideApplySimProxyInputAtRuntime = true;
	Settings->NetworkPhysicsComponentSettings.bApplySimProxyInputAtRuntime = true;
	Settings->NetworkPhysicsComponentSettings.bOverridebCompareStateToTriggerRewindIncludeSimProxies = true;
	Settings->NetworkPhysicsComponentSettings.bCompareStateToTriggerRewindIncludeSimProxies = true;
	Settings->NetworkPhysicsComponentSettings.bOverrideApplySimProxyStateAtRuntime = true;
	Settings->NetworkPhysicsComponentSettings.bApplySimProxyStateAtRuntime = true;

	// Resimulation settings
	Settings->GeneralSettings.bOverrideSimProxyRepMode = true;
	Settings->GeneralSettings.SimProxyRepMode = EPhysicsReplicationMode::Resimulation;

	DataAsset->MarkUninitialized();
}

float GetSmishSpeedFromTimeTurning_DecelFromMax(const float Time)
{
	if (Time >= 7.5f)
		return 1234.0f;

	if (Time >= 4.5f)
		return 1272.889f - 5.185f * Time;

	if (Time >= 4.0f)
		return 1380.0f - 27.5f * Time;

	if (Time >= 3.2f)
		return 1530.0f - 65.0f * Time;

	if (Time >= 2.6f)
		return 1743.333f - 131.667f * Time;

	if (Time >= 1.3f)
		return 2247.0f - 325.384615f * Time;

	if (Time >= 0.3f)
		return 2344.0f - 400.0f * Time;

	if (Time >= 0.1f)
		return 2323.0f - 330.0f * Time;

	if (Time > 0.0f)
		return 2300.0f - 100.0f * Time;

	return 2300.0f;
}

float GetSmishSpeedFromTimeTurning_AccelFromZero(const float Time)
{
	return 1234.0f * (1.0f - FMath::Exp(-Time / 0.74704f));
}

float GetSmishTurnTargetSpeed(
	const float Time,
	const float TurnStartForwardSpeed
)
{
	constexpr float SteerEquilibriumSpeed = 1234.0f;

	if (TurnStartForwardSpeed > SteerEquilibriumSpeed)
	{
		return GetSmishSpeedFromTimeTurning_DecelFromMax(Time);
	}

	return GetSmishSpeedFromTimeTurning_AccelFromZero(Time);
}
}

USpeedWheeledComponent::USpeedWheeledComponent(const FObjectInitializer& ObjectInitializer) :
	Super(ObjectInitializer)
{
	SetIsReplicatedByDefault(true);

	InitChaosVehicle();
	InitNetwork();

	SetEngineFPS(Speed::SimUtils::ComputePhysicsFPS(UPhysicsSettings::Get()->AsyncFixedTimeStepSize));
	GravityZ = GetDefault<UPhysicsSettings>()->DefaultGravityZ;
	MinNbFramesBeforeCanMove = TimeBeforeCanMove * EngineFPS;
	WheeledPhysicsState.nbFramesbeforeCanMove = MinNbFramesBeforeCanMove;
	BasePhysicsState.bIsFrozen = true;

	SetSubBodies(CreateSubBodies());
	if (SubBodies.Num() > 0)
	{
		HitboxSubBody = CastChecked<UBoxSubBody>(SubBodies[0]);
	}

	for (USSubBody* SubBody : SubBodies)
	{
		if (USWheelSubBody* WheelSubBody = Cast<USWheelSubBody>(SubBody))
		{
			WheelSubBodies.Add(WheelSubBody);
		}
	}
}

void USpeedWheeledComponent::OnRegister()
{
    Super::OnRegister();
    AActor* Actor=GetOwner();
    if(!Actor || Actor->IsTemplate() || !Actor->GetRootComponent())return;
    // Nested native shapes must participate in the actor's scene/component
    // lifecycle too. Keep all authored geometry. An explicit parent is kept
    // (the shape resolves a template parent on its own registration).
    for(USSubBody* Shape:SubBodies)
    {
        if(!Shape || Shape->IsTemplate() || Shape->GetOwner()!=Actor)continue;
        Actor->AddOwnedComponent(Shape);
        if(!Shape->GetAttachParent())Shape->SetupAttachment(Actor->GetRootComponent());
        if(!Shape->IsRegistered())Shape->RegisterComponent();
    }
}

void USpeedWheeledComponent::ResolveFixedCenterOfMassFromConfiguration()
{
	// Keep the same precedence and zero fallback as SetOwner.
	if (!CenterOfMassOverride.IsNearlyZero())
	{
		CenterOfMass = CenterOfMassOverride;
	}
	else
	{
		CenterOfMassOverride = CenterOfMass;
	}
	bEnableCenterOfMassOverride = true;
}

void USpeedWheeledComponent::SetOwner(AActor* NewOwner)
{
	if (NewOwner == nullptr)
	{
		return;
	}
	SpeedCarOwner = Cast<ASpeedCar>(NewOwner);
	ResolveFixedCenterOfMassFromConfiguration();
	SetPhysRotation(NewOwner->GetActorRotation().Quaternion());
	SetPhysLocation(NewOwner->GetActorLocation());	// init sub-bodies
	if (SubBodies.Num() > 0)
	{
		HitboxSubBody = Cast<UBoxSubBody>(SubBodies[0]);
	}

	WheelSubBodies.Empty();
	for (USSubBody* SubBody : SubBodies)
	{
		if (USWheelSubBody* WheelSubBody = Cast<USWheelSubBody>(SubBody))
		{
			WheelSubBodies.Add(WheelSubBody);
		}
	}

	BindWheelSimulationPointers();

	// init all sub-bodies with the owner
	HitboxSubBody->Initialize(this);
	for (auto& WheelSubBody : WheelSubBodies)
	{
		WheelSubBody->Initialize(this);
	}
	// The hitbox owns the rigid body's inertia convention. Reuse that tensor so
	// custom hitboxes and the vehicle force solvers cannot disagree.
	CarLocalInvI = HitboxSubBody->ComputeChassisLocalInvInertiaTensor();

	UpdateSubBodiesKinematics();

	// start physics thread
	SetAsyncPhysicsTickEnabled(true);
	// Register in SpeedWorldSubsystem
	if (UWorld* World = GetWorld())
	{
		if (USpeedWorldSubsystem* SpeedWorldSubsystem = World->GetSubsystem<USpeedWorldSubsystem>())
		{
			SpeedWorldSubsystem->RegisterSpeedComponent(this);
		}
	}
}

bool USpeedWheeledComponent::ValidateSimulationBindings(FString& OutReason) const
{
	const Chaos::FSimpleWheeledVehicle* Vehicle = SkySimulation ? SkySimulation->PVehicle.Get() : nullptr;
	const int32 Count = WheelSubBodies.Num();
	if (!Vehicle || Count <= 0 || Count > int32(UE_ARRAY_COUNT(WheeledPhysicsState.SuspensionLastDisplacement))
		|| Count != WheelSetups.Num() || Count != Wheels.Num()
		|| Count != Vehicle->Wheels.Num() || Count != Vehicle->Suspension.Num())
	{
		OutReason = FString::Printf(
			TEXT("component=%s ordinal=-1 idx=-1 vehicle=%p subbodies=%d setups=%d configurations=%d wheel_sims=%d suspension_sims=%d state_capacity=%d"),
			*GetPathName(), Vehicle, Count, WheelSetups.Num(), Wheels.Num(),
			Vehicle ? Vehicle->Wheels.Num() : 0, Vehicle ? Vehicle->Suspension.Num() : 0,
			int32(UE_ARRAY_COUNT(WheeledPhysicsState.SuspensionLastDisplacement)));
		return false;
	}
	for (int32 Ordinal = 0; Ordinal < Count; ++Ordinal)
	{
		const USWheelSubBody* Wheel = WheelSubBodies[Ordinal].Get();
		const auto* ExpectedWheel = &Vehicle->Wheels[Ordinal];
		const auto* ExpectedSuspension = &Vehicle->Suspension[Ordinal];
		const UChaosVehicleWheel* ExpectedConfiguration = Wheels[Ordinal].Get();
		if (!Wheel || Wheel->Idx() != Ordinal || Wheel->GetParentComponent() != this
			|| !ExpectedConfiguration || !WheelSetups[Ordinal].WheelClass
			|| Wheel->GetChaosWheelConfiguration() != ExpectedConfiguration
			|| Wheel->GetWheelSim() != ExpectedWheel || Wheel->GetSuspensionSim() != ExpectedSuspension)
		{
			OutReason = FString::Printf(
				TEXT("component=%s ordinal=%d idx=%d body=%p parent=%p expected_parent=%p wheel=%p expected_wheel=%p suspension=%p expected_suspension=%p configuration=%p expected_configuration=%p"),
				*GetPathName(), Ordinal, Wheel ? Wheel->Idx() : INDEX_NONE, Wheel,
				Wheel ? Wheel->GetParentComponent() : nullptr, static_cast<const ISpeedComponent*>(this),
				Wheel ? Wheel->GetWheelSim() : nullptr, ExpectedWheel,
				Wheel ? Wheel->GetSuspensionSim() : nullptr, ExpectedSuspension,
				Wheel ? Wheel->GetChaosWheelConfiguration() : nullptr, ExpectedConfiguration);
			return false;
		}
	}
	return true;
}

void USpeedWheeledComponent::SetupVehicle(TUniquePtr<Chaos::FSimpleWheeledVehicle>& PVehicle)
{
	Super::SetupVehicle(PVehicle);
	SetupSpeedSuspension(PVehicle);
	// This is the first lifecycle point where the newly constructed vehicle
	// owns all four wheel and suspension simulations. SetOwner can run while
	// SkySimulation still has no PVehicle, so binding there alone leaves each
	// wheel at index -1 for the first canonical frame.
	BindWheelSimulationPointers(PVehicle.Get());
}

void USpeedWheeledComponent::BindWheelSimulationPointers()
{
	BindWheelSimulationPointers(
		SkySimulation && SkySimulation->PVehicle
			? SkySimulation->PVehicle.Get()
			: nullptr);
}

void USpeedWheeledComponent::BindWheelSimulationPointers(
	Chaos::FSimpleWheeledVehicle* PVehicle)
{
	if (!PVehicle)
	{
		ClearWheelSimulationPointers();
		return;
	}

	const int32 NumBindings = FMath::Min3(
		WheelSubBodies.Num(),
		PVehicle->Wheels.Num(),
		PVehicle->Suspension.Num());
	UE_LOG(LogTemp, Warning, TEXT("[WheelSuspensionBinding] subbodies=%d vehicle_wheels=%d vehicle_suspensions=%d bindings=%d component_wheels=%d"),
		WheelSubBodies.Num(), PVehicle->Wheels.Num(),
		PVehicle->Suspension.Num(), NumBindings, Wheels.Num());
	for (int32 WheelIdx = 0; WheelIdx < WheelSubBodies.Num(); ++WheelIdx)
	{
		USWheelSubBody* WheelSubBody = WheelSubBodies[WheelIdx].Get();
		if (!WheelSubBody)
		{
			continue;
		}

		WheelSubBody->SetIdx(WheelIdx);
		if (WheelIdx < NumBindings)
		{
			if (Wheels.IsValidIndex(WheelIdx))
			{
				WheelSubBody->SetChaosWheel(Wheels[WheelIdx].Get());
			}
			WheelSubBody->SetWheelSim(&PVehicle->Wheels[WheelIdx]);
			WheelSubBody->SetSuspensionSim(&PVehicle->Suspension[WheelIdx]);
		}
		else
		{
			WheelSubBody->SetChaosWheel(nullptr);
			WheelSubBody->SetWheelSim(nullptr);
			WheelSubBody->SetSuspensionSim(nullptr);
		}
	}
}

void USpeedWheeledComponent::ClearWheelSimulationPointers()
{
	for (USWheelSubBody* WheelSubBody : WheelSubBodies)
	{
		if (!WheelSubBody)
		{
			continue;
		}
		WheelSubBody->SetWheelSim(nullptr);
		WheelSubBody->SetSuspensionSim(nullptr);
	}
}

void USpeedWheeledComponent::SetupSpeedSuspension(TUniquePtr<Chaos::FSimpleWheeledVehicle>& PVehicle)
{
	if (!PVehicle.IsValid() || PVehicle->Suspension.Num() == 0 || WheelSubBodies.Num() == 0)
	{
		return;
	}

	const int32 NumSuspensions = FMath::Min(PVehicle->Suspension.Num(), WheelSubBodies.Num());
	TArray<float> SprungMasses;
	SprungMasses.Init(PhysMass / FMath::Max(1, NumSuspensions), NumSuspensions);

	if (NumSuspensions == 4)
	{
		TArray<int32> FrontWheelIndices;
		TArray<int32> RearWheelIndices;
		double MinX = TNumericLimits<double>::Max();
		double MaxX = TNumericLimits<double>::Lowest();

		for (int32 WheelIdx = 0; WheelIdx < NumSuspensions; ++WheelIdx)
		{
			const USWheelSubBody* WheelSubBody = WheelSubBodies[WheelIdx].Get();
			if (!WheelSubBody)
			{
				continue;
			}

			const double X = static_cast<double>(WheelSubBody->GetLocalOffset().X);
			MinX = FMath::Min(MinX, X);
			MaxX = FMath::Max(MaxX, X);
		}

		if (MaxX - MinX > KINDA_SMALL_NUMBER)
		{
			const double MidX = 0.5 * (MinX + MaxX);
			double FrontX = 0.0;
			double RearX = 0.0;

			for (int32 WheelIdx = 0; WheelIdx < NumSuspensions; ++WheelIdx)
			{
				const USWheelSubBody* WheelSubBody = WheelSubBodies[WheelIdx].Get();
				if (!WheelSubBody)
				{
					continue;
				}

				const double X = static_cast<double>(WheelSubBody->GetLocalOffset().X);
				if (X >= MidX)
				{
					FrontWheelIndices.Add(WheelIdx);
					FrontX += X;
				}
				else
				{
					RearWheelIndices.Add(WheelIdx);
					RearX += X;
				}
			}

			if (FrontWheelIndices.Num() > 0 && RearWheelIndices.Num() > 0)
			{
				FrontX /= FrontWheelIndices.Num();
				RearX /= RearWheelIndices.Num();

				const double TotalMass = static_cast<double>(PhysMass);
				const double CenterX = static_cast<double>(CenterOfMass.X);
				const double FrontMass = FMath::Clamp(TotalMass * (CenterX - RearX) / (FrontX - RearX), 0.0, TotalMass);
				const double RearMass = TotalMass - FrontMass;

				auto AssignAxleMass = [this, &SprungMasses](const TArray<int32>& AxleWheelIndices, const double AxleMass)
				{
					if (AxleWheelIndices.Num() == 0)
					{
						return;
					}

					if (AxleWheelIndices.Num() != 2)
					{
						const float MassPerWheel = static_cast<float>(AxleMass / AxleWheelIndices.Num());
						for (const int32 WheelIdx : AxleWheelIndices)
						{
							SprungMasses[WheelIdx] = MassPerWheel;
						}
						return;
					}

					const int32 WheelIdxA = AxleWheelIndices[0];
					const int32 WheelIdxB = AxleWheelIndices[1];
					const double YA = static_cast<double>(WheelSubBodies[WheelIdxA]->GetLocalOffset().Y);
					const double YB = static_cast<double>(WheelSubBodies[WheelIdxB]->GetLocalOffset().Y);
					const double CenterY = static_cast<double>(CenterOfMass.Y);

					if (FMath::Abs(YA - YB) <= KINDA_SMALL_NUMBER)
					{
						SprungMasses[WheelIdxA] = static_cast<float>(0.5 * AxleMass);
						SprungMasses[WheelIdxB] = static_cast<float>(0.5 * AxleMass);
						return;
					}

					const double MassA = FMath::Clamp(AxleMass * (CenterY - YB) / (YA - YB), 0.0, AxleMass);
					SprungMasses[WheelIdxA] = static_cast<float>(MassA);
					SprungMasses[WheelIdxB] = static_cast<float>(AxleMass - MassA);
				};

				AssignAxleMass(FrontWheelIndices, FrontMass);
				AssignAxleMass(RearWheelIndices, RearMass);
			}
		}
	}

	for (int32 WheelIdx = 0; WheelIdx < NumSuspensions; ++WheelIdx)
	{
		USWheelSubBody* WheelSubBody = WheelSubBodies[WheelIdx].Get();
		if (!WheelSubBody)
		{
			continue;
		}

		Chaos::FSimpleSuspensionSim& Suspension = PVehicle->Suspension[WheelIdx];
		const float SpringRate = WheelSubBody->SuspensionSpringRateCm();
		const float DampingReboundRatio = WheelSubBody->GetSuspensionDampingReboundRatio();
		const float DampingCompressionRatio = WheelSubBody->GetSuspensionDampingCompressionRatio();
		const float SprungMass = FMath::Max(SprungMasses[WheelIdx], KINDA_SMALL_NUMBER);
		const float ReboundDamping = WheelSubBody->UsesDirectSuspensionDamping()
			? WheelSubBody->SuspensionReboundDamping()
			: static_cast<float>(FMath::RoundToInt(DampingReboundRatio * 2.0f *
				FMath::Sqrt(SpringRate * SprungMass) * 100.0f)) / 100.0f;
		const float CompressionDamping = WheelSubBody->UsesDirectSuspensionDamping()
			? WheelSubBody->SuspensionCompressionDamping()
			: static_cast<float>(FMath::RoundToInt(DampingCompressionRatio * 2.0f *
				FMath::Sqrt(SpringRate * SprungMass) * 100.0f)) / 100.0f;

		Suspension.AccessSetup().SpringRate = SpringRate;
		Suspension.AccessSetup().DampingRatio = DampingReboundRatio;
		if (WheelSubBody->HasConfiguredSuspensionTravel())
		{
			Suspension.AccessSetup().SuspensionMaxDrop = WheelSubBody->SuspensionMaxDrop();
			Suspension.AccessSetup().SuspensionMaxRaise = WheelSubBody->SuspensionMaxRaise();
		}
		Suspension.AccessSetup().MaxLength =
			Suspension.Setup().SuspensionMaxDrop + Suspension.Setup().SuspensionMaxRaise;
		Suspension.AccessSetup().ReboundDamping = ReboundDamping;
		Suspension.AccessSetup().CompressionDamping = CompressionDamping;
		const float RestingForce = SprungMass * -GetGravityZ();
		Suspension.AccessSetup().RestingForce = RestingForce;
		// Keep the configuration-facing value away from the live Chaos setup,
		// whose state is owned and mutated by the simulation thread.
		WheelSubBody->ConfigureStaticSpringCompression(RestingForce);
		Suspension.SetLocalRestingPosition(WheelSubBody->GetLocalOffset());

		if (PVehicle->Wheels.IsValidIndex(WheelIdx))
		{
			PVehicle->Wheels[WheelIdx].SetMassPerWheel(WheelSubBody->GetMass());
		}

#if !(UE_BUILD_SHIPPING)
		// UE_LOG(WheelSubBodyLog, Warning, TEXT("[SpeedSuspensionSetup] WheelSubBody %d Suspension parameters: MaxLength= %.2f, SpringRate= %.2f, SprungMass= %.2f, WheelMass= %.2f, CompressionDamping= %.2f, ReboundDamping= %.2f"),
		//	WheelIdx, Suspension.Setup().MaxLength, Suspension.Setup().SpringRate, SprungMass, WheelSubBody->GetMass(), Suspension.Setup().CompressionDamping, Suspension.Setup().ReboundDamping);
#endif
	}
}
ASpeedCar* USpeedWheeledComponent::GetSpeedCarOwner() const
{
	return SpeedCarOwner;
}

bool USpeedWheeledComponent::ShouldCreatePhysicsState() const
{
    if (Speed::ReplayIsolation::IsInertReplayWorld(GetWorld())) return false;
    return Super::ShouldCreatePhysicsState();
}
void USpeedWheeledComponent::OnCreatePhysicsState()
{
	if (Speed::ReplayIsolation::IsInertReplayWorld(GetWorld()))
	{ Speed::ReplayIsolation::FailInertReplayBootstrap(*GetWorld(),TEXT("unexpected IAS wheeled physics-state creation in inert replay")); return; }
	// =========> START OVERLOAD Chaos prediction here
	UPawnMovementComponent::OnCreatePhysicsState();

	VehicleSetupTag = FChaosVehicleManager::VehicleSetupTag;

	// only create Physics vehicle in game
	UWorld* World = GetWorld();
	if (World->IsGameWorld())
	{
		if (FPhysScene* PhysScene = World->GetPhysicsScene())
		{
		if (FChaosVehicleManager::GetVehicleManagerFromScene(PhysScene))
		{
			// CreateVehicle builds suspension load caches before BeginPlay/SetOwner.
			ResolveFixedCenterOfMassFromConfiguration();
			CreateVehicle();
			BindWheelSimulationPointers();
			FixupSkeletalMesh();
				VehicleSimulationPT->PVehicle->bSuspensionEnabled = bSuspensionEnabled;
				VehicleSimulationPT->PVehicle->bWheelFrictionEnabled = bWheelFrictionEnabled;
				VehicleSimulationPT->PVehicle->bMechanicalSimEnabled = bMechanicalSimEnabled;

				if (PVehicleOutput)
				{
					FChaosVehicleManager* VehicleManager = FChaosVehicleManager::GetVehicleManagerFromScene(PhysScene);
					VehicleManager->AddVehicle(this);
				}
			}
		}
	}

	FBodyInstance* BodyInstance = nullptr;
	if (USkeletalMeshComponent* SkeletalMesh = GetSkeletalMesh())
	{
		// this line was causing the server wheel positions to not be updated - this is already a user property so don't override it here and leave it to user to select the right option for their scenario
		//SkeletalMesh->VisibilityBasedAnimTickOption = EVisibilityBasedAnimTickOption::OnlyTickPoseWhenRendered;
		BodyInstance = &SkeletalMesh->BodyInstance;
	}
	// =========> END OVERLOAD Chaos pediction here

	// only create data history in game
	if (World->IsGameWorld())
	{
		if (SNetworkSettings && !SNetworkSettings->IsRegistered())
		{
			SNetworkSettings->RegisterComponent();
		}
		if (SNetworkPhysicsComponent)
		{
			if (!SNetworkPhysicsComponent->IsRegistered())
			{
				SNetworkPhysicsComponent->RegisterComponent();
			}
			SNetworkPhysicsComponent->CreateDataHistory<FPhysicsSpeedTraits>(this);
		}
		if (WheeledNetworkPhysicsComponent)
		{
			if (!WheeledNetworkPhysicsComponent->IsRegistered())
			{
				WheeledNetworkPhysicsComponent->RegisterComponent();
			}
			WheeledNetworkPhysicsComponent->CreateDataHistory<FPhysicsWheeledTraits>(this);
		}
	}
	if (bOwnedRecreationBoundary)
	{
		// A live RecreatePhysicsState keeps the same adapter identity and input
		// binding. The worker has been parked across the whole storage gap.
		ASpeedPhysicsSimulation* Driver = RecreationDriver.Get();
		if (!Driver || !Driver->IsOwnedBoundaryServiceSuspended())
			UE_LOG(SpeedInputLog, Fatal, TEXT("Physics recreation lost its exclusive worker boundary"));
		FString Reason;
		if (!ValidateSimulationBindings(Reason))
			UE_LOG(SpeedInputLog, Fatal, TEXT("Recreated physics state rejected before worker resume: %s"), *Reason);
		bOwnedRecreationBoundary = false;
		RecreationDriver.Reset();
		Driver->ResumeOwnedBoundaryService();
		if (bResumeAfterPhysicsRecreation) Driver->ResumeOwnedSimulation();
		bResumeAfterPhysicsRecreation = false;
	}
	else if (HasBegunPlay() && !bWheeledEndPlayTeardown && bSpeedWorldAdapterRetiredForTeardown)
	{
		// RecreatePhysicsState is also used on a live component. Admit its new
		// wheel storage only after the replacement physics state is complete.
		if (UWorld* CurrentWorld = GetWorld())
			if (USpeedWorldSubsystem* Subsystem = CurrentWorld->GetSubsystem<USpeedWorldSubsystem>())
			{
				Subsystem->RegisterSpeedComponent(this);
				Subsystem->ApplyPendingOps();
				if (!Subsystem->GetSimulationStableId(*this))
					UE_LOG(SpeedInputLog, Fatal, TEXT("Recreated wheeled adapter was not admitted"));
				bSpeedWorldAdapterRetiredForTeardown = false;
			}
		if (bResumeAfterPhysicsRecreation)
			if (UWorld* CurrentWorld = GetWorld())
				for (TActorIterator<ASpeedPhysicsSimulation> It(CurrentWorld); It; ++It)
				{ It->ResumeOwnedSimulation(); break; }
		bResumeAfterPhysicsRecreation = false;
	}
}

void USpeedWheeledComponent::BeginPlay()
{
	bWheeledEndPlayTeardown = false;
	bSpeedWorldAdapterRetiredForTeardown = false;
	Super::BeginPlay();
}

bool USpeedWheeledComponent::RetireSpeedWorldAdapterBeforeTeardown()
{
	check(IsInGameThread());
	if (bSpeedWorldAdapterRetiredForTeardown) return true;
	if (UWorld* World = GetWorld())
		if (USpeedWorldSubsystem* Subsystem = World->GetSubsystem<USpeedWorldSubsystem>())
		{
			Subsystem->UnregisterSpeedComponent(this);
			Subsystem->ApplyPendingOps();
			if (Subsystem->GetSimulationStableId(*this) != 0) return false;
		}
	bSpeedWorldAdapterRetiredForTeardown = true;
	return true;
}

bool USpeedWheeledComponent::RetireRemoteInputAtPausedBoundary(const uint32 TimeoutMilliseconds)
{
	check(IsInGameThread());
	// The paused worker keeps servicing its boundary, which answers this request.
	bInputRetirementRequested.store(true, std::memory_order_release);
	const double Deadline = FPlatformTime::Seconds() + double(TimeoutMilliseconds) / 1000.0;
	while (!bInputRetirementCompleted.load(std::memory_order_acquire))
	{
		if (FPlatformTime::Seconds() >= Deadline) return false;
		FPlatformProcess::SleepNoStats(.0005f);
	}
	return true;
}

void USpeedWheeledComponent::JoinInputWorkerBeforeStorageDestruction()
{
	if (bSpeedWorldAdapterRetiredForTeardown) return;
	if (!HasProducedInputAuthority() && !HasLegacyRemoteInputAuthority()) return;
	check(IsInGameThread());
	if (UWorld* World = GetWorld())
		for (TActorIterator<ASpeedPhysicsSimulation> It(World); It; ++It)
		{
			const bool bWasPausedBeforeRemoval = It->IsOwnedSimulationPaused();
			const auto Boundary = It->TryPauseOwnedSimulation();
			// Unstarted inline fixtures have no driver-owned execution lane.
			if (Boundary == ESimulationQuiescence::AlreadyStopped && !It->HasActorBegunPlay()
				&& !It->IsOwnedWorkerExecutionMode())
			{
				if (!RetireSpeedWorldAdapterBeforeTeardown())
					UE_LOG(SpeedInputLog, Fatal, TEXT("Unstarted adapter removal was not acknowledged before storage teardown"));
				return;
			}
			const auto View = It->ReadInputRegistryView();
			auto* Subsystem = World->GetSubsystem<USpeedWorldSubsystem>();
			const uint64 Actor = Subsystem ? Subsystem->GetSimulationStableId(*this) : 0;
			// A remote-driven or driverless car never owns a registry binding, so a
			// world without any registry does not leave it bound.
			bool bStillBound = !Actor || (!View && !HasLegacyRemoteInputAuthority());
			if (View)
				for (const auto& Binding : View->Bindings)
					for (const auto& Target : Binding.Actors)
						bStillBound |= Target.Id == Actor;
			// A controller may already have retired this actor's session. The
			// acknowledged pause then protects storage without killing its next run.
			// A remote ingress is retired by the worker that owns it, while paused.
			if (!bStillBound && Boundary == ESimulationQuiescence::BoundaryAcknowledged
				&& (!HasLegacyRemoteInputAuthority() || RetireRemoteInputAtPausedBoundary(1000)))
			{
				// Pause ACK does not park ServiceBoundary. Remove the unbound
				// component under the exclusive service ACK before EndPlay frees
				// wheel/sub-body storage or the replacement car is admitted.
				if (!Subsystem || It->TrySuspendOwnedBoundaryService() != ESimulationQuiescence::BoundaryAcknowledged)
					UE_LOG(SpeedInputLog, Fatal, TEXT("Cannot retire produced adapter without an exclusive worker boundary"));
				if (!RetireSpeedWorldAdapterBeforeTeardown())
					UE_LOG(SpeedInputLog, Fatal, TEXT("Produced adapter removal was not acknowledged before storage teardown"));
				It->ResumeOwnedBoundaryService();
				// Resume survivors only after removal ACK; preserve an existing world pause.
				if (!bWasPausedBeforeRemoval && !World->bIsTearingDown)
					It->ResumeOwnedSimulation();
				return;
			}
			// Orphan/scenario owners still bound to the actor must close on their
			// worker. Resume then requires an explicit new controlled run.
			const bool bTraceFirstRetirement=[]()
			{
				if(!IsInGameThread())return false;
				static const bool Enabled=FParse::Param(FCommandLine::Get(),TEXT("SLPrivateInputFailureFile"));
				static bool Recorded=false;
				if(!Enabled||Recorded)return false;
				Recorded=true;return true;
			}();
			::RecordPrivateInputFailure(TEXT("PrivateRetirement.WheeledStorage"), FString::Printf(
				TEXT("driver_uid=%u component_uid=%u actor_uid=%u world_time=%.6f generation=%llu boundary=%u produced=%d legacy_remote=%d endplay=%d begun=%d owner_destroying=%d registry_present=%d actor_stable=%llu still_bound=%d"),
				It->GetUniqueID(), GetUniqueID(), GetOwner() ? GetOwner()->GetUniqueID() : 0,
				double(World->GetTimeSeconds()), It->GetInputWorkerGeneration(), uint32(Boundary),
				int32(HasProducedInputAuthority()), int32(HasLegacyRemoteInputAuthority()),
				int32(bWheeledEndPlayTeardown), int32(HasBegunPlay()),
				int32(GetOwner() && GetOwner()->IsActorBeingDestroyed()), int32(bool(View)), Actor, int32(bStillBound)));
			const double JoinBegin=bTraceFirstRetirement?FPlatformTime::Seconds():0.;
			const bool Joined=It->JoinOwnedSimulationForInputTeardown();
			const double JoinMs=bTraceFirstRetirement?1000.*(FPlatformTime::Seconds()-JoinBegin):0.;
			if(bTraceFirstRetirement)
				::RecordPrivateInputFailure(TEXT("PrivateRetirement.WheeledStorage.AfterJoin"),FString::Printf(
					TEXT("driver_uid=%u component_uid=%u generation=%llu joined=%d join_ms=%.3f"),
					It->GetUniqueID(),GetUniqueID(),It->GetInputWorkerGeneration(),int32(Joined),JoinMs));
			if (!Joined)
				UE_LOG(SpeedInputLog, Fatal, TEXT("Input worker could not join before actor storage destruction"));
			const double RetireBegin=bTraceFirstRetirement?FPlatformTime::Seconds():0.;
			const bool Retired=RetireSpeedWorldAdapterBeforeTeardown();
			const double RetireMs=bTraceFirstRetirement?1000.*(FPlatformTime::Seconds()-RetireBegin):0.;
			if(bTraceFirstRetirement)
				::RecordPrivateInputFailure(TEXT("PrivateRetirement.WheeledStorage.AfterAdapterRetire"),FString::Printf(
					TEXT("driver_uid=%u component_uid=%u generation=%llu retired=%d join_ms=%.3f retire_ms=%.3f operations_ms=%.3f"),
					It->GetUniqueID(),GetUniqueID(),It->GetInputWorkerGeneration(),int32(Retired),JoinMs,RetireMs,JoinMs+RetireMs));
			if (!Retired)
				UE_LOG(SpeedInputLog, Fatal, TEXT("Joined input owner did not retire its adapter before storage teardown"));
			break;
		}
}

void USpeedWheeledComponent::OnDestroyPhysicsState()
{
	bResumeAfterPhysicsRecreation = false;
	if (!bWheeledEndPlayTeardown && HasBegunPlay()
		&& (!GetOwner() || !GetOwner()->IsActorBeingDestroyed()))
		if (UWorld* World = GetWorld())
			for (TActorIterator<ASpeedPhysicsSimulation> It(World); It; ++It)
			{
				bResumeAfterPhysicsRecreation = !It->IsOwnedSimulationPaused();
				if (It->IsOwnedWorkerExecutionMode())
				{
					const auto Barrier = It->TrySuspendOwnedBoundaryService();
					if (Barrier == ESimulationQuiescence::BoundaryAcknowledged)
					{
						bOwnedRecreationBoundary = true;
						RecreationDriver = *It;
					}
					else if (Barrier != ESimulationQuiescence::AlreadyStopped)
						UE_LOG(SpeedInputLog, Fatal, TEXT("Live physics recreation could not park the worker"));
				}
				break;
			}
	if (!bOwnedRecreationBoundary)
	{
		JoinInputWorkerBeforeStorageDestruction();
		if (!RetireSpeedWorldAdapterBeforeTeardown())
			UE_LOG(SpeedInputLog, Fatal, TEXT("Wheeled adapter removal was not acknowledged before physics-state teardown"));
	}
	// PVehicle owns the suspension storage; invalidate every sub-body alias
	// before any physics-state teardown, even when the output handle was already
	// released by the vehicle manager.
	ClearWheelSimulationPointers();
	if (PVehicleOutput.IsValid())
	{
		FChaosVehicleManager* VehicleManager = FChaosVehicleManager::GetVehicleManagerFromScene(GetWorld()->GetPhysicsScene());
		VehicleManager->RemoveVehicle(this);
		PVehicleOutput.Reset(nullptr);

		if (UpdatedComponent)
		{
			UpdatedComponent->RecreatePhysicsState();
		}
	}

	if (SNetworkPhysicsComponent)
	{
		SNetworkPhysicsComponent->RemoveDataHistory();
	}
	if (WheeledNetworkPhysicsComponent)
	{
		WheeledNetworkPhysicsComponent->RemoveDataHistory();
	}
	UPawnMovementComponent::OnDestroyPhysicsState();
	bUsingNetworkPhysicsPrediction = false; // stop prediction to prevent game crash
}

TArray<USSubBody*> USpeedWheeledComponent::CreateSubBodies()
{
	TArray<USSubBody*> ret;
	ret.Add(CreateHitboxSubBody());
	ret.Append(CreateWheelSubBodies());
	return ret;
}

TArray<USWheelSubBody*> USpeedWheeledComponent::CreateWheelSubBodies()
{
	TArray<USWheelSubBody*> ret;
	for (int WheelIdx = 0; WheelIdx < WheelSetups.Num(); WheelIdx++)
	{
		ret.Add(CreateWheelSubBody(WheelIdx));
	}
	return ret;
}

UBoxSubBody* USpeedWheeledComponent::CreateHitboxSubBody()
{
	return CreateDefaultSubobject<UBoxSubBody, UBoxSubBody>(HitboxName);
}

USWheelSubBody* USpeedWheeledComponent::CreateWheelSubBody(const int& WheelIndex)
{
	return CreateDefaultSubobject<USWheelSubBody, USWheelSubBody>(WheelNames[WheelIndex]);
}

void USpeedWheeledComponent::SetSubBodies(const TArray<USSubBody*>& NewSubBodies)
{
	SubBodies = NewSubBodies;
}

unsigned int USpeedWheeledComponent::NumFrame() const
{
	return BaseGameState.NumFrame;
}

uint16 USpeedWheeledComponent::GetMinNbFramesBeforeCanMove() const
{
	return MinNbFramesBeforeCanMove;
}

void USpeedWheeledComponent::SetImmediateMovementForTesting()
{
	TimeBeforeCanMove = 0.0f;
	MinNbFramesBeforeCanMove = 0;
	WheeledPhysicsState.nbFramesbeforeCanMove = 0;
	WheeledPhysicsState.bStartCountdown = false;
	SinceCanMoveFrame = NumFrame();
	UnFreezeMovement();
}

float USpeedWheeledComponent::GetPhysMass() const
{
	return PhysMass;
}

const FVector& USpeedWheeledComponent::GetPhysCOM() const
{
	return BasePhysicsState.Kinematic.Location;
}

const FVector& USpeedWheeledComponent::GetPhysCenterOfMassLocal() const
{
	return CenterOfMass;
}
const TArray<USSubBody*>& USpeedWheeledComponent::GetSubBodies() const
{
	return SubBodies;
}

SubBodyConfig USpeedWheeledComponent::GetSubBodyConfig(const USSubBody& SubBody) const
{
	if (HitboxSubBody && &SubBody == HitboxSubBody)
	{
		SubBodyConfig Config;
		return Config;
	}
	return SubBodyConfig();
}

WheelSubBodyConfig USpeedWheeledComponent::GetWheelSubBodyConfig(const USWheelSubBody& SubBody) const
{
	// we will not use this to configure wheel sub-bodies since the wheel sub-body configuration is determined by the corresponding wheel setup
	return WheelSubBodyConfig();
}

SKinematic USpeedWheeledComponent::GetKinematicsOfSubBody(const USSubBody& SubBody, const unsigned int& LocalFrame) const
{
	return GetOriginKinematicStateForFrame(LocalFrame);
}
FMatrix USpeedWheeledComponent::ComputeWorldInvInertiaTensor() const
{
	// Same row-vector tensor convention as the box accessor.
	if (CVarIAmSpeedCovariantVehicleInertia.GetValueOnAnyThread() != 0)
	{
		// TransformVector uses row vectors: unrotate the world torque, apply the
		// chassis tensor, then rotate back. Match the box accessor without Euler
		// pole loss; wheel impulses must not depend on the vehicle's world heading.
		const FMatrix ChassisToWorld = FQuatRotationMatrix(GetPhysRotation());
		return ChassisToWorld.GetTransposed() * CarLocalInvI * ChassisToWorld;
	}
	const FMatrix ChassisToWorld = FRotationMatrix::Make(GetPhysRotation().Rotator());
	return ChassisToWorld * CarLocalInvI * ChassisToWorld.GetTransposed();
}

FMatrix USpeedWheeledComponent::ComputeWorldInvInertiaTensorOfSubBody(const USSubBody& SubBody) const
{
	// Done in sub-bodies, maybe remove this function from the interface since it's not really necessary to have it here if the sub-bodies can compute their own world inverse inertia tensor
	return FMatrix();
}

const SKinematic& USpeedWheeledComponent::GetKinematicState() const
{
	return BasePhysicsState.Kinematic;
}

const SKinematic& USpeedWheeledComponent::GetKinematicStateForFrame(const unsigned int& LocalFrame) const
{
	const int32 Idx = LocalFrame % SpeedConstants::RecordedHistorySize;
	if (RecordedBaseFrames[Idx] == LocalFrame)
	{
		return RecordedBaseStates[Idx].Kinematic;
	}
	return BasePhysicsState.Kinematic;
}

float USpeedWheeledComponent::GetPhysMaxSpeed() const
{
	// Within a step the velocity may pass its end value. That part must not use up the limit.
	return PhysMaxSpeed + float(VelocityArcs.Bulge.Size());
}

void USpeedWheeledComponent::ForEachStaticBoxSupport(const TFunctionRef<void(const FVector& Point, const FVector& Normal, bool bLies)> Visit) const
{
	for (const auto& Constraint : GetPhysicalConstraints())
	{
		const UPrimitiveComponent* Other = Constraint.OtherComponent.Get();
		if (!Other || Other->GetCollisionObjectType() == ECC_WorldStatic) Visit(Constraint.ContactPoint, Constraint.Normal, false);
	}
	const Speed::IStaticCollisionWorld* World = GetStaticCollisionWorldForFrame();
	for (const USSubBody* Body : GetSubBodies())
	{
		const UBoxSubBody* Box = Cast<UBoxSubBody>(Body);
		if (!Box) continue;
		Speed::FBoxRestingSupport Face;
		if (Box->HasPersistentGroundContact()) Visit(GetPhysCOM(), Box->GetGroundPlaneNormal(), false);
		// A face that lies on the floor is held without any impact. The box publishes that contact only when it neither turns nor
		// moves up or down, to the last bit, so a sliding box may have none.
		else if (World && Box->HasToApplyRestForce() && Box->EvaluateStaticRestingSupport(*World, GetNominalGravityAcceleration(), Face))
			Visit(GetPhysCOM(), Face.Normal, true);
	}
}

bool USpeedWheeledComponent::BeginStepArcs(const float StepSeconds, const bool bTurnToo, const bool bOnlyPushOffSpheres)
{
	VelocityArcs = SpinArcs = Speed::FStepArcs();
	const FVector OverLimit = VelocityChangeOverLimit;
	VelocityChangeOverLimit = FVector::ZeroVector;
	const TOptional<FPushOffSpheres> OffSpheres = PushOffSpheres;
	PushOffSpheres.Reset();
	if (IsFrozen() || IsPhysicsSleeping() || IsPrescribedMotion() || (bOnlyPushOffSpheres && !OffSpheres.IsSet())) return false;
	const FVector Acceleration = GetPhysAcceleration(), SpinAcceleration = GetPhysAngularAcceleration();
	// Without angular acceleration, a car on three wheels or more already turns at the rate of the end of the step.
	const bool bTurns = bTurnToo && !(bOnlyPushOffSpheres && SpinAcceleration.IsZero());
	// The support of a box that rests on something cancels one constant acceleration. Such a car takes part only as far as
	// its forces take it off: not at all when they press it down, fully from the push of its own weight upward. The speed at which
	// it leaves counts too for a face that lies there. After an impact it does not: a car that drags its nose on the floor under a
	// strong turn bounces at each step, and would come back to the floor within the same step.
	double Leaving = TNumericLimits<double>::Max(), Most = 1.0;
	bool bTouchesOnlySpheres = true;
	ForEachStaticBoxSupport([&](const FVector& Point, const FVector& Normal, const bool bLies)
	{
		bTouchesOnlySpheres = false;
		const FVector Arm = Point - GetPhysCOM();
		const double Rising = !bLies ? 0.0 : FVector::DotProduct(GetPhysCOMVelocity() + FVector::CrossProduct(GetPhysAngularVelocity(), Arm), Normal);
		const double Off = FMath::Max(0.0, Rising) / StepSeconds
			+ FVector::DotProduct(Acceleration + FVector::CrossProduct(SpinAcceleration, Arm), Normal);
		Leaving = FMath::Min(Leaving, Off);
		if (!bOnlyPushOffSpheres) return;
		// Spheres alone may press the car against a support that all its forces together leave. The first part counts their push
		// several times over, so it takes no more of it than what keeps the car from coming back to that support.
		const FVector EarlyTurn = bTurns ? OffSpheres->SpinAcceleration : FVector::ZeroVector;
		const double Pressing = -FVector::DotProduct(OffSpheres->Acceleration + FVector::CrossProduct(EarlyTurn, Arm), Normal);
		if (Pressing > 0.0) Most = FMath::Min(Most, Speed::FStepArcs::FirstPart * FMath::Max(0.0, Off) / Pressing);
	});
	const double Share = FMath::Min(Most, FMath::Clamp(Leaving / FMath::Max(1.0, FMath::Abs(double(GravityZ))), 0.0, 1.0));
	if (Share <= 0.0) return false;
	const FVector Applied = Acceleration * StepSeconds;
	VelocityArcs = bOnlyPushOffSpheres ? Speed::FStepArcs(Applied, (Share * StepSeconds) * OffSpheres->Acceleration, StepSeconds)
		: Speed::FStepArcs::Advance(Applied + OverLimit, Applied, Share, StepSeconds);
	SetPhysAcceleration(VelocityArcs.First);
	if (!bTurns) return true;
	const FVector SpinChange = SpinAcceleration * StepSeconds;
	FVector EarlyChange = SpinChange;
	if (bOnlyPushOffSpheres)
	{
		for (const auto& Wheel : WheelSubBodies)
		{
			if (Wheel && Wheel->IsOnGround() && !Wheel->RestsOnSphereItLetsThrough()) bTouchesOnlySpheres = false;
		}
		if (!bTouchesOnlySpheres) EarlyChange = StepSeconds * OffSpheres->SpinAcceleration;
	}
	// The spin limit also acts within the step, so the spin where the parts meet stays within it.
	const FVector Straight = GetPhysAngularVelocity() + Speed::FStepArcs::FirstPart * SpinChange;
	SpinArcs = Speed::FStepArcs(SpinChange, (Straight + Share * EarlyChange).GetClampedToMaxSize(GetPhysMaxAngularSpeed()) - Straight, StepSeconds);
	SetPhysAngularAcceleration(SpinArcs.First);
	return true;
}

void USpeedWheeledComponent::TurnStepArcs(const float StepSeconds)
{
	if (IsFrozen() || IsPhysicsSleeping()) return;
	const FVector Push = VelocityArcs.Plain, Turn = SpinArcs.Plain;
	// A car that came to rest in the first part keeps the plain push of the step: the opposite one would lift it. A car
	// that bounces away keeps its second part. In between, the change is gradual.
	double Share = 1.0;
	ForEachStaticBoxSupport([&](const FVector& Point, const FVector& Normal, bool)
	{
		const FVector Arm = Point - GetPhysCOM();
		const double Pressing = -FVector::DotProduct(Push + FVector::CrossProduct(Turn, Arm), Normal);
		if (Pressing <= 0.0) return;
		Share = FMath::Min(Share, FMath::Max(0.0, FVector::DotProduct(GetPhysCOMVelocity()
			+ FVector::CrossProduct(GetPhysAngularVelocity(), Arm), Normal)) / (Speed::FStepArcs::FirstPart * StepSeconds * Pressing));
	});
	// A response may have put the push of the first part into the velocity and cleared it, or added a push of its own.
	const auto Next = [Share](const FVector& Now, Speed::FStepArcs& Arcs)
	{
		Arcs.Second = Arcs.Plain + Share * (Arcs.Second - Arcs.Plain);
		return Arcs.Second + (Now.IsZero() ? FVector::ZeroVector : Now - Arcs.First);
	};
	if (!VelocityArcs.Bulge.IsZero()) SetPhysAcceleration(Next(GetPhysAcceleration(), VelocityArcs));
	if (!SpinArcs.Bulge.IsZero()) SetPhysAngularAcceleration(Next(GetPhysAngularAcceleration(), SpinArcs));
	UpdateSubBodiesKinematics();
}

void USpeedWheeledComponent::EndStepArcs()
{
	if (VelocityArcs.Bulge.IsZero() && SpinArcs.Bulge.IsZero()) return;
	const FVector Push = VelocityArcs.Plain, Turn = SpinArcs.Plain;
	const bool bMoved = !VelocityArcs.Bulge.IsZero(), bTurned = !SpinArcs.Bulge.IsZero();
	VelocityArcs = SpinArcs = Speed::FStepArcs();
	if (IsFrozen() || IsPhysicsSleeping()) return;
	SetPhysCOMVelocity(GetPhysCOMVelocity()); // within the plain limit again
	// The corrections after the step read the force of the step, not one of its parts.
	if (bMoved && !GetPhysAcceleration().IsZero()) SetPhysAcceleration(Push);
	if (bTurned && !GetPhysAngularAcceleration().IsZero()) SetPhysAngularAcceleration(Turn);
	UpdateSubBodiesKinematics();
}

USpeedWheeledComponent::FStepArcsAside USpeedWheeledComponent::PutStepArcsAside(const bool bFirstPart, const double TimeInStep, const double StepSeconds)
{
	if (IsFrozen() || IsPhysicsSleeping()) return {};
	const SKinematic With = GetKinematicState();
	SetPhysCOMVelocity(With.Velocity - VelocityArcs.ExtraVelocity(bFirstPart, TimeInStep, StepSeconds));
	SetPhysAngularVelocity(With.AngularVelocity - SpinArcs.ExtraVelocity(bFirstPart, TimeInStep, StepSeconds));
	// A zero one was cleared by a response that has put its push into the velocity.
	if (!With.Acceleration.IsZero()) SetPhysAcceleration(With.Acceleration - VelocityArcs.ExtraAcceleration(bFirstPart));
	if (!With.AngularAcceleration.IsZero()) SetPhysAngularAcceleration(With.AngularAcceleration - SpinArcs.ExtraAcceleration(bFirstPart));
	UpdateSubBodiesKinematics();
	return { With, GetKinematicState() };
}

void USpeedWheeledComponent::PutStepArcsBack(const FStepArcsAside& Aside)
{
	if (IsFrozen() || IsPhysicsSleeping()) return;
	const auto Back = [](const FVector& Now, const FVector& With, const FVector& Without)
	{
		return Now == Without ? With : Now.IsZero() ? Now : Now + (With - Without);
	};
	SetPhysCOMVelocity(GetPhysCOMVelocity() + (Aside.With.Velocity - Aside.Without.Velocity));
	SetPhysAngularVelocity(GetPhysAngularVelocity() + (Aside.With.AngularVelocity - Aside.Without.AngularVelocity));
	SetPhysAcceleration(Back(GetPhysAcceleration(), Aside.With.Acceleration, Aside.Without.Acceleration));
	SetPhysAngularAcceleration(Back(GetPhysAngularAcceleration(), Aside.With.AngularAcceleration, Aside.Without.AngularAcceleration));
	UpdateSubBodiesKinematics();
}

float USpeedWheeledComponent::GetPhysMaxAngularSpeed() const
{
	return PhysMaxAngularSpeed;
}

void USpeedWheeledComponent::PostPhysicsUpdatePrv(const float& delta)
{
#if !UE_BUILD_SHIPPING
    const uint64 roofCorrection=::RoofPostProfile::CallbackCurrent?FPlatformTime::Cycles64():0;
#endif
	ISpeedWheeledComponent::PostPhysicsUpdatePrv(delta);
#if !UE_BUILD_SHIPPING
    if(roofCorrection)::RoofPostProfile::ObserveCallbackStage(0,roofCorrection);
#endif
	ApplyNetworkCorrection(delta);
	RegisterWheelState();
#if !UE_BUILD_SHIPPING
	if (IsPhysicsPhaseObservationEnabled())
		ObservePhysicsPhase(ESpeedPhysicsObservationPhase::PostContact, delta);
#endif
#if !UE_BUILD_SHIPPING
    const uint64 roofQuantize=::RoofPostProfile::CallbackCurrent?FPlatformTime::Cycles64():0;
#endif
	QuantizePhysicalState();
#if !UE_BUILD_SHIPPING
    if(roofQuantize)::RoofPostProfile::ObserveCallbackStage(1,roofQuantize);
#endif
#if !UE_BUILD_SHIPPING
	if (IsPhysicsPhaseObservationEnabled())
		ObservePhysicsPhase(ESpeedPhysicsObservationPhase::PostQuantization, delta);
#endif
#if !UE_BUILD_SHIPPING
    const uint64 roofRecord=::RoofPostProfile::CallbackCurrent?FPlatformTime::Cycles64():0;
#endif
	RecordPhysicsState();
#if !UE_BUILD_SHIPPING
    if(roofRecord)::RoofPostProfile::ObserveCallbackStage(2,roofRecord);
#endif
}

void USpeedWheeledComponent::SetIsUpsideDown(bool bUpsideDown)
{
	WheeledGameState.bIsUpsideDown = bUpsideDown;
}

bool USpeedWheeledComponent::IsUpsideDown() const
{
	return WheeledGameState.bIsUpsideDown;
}

bool USpeedWheeledComponent::IsInAutoRecover() const
{
	return false;
}

bool USpeedWheeledComponent::IsSubBodyInAutoRecoverMode() const
{
	return IsInWheelAutoRecover();
}

bool USpeedWheeledComponent::IsInWheelAutoRecover() const
{
	return OneWheelOnGround() && !IsOnTheGround();
}

void USpeedWheeledComponent::RcvImpactOnSubBody(const USSubBody&, const FVector&)
{
	// Collision timing belongs to the solver. Contact visuals are emitted by
	// the presentation journals. Do not also trigger BP_Skycar's red lens flare.
	WheeledPhysicsState.FramesSinceLastImpact = 0;
}

void USpeedWheeledComponent::SetKinematicState(const SKinematic& NewKinematicState)
{
    Speed::PreparedExecution::FNativeOwnerPoseMutationScope assignment(*this,BasePhysicsState.Kinematic,NewKinematicState);
	BasePhysicsState.Kinematic = NewKinematicState;
    assignment.Returned();
}

void USpeedWheeledComponent::RegisterTestVelocity(const FVector& InitialVelocity)
{
	RegisterTestVelocity(InitialVelocity, FVector::ZeroVector);
}

void USpeedWheeledComponent::RegisterTestVelocity(const FVector& InitialVelocity, const FVector& InitialAngularVelocity)
{
	BaseGameState.TestVelocity = InitialVelocity;
	BaseGameState.TestAngularVelocity = InitialAngularVelocity;
	BaseGameState.bHasTestVelocity = !InitialVelocity.IsZero() || !InitialAngularVelocity.IsZero();
}

void USpeedWheeledComponent::ApplyTestVelocity()
{
	if (!BaseGameState.bHasTestVelocity || !CanMove())
	{
		return;
	}
	SetPhysCOMVelocity(BaseGameState.TestVelocity);
	SetPhysAngularVelocity(BaseGameState.TestAngularVelocity);
	UE_LOG(SpeedPhysicsLog, Log, TEXT("[%s(%s)][TestInitialKinematics] At Frame = %d, Kinematics: %s"),
		*GetOwner()->GetName(), *GetRole(), NumFrame(), *BasePhysicsState.Kinematic.ToString());
	BaseGameState.TestVelocity = FVector::ZeroVector;
	BaseGameState.TestAngularVelocity = FVector::ZeroVector;
	BaseGameState.bHasTestVelocity = false;
}

void USpeedWheeledComponent::AsyncPhysicsTickComponent(float DeltaTime, float SimTime)
{
	if (Speed::CanonicalFrameDriver::IsEnabled())
	{
		return;
	}
	PhysicsTick(DeltaTime, SimTime);
}

void USpeedWheeledComponent::DemoedBy(ASpeedCar* otherCar)
{
	if (HasAuthority())
	{
		SpeedCarOwner->DemoedBy(otherCar);
	}
}

void USpeedWheeledComponent::EndPlay(const EEndPlayReason::Type EndPlayReason)
{
	bWheeledEndPlayTeardown = true;
	JoinInputWorkerBeforeStorageDestruction();
	ASpeedPhysicsSimulation* RetirementDriver = nullptr;
	bool bResumeAfterRemoval = false;
	if (HasLegacyRemoteInputAuthority() && !bInputRetirementCompleted.load(std::memory_order_acquire))
	{
		check(IsInGameThread());
		bInputRetirementRequested.store(true, std::memory_order_release);
		if (UWorld* World = GetWorld())
			for (TActorIterator<ASpeedPhysicsSimulation> It(World); It; ++It) { RetirementDriver = *It; break; }
		if (RetirementDriver)
		{
			bResumeAfterRemoval = !RetirementDriver->IsOwnedSimulationPaused();
			const auto Boundary = RetirementDriver->TryPauseOwnedSimulation(1000);
			if (Boundary != ESimulationQuiescence::BoundaryAcknowledged)
			{
				::RecordPrivateInputFailure(TEXT("PrivateRetirement.WheeledRemote"), FString::Printf(
					TEXT("driver_uid=%u component_uid=%u actor_uid=%u world_time=%.6f generation=%llu boundary=%u produced=%d legacy_remote=%d endplay=%d retirement_completed=%d"),
					RetirementDriver->GetUniqueID(), GetUniqueID(), GetOwner() ? GetOwner()->GetUniqueID() : 0,
					GetWorld() ? double(GetWorld()->GetTimeSeconds()) : -1., RetirementDriver->GetInputWorkerGeneration(),
					uint32(Boundary), int32(HasProducedInputAuthority()), int32(HasLegacyRemoteInputAuthority()),
					int32(bWheeledEndPlayTeardown), int32(bInputRetirementCompleted.load(std::memory_order_acquire))));
				RetirementDriver->JoinOwnedSimulationForInputTeardown();
				bResumeAfterRemoval = false;
			}
		}
		// If no source was ever polled, retirement has no affine object to free.
		if (!bInputRetirementCompleted.load(std::memory_order_acquire) && !RetireInputProcessingOnWorker())
			UE_LOG(SpeedInputLog, Fatal, TEXT("Remote input owner was not retired before component destruction"));
	}
	if (!RetireSpeedWorldAdapterBeforeTeardown())
		UE_LOG(SpeedInputLog, Fatal, TEXT("Wheeled adapter removal was not acknowledged before EndPlay teardown"));
	if (bOwnedRecreationBoundary)
	{
		if (ASpeedPhysicsSimulation* Driver = RecreationDriver.Get()) Driver->ResumeOwnedBoundaryService();
		bOwnedRecreationBoundary = false;
		RecreationDriver.Reset();
		bResumeAfterPhysicsRecreation = false;
	}
	// Make car sleeps else suspension will crash the game
	if (VehicleSimulationPT)
	{
		VehicleSimulationPT->VehicleState.bSleeping = true;
	}

	if (IsValid(SNetworkPhysicsComponent) && SNetworkPhysicsComponent->IsRegistered())
	{
		SNetworkPhysicsComponent->UnregisterComponent();
	}

	if (IsValid(WheeledNetworkPhysicsComponent) && WheeledNetworkPhysicsComponent->IsRegistered())
	{
		WheeledNetworkPhysicsComponent->UnregisterComponent();
	}

	if (IsValid(SNetworkSettings) && SNetworkSettings->IsRegistered())
	{
		SNetworkSettings->UnregisterComponent();
	}

	Super::EndPlay(EndPlayReason);

	if (RetirementDriver && bResumeAfterRemoval) RetirementDriver->ResumeOwnedSimulation();
}

bool USpeedWheeledComponent::IsFrozen() const
{
	return BasePhysicsState.bIsFrozen;
}

void USpeedWheeledComponent::SetIsFrozen(bool bFrozen)
{
	BasePhysicsState.bIsFrozen = bFrozen;
}

void USpeedWheeledComponent::SetEngineFPS(const unsigned int& FPS)
{
	EngineFPS = FPS;
}

float USpeedWheeledComponent::GetEngineFPS() const
{
	return EngineFPS;
}

int32 USpeedWheeledComponent::GetSinceCanMoveFrame() const
{
	return SinceCanMoveFrame;
}

bool USpeedWheeledComponent::CanBypassCanonicalSupportContactWarmup() const
{
	// Bridge only the startup interval needed for the ordinary five-contact
	// confirmation to take over. The first movable frame must already have
	// proven a stationary four-wheel pose; airborne and impact starts retain the
	// full warm-up requirement even if they contact during this interval.
	return bCanonicalSupportStartupPoseConfirmed
		&& CanMove() && NbFramesSinceCanMove() < 5;
}

bool USpeedWheeledComponent::CanPreserveCanonicalSupportNormalRotation() const
{
	// Retain the already-proven startup point fix. A moving impact must instead
	// complete five unfrozen movable frames before yaw can be preserved by the
	// ordinary canonical-support projection. Countdown contacts alone do not
	// establish this history; independent freezes must also interrupt it.
	if (bCanonicalSupportStartupPoseConfirmed)
	{
		return true;
	}
	const uint32 CurrentFrame = NumFrame();
	if (!CanMove() || IsFrozen() || SinceCanMoveFrame < 0
		|| CurrentFrame > uint32(MAX_int32)
		|| uint64(CurrentFrame) < uint64(SinceCanMoveFrame) + 5u)
	{
		return false;
	}
	for (int32 Offset = 1; Offset <= 5; ++Offset)
	{
		const int32 Frame = int32(CurrentFrame) - Offset;
		const int32 Idx = Frame % SpeedConstants::RecordedHistorySize;
		if (!RecordedBaseFrames.IsValidIndex(Idx)
			|| !RecordedBaseStates.IsValidIndex(Idx)
			|| !RecordedWheeledStates.IsValidIndex(Idx)
			|| RecordedBaseFrames[Idx] != Frame
			|| RecordedBaseStates[Idx].bIsFrozen
			|| RecordedWheeledStates[Idx].nbFramesbeforeCanMove != 0)
		{
			return false;
		}
	}
	// The base projection still requires every wheel's contact warmup,
	// coplanarity, bounded normal/tangent motion and a feasible nearby pose.
	return true;
}

unsigned int USpeedWheeledComponent::NbFramesSinceCanMove() const
{
	return NumFrame() - GetSinceCanMoveFrame();
}

unsigned int USpeedWheeledComponent::GetCurrentFrame() const
{
	// Look up the current frame in the recorded history to get the most up-to-date frame number
	/*const TSharedPtr<Chaos::FBaseRewindHistory>& History = SNetworkPhysicsComponent->GetInputHistory_Internal();
	if (History.IsValid())
	{
		int32 LatestFrame = History->GetLatestFrame();
		if (LatestFrame >= 0)
		{
			return LatestFrame - 1;
		}
	}*/
	return NumFrame();
}

void USpeedWheeledComponent::PhysicsTick(const float& DeltaTime, const float& SimTime)
{
	// Update NumFrame at the beginning of the tick so that it can be used in the rest of the tick functions
	UpdateNumFrame(SimTime);
	PreparedCanonicalInputFrame.Reset();
	PreparePhysicsFrame(DeltaTime, SimTime);
}

bool USpeedWheeledComponent::NeutralizeCanonicalInputAtBoundary()
{
	if (bCanonicalInputPending || InputReservationV2 || !CanNeutralizeProducedInputStateAtBoundary()) return false;
	CanonicalInputSnapshot.reset(); PreparedCanonicalInputFrame.Reset();
	PublishedWheeledNetworkInput.store(std::shared_ptr<const FCompletedWheeledInput>{}, std::memory_order_seq_cst);
	WheeledPhysicalInput.Throttle = 0; WheeledPhysicalInput.Brake = 0; WheeledPhysicalInput.Steer = 0;
	SyncWheeledPhysicalInputToState(); ResetProducedInputState();
	return PublishInputCancellationAtBoundary();
}

bool USpeedWheeledComponent::InstallCanonicalInput(uint64 Frame,
	std::shared_ptr<const Speed::Input::V2::FOwnerInputSnapshot> Snapshot)
{
	if (!Snapshot || bCanonicalInputPending || InputReservationV2 || FrameInputStream || FrameInputStreamV2
		|| !HasProducedInputAuthority() || IsTestInputOverrideEnabled()
		|| Snapshot->Input.GetData().ConsumptionFrame != Frame) return false;
	CanonicalInputSnapshot = std::move(Snapshot);
	bCanonicalInputPending = true;
	bInputFrameRejectedV2 = false;
	return true;
}

bool USpeedWheeledComponent::PrepareCanonicalInputs(const FCanonicalFrameContext& Context)
{
	ClearWheelPrimarySuspensionMisses();
	PreparedCanonicalInputFrame.Reset();
	if (Context.NumFrame >= TNumericLimits<uint32>::Max()) return false;
	BaseGameState.NumFrame = static_cast<uint32>(Context.NumFrame) + 1u;
	// Preserve countdown eligibility at this N before evaluating input edges.
	HandleCountdownTimer();
	UpdateInputs();
	if (bInputFrameRejectedV2) return false;
	PreparedCanonicalInputFrame = Context.NumFrame;
	return true;
}

void USpeedWheeledComponent::PrepareCanonicalFrame(
	const FCanonicalFrameContext& Context)
{
	checkf(Context.NumFrame < TNumericLimits<uint32>::Max(),
		TEXT("Canonical frame exceeds the legacy local-frame range."));
	// Network Physics local frames remain one-based during migration; the
	// canonical simulation frame is zero-based and authoritative.
	checkf(PreparedCanonicalInputFrame.IsSet() && PreparedCanonicalInputFrame.GetValue() == Context.NumFrame,
		TEXT("Canonical gameplay requires successful input admission for this frame."));
	BaseGameState.NumFrame = static_cast<uint32>(Context.NumFrame) + 1u;
	PreparePhysicsFrame(Context.PhysicalDeltaTime, Context.SimTime);
}

void USpeedWheeledComponent::PreparePhysicsFrame(
	const float& DeltaTime, const float& SimTime)
{
	UpdateFrameState();
    // RecoverWheelState in UpdateFrameState may restore a predicted frame.
    // Advance the restored cooldown once, rather than decrementing stale state.
    if (!WheeledPhysicsState.LastCarBumpVictim.IsValid()) ResetCarBumpCooldown();
    Speed::Collision::AdvanceCarBumpCooldown(
        WheeledPhysicsState.LastCarBumpVictim, WheeledPhysicsState.CarBumpCooldownFrames);
	// A test's initial state must be visible from the first movable frame, before any gameplay force can modify it.
	ApplyTestVelocity();
#if !UE_BUILD_SHIPPING
	if (IsPhysicsPhaseObservationEnabled())
		ObservePhysicsPhase(ESpeedPhysicsObservationPhase::PreForce, DeltaTime);
#endif
	UpdateSupportForceSleepState();
	// Handle forces that should be applied before the gameplay tick (e.g. gravity, damping, rest force)
	if (!DisableGravityThisFrame())
	{
		HandleGravity();
	}
	PreGameplayTick(DeltaTime, SimTime);

	// Handle gameplay forces (e.g. from player input or AI)
	GameplayTick(DeltaTime, SimTime);

	// Handle rest force after gameplay tick so that the component can be at rest at the end of the tick if it should be
	UpdateAutoRecoverState();
	// The exact-support lane owns normal/Coulomb reactions during CCD and
	// integration. A legacy host pre-cancellation would hide the actual load
	// (or cancel gravity while a face is still separated from its support).
	if (!GetStaticCollisionWorldForFrame()) HandleRestForce();
	HandlePhysicsAutoRecover();

	// Handle any necessary updates after the gameplay tick
	ApplyAccelKinematicsConstraint(DeltaTime);
	HandleTimers();
	PostGameplayTick(DeltaTime, SimTime);
}

void USpeedWheeledComponent::UpdateFrameState()
{
	if (!PreparedCanonicalInputFrame.IsSet())
	{
		HandleCountdownTimer();
		UpdateInputs();
	}
	TagStateHistoryProxyRole();
	RecoverWheelState();
	if (CanMove() && !IsOnTheGround())
	{
		bCanonicalSupportStartupPoseConfirmed = false;
	}
	if (CanMove() && int32(NumFrame()) == SinceCanMoveFrame
		&& bCanonicalSupportStartupInitializationRequested)
	{
		bCanonicalSupportStartupInitializationRequested = false;
		bCanonicalSupportStartupPoseConfirmed = false;
		// Only an already stationary support is a startup point-fix candidate.
		// Callers opt in only when they authored an exact support pose. Full speed
		// checks still reject stale requests applied to a moving body.
		if (GetPhysCOMVelocity().Size() <= 0.01f
			&& GetPhysAngularVelocity().Size() <= 0.01f)
		{
			// RecoverWheelState runs after the countdown transition. Initialize the
			// support and its transient length here, after recovery but before gravity
			// and suspension consume the first movable frame.
			UpdateSubBodiesKinematics();
			for (auto& Wheel : WheelSubBodies)
			{
				if (Wheel)
				{
					Wheel->SweepSuspension(0.0f);
				}
			}
			bSimTimelineWasGrounded = IsOnTheGround();
			bCanonicalSupportStartupPoseConfirmed = bSimTimelineWasGrounded;
			if (bCanonicalSupportStartupPoseConfirmed)
			{
				ResetWheelTransientStateForCurrentPose(true);
			}
		}
	}
	if (CanMove() && CVarIAmSpeedDebugKinematics.GetValueOnAnyThread() != 0 && NumFrame() % 1 == 0)
	{
		const FVector Forward = GetPhysForwardVector();
		const FVector Right = GetPhysRightVector();
		const FVector Up = GetPhysUpVector();
		uint32 WheelMask = 0;
		for (const TObjectPtr<USWheelSubBody>& Wheel : WheelSubBodies)
		{
			if (Wheel && Wheel->IsOnGround() && Wheel->Idx() >= 0
				&& Wheel->Idx() < 32)
			{
				WheelMask |= 1u << Wheel->Idx();
			}
		}
		const FVector AngularVelocity = GetPhysAngularVelocity();
		const FVector LocalAngularVelocity(
			FVector::DotProduct(AngularVelocity, Forward),
			FVector::DotProduct(AngularVelocity, Right),
			FVector::DotProduct(AngularVelocity, Up));
		UE_LOG(SpeedPhysicsLog, Log,
			TEXT("[%s(%s)][UpdateFrameState] SinceCanMove=%d Wheels=%d Mask=0x%X COM=%s COMV=%s COMA=%s W=%s LocalW=%s Alpha=%s Forward=%s Right=%s Up=%s"),
			*GetOwner()->GetName(),
			*GetRole(),
			NbFramesSinceCanMove(),
			NumWheelsOnGround(),
			WheelMask,
			*GetPhysCOM().ToString(),
			*GetPhysCOMVelocity().ToString(),
			*GetPhysAccelerationAtPoint(GetPhysCOM()).ToString(),
			*AngularVelocity.ToString(),
			*LocalAngularVelocity.ToString(),
			*GetPhysAngularAcceleration().ToString(),
			*Forward.ToString(),
			*Right.ToString(),
			*Up.ToString());
	}
}
void USpeedWheeledComponent::UpdateNumFrame(const float& SimTime)
{
	const int32 CandidateFrame =
		FMath::RoundToInt32(double(SimTime) * double(EngineFPS)) + 1;

	const int32 PreviousFrame = int32(BaseGameState.NumFrame);

	if (PreviousFrame <= 0)
	{
		BaseGameState.NumFrame = CandidateFrame;
		return;
	}

	if (CandidateFrame < PreviousFrame)
	{
		constexpr int32 MinRollbackFramesForResim = 4;
		const int32 RollbackFrames = PreviousFrame - CandidateFrame;
		if (!HasAuthority() && RollbackFrames >= MinRollbackFramesForResim)
		{
			BaseGameState.NumFrame = CandidateFrame;
			return;
		}

		BaseGameState.NumFrame = PreviousFrame + 1;
		return;
	}

	if (CandidateFrame == PreviousFrame)
	{
		BaseGameState.NumFrame = PreviousFrame + 1;
		return;
	}

	if (CandidateFrame > PreviousFrame + 1)
	{
		BaseGameState.NumFrame = PreviousFrame + 1;
		return;
	}

	BaseGameState.NumFrame = CandidateFrame;
}



void USpeedWheeledComponent::UpdateInputs()
{
	const int32 CurrentFrame = NumFrame();
	if (CanonicalInputSnapshot)
	{
		using namespace Speed::Input;
		bProducedInputFrameOwned = true;
		const auto N = FromLegacyLocalFrame(NumFrame());
		const auto& S = *CanonicalInputSnapshot;
		if (!bCanonicalInputPending || !N || S.Input.GetData().ConsumptionFrame != *N
			|| !ValidateProducedInputFrameV2(S.Input))
		{ bInputFrameRejectedV2 = true; return; }
		if (S.Input.GetData().Reset) ResetProducedInputState();
		WheeledPhysicalInput.Throttle = static_cast<uint8>(S.Applied[Throttle]);
		WheeledPhysicalInput.Brake = static_cast<uint8>(S.Applied[Brake]);
		WheeledPhysicalInput.Steer = static_cast<int8>(S.Applied[Steering]);
		SyncWheeledPhysicalInputToState();
		bInputFrameRejectedV2 = !ApplyProducedInputFrameV2(S.Input);
		// Camera has its own already-stamped IAmSpeed queue. Consume it at this
		// same owner input point, without polling the GT mailbox or redoing slew.
		// Disabled generic camera keeps the old no-lock default path.
		if (!bInputFrameRejectedV2 && bGenericCameraInputEnabled.load(std::memory_order_acquire))
			ConsumeQueuedCameraInputsForFrame(CurrentFrame);
		return; // Registry still polls and processes the driving input once.
	}

	const auto CanonicalFrame = Speed::Input::FromLegacyLocalFrame(NumFrame());
	if (HasLegacyRemoteInputAuthority())
	{
		bProducedInputFrameOwned = true;
		bInputFrameRejectedV2 = !CanonicalFrame || !PrepareLegacyWheeledInput(*CanonicalFrame);
		return;
	}
	const bool bProduced = CanonicalFrame && ConsumeProducedWheeledInputs(*CanonicalFrame);
	bProducedInputFrameOwned = bProduced || (!CanonicalFrame && HasProducedInputAuthority());
	if (!CanonicalFrame && bProducedInputFrameOwned)
	{
		ConsumedFrameInputStream.reset();
		WheeledPhysicalInput.Throttle = 0;
		WheeledPhysicalInput.Brake = 0;
		WheeledPhysicalInput.Steer = 0;
		ResetProducedInputState();
	}
	if (!bProducedInputFrameOwned)
	{
		// No GameThread driving-input mailbox remains.
	}

	WheeledPhysicalInput.bCanMove = CanMove();
	SyncWheeledPhysicalInputToState();
	ConsumeQueuedCameraInputsForFrame(CurrentFrame);
}

void USpeedWheeledComponent::SetFrameInputStream(std::shared_ptr<Speed::Input::FInputStream> Stream)
{
	check(IsInGameThread());
	// Null is mandatory lifecycle teardown, including UnPossess during dispatch.
	if (Stream && Speed::Input::FPresentationInputScope::IsActive()) return;
	FScopeLock Lock(&FrameInputProducerMutex);
	if (Stream && (FrameInputStreamV2 || HasLegacyRemoteInputAuthority())) return; // Never install a second authority.
	if (FrameInputStream && FrameInputStream != Stream) FrameInputStream->Deactivate();
	FrameInputStream = MoveTemp(Stream);
	if (FrameInputStream) bProducedInputAuthority.store(true, std::memory_order_release);
	bResetProducedWheeledInputs = true;
}

bool USpeedWheeledComponent::ConsumeProducedWheeledInputs(uint64 CanonicalFrame)
{
	ConsumedFrameInputStream.reset();
	std::shared_ptr<Speed::Input::FInputStream> Stream;
	std::shared_ptr<Speed::Input::V2::FInputStream> StreamV2;
	bool bReset = false;
	{
		FScopeLock Lock(&FrameInputProducerMutex);
		Stream = FrameInputStream;
		StreamV2 = FrameInputStreamV2;
		bReset = bResetProducedWheeledInputs;
		bResetProducedWheeledInputs = false;
	}
	if (bReset)
	{
		ResetProducedInputState();
		if (!IsTestInputOverrideEnabled())
		{
			WheeledPhysicalInput.Throttle = 0;
			WheeledPhysicalInput.Brake = 0;
			WheeledPhysicalInput.Steer = 0;
		}

	}
	// Detach cancels derived latches and cannot reapply an old queued/live value
	// in the same frame as the cancellation.
	if (StreamV2) return ConsumeProducedWheeledInputsV2(CanonicalFrame, StreamV2);
	if (!Stream) return bReset || HasProducedInputAuthority();
	if (IsTestInputOverrideEnabled())
	{
		const bool bSkipped = Stream->Skip(CanonicalFrame);
		ensureMsgf(bSkipped, TEXT("Input producer cannot skip canonical frame %llu"), CanonicalFrame);
		return true;
	}
	const auto Frame = Stream->Consume(CanonicalFrame);
	const auto Targets = Speed::Input::ReadDrivingInputTargets(Frame, CanonicalFrame);
	bool bValid = Targets.Valid && ValidateProducedInputFrame(*Frame);
	ensureMsgf(bValid, TEXT("Input producer has no valid frame for canonical frame %llu"), CanonicalFrame);
	// Fail closed instead of falling back to an unrelated live action/clock.
	if (bValid)
	{
		WheeledPhysicalInput.Throttle = Targets.ThrottleValue;
		WheeledPhysicalInput.Brake = Targets.BrakeValue;
		WheeledPhysicalInput.Steer = Targets.SteeringValue;
		bValid = ApplyProducedInputFrame(*Frame);
	}
	if (!bValid)
	{
		WheeledPhysicalInput.Throttle = 0;
		WheeledPhysicalInput.Brake = 0;
		WheeledPhysicalInput.Steer = 0;
		ResetProducedInputState();
		Stream->Deactivate();
	}
	if (bValid) ConsumedFrameInputStream = MoveTemp(Stream);
	return true;
}

void USpeedWheeledComponent::OnCanonicalFramePublished(uint64 Frame)
{
	if (ConsumedFrameInputStream) ConsumedFrameInputStream->PublishCompleted(Frame);
}

bool USpeedWheeledComponent::SetFrameInputStreamV2(std::shared_ptr<Speed::Input::V2::FInputStream> Stream)
{
	check(IsInGameThread());
	if (Stream && Speed::Input::FPresentationInputScope::IsActive()) return false;
	FScopeLock Lock(&FrameInputProducerMutex);
	if (HasLegacyRemoteInputAuthority() || InputReservationV2 || (Stream && (FrameInputStream || IsTestInputOverrideEnabled()))) return false;
	if (FrameInputStreamV2 && FrameInputStreamV2 != Stream) FrameInputStreamV2->RequestStop();
	FrameInputStreamV2 = MoveTemp(Stream);
	bProducedInputAuthority.store(true, std::memory_order_release);
	bInputFrameRejectedV2 = false; bResetProducedWheeledInputs = true;
	return true;
}

bool USpeedWheeledComponent::NeutralizeProducedInputAtBoundary()
{
	check(IsInGameThread());
	// This method requires an acknowledged live worker boundary, not merely a
	// stopped or missing worker. The controller owns that distinction.
	if (Speed::Input::FPresentationInputScope::IsActive() || InputReservationV2
		|| ReservedInputFrameV2 || ConsumedFrameInputStreamV2 || !CanNeutralizeProducedInputStateAtBoundary()) return false;
	WheeledPhysicalInput.Throttle = 0; WheeledPhysicalInput.Brake = 0; WheeledPhysicalInput.Steer = 0;

	PublishedWheeledNetworkInput.store(std::shared_ptr<const FCompletedWheeledInput>{}, std::memory_order_seq_cst);
	SyncWheeledPhysicalInputToState(); ResetProducedInputState();
	return PublishInputCancellationAtBoundary();
}

bool USpeedWheeledComponent::NeutralizeProducedInputAfterOwnerJoined()
{
	check(IsInGameThread());
	// A joined thread must have finalized/aborted on its own lane. A leftover
	// token or derived transaction is an invariant failure, never GT cleanup.
	return NeutralizeProducedInputAtBoundary();
}

bool USpeedWheeledComponent::ConsumeProducedWheeledInputsV2(uint64 Frame,
	const std::shared_ptr<Speed::Input::V2::FInputStream>& Stream)
{
	using namespace Speed::Input::V2;
	// A forgotten token is an invariant failure, never silently overwritten.
	if (InputReservationV2) { bInputFrameRejectedV2 = true; return true; }
	bInputFrameRejectedV2 = false;
	auto Input = Stream->Consume(Frame);
	// Retain the capability before calling any game hook. If a hook throws,
	// the world's abort path must still be able to close this reservation.
	if (Input.Reservation)
	{
		ConsumedFrameInputStreamV2 = Stream;
		InputReservationV2 = Input.Reservation; ReservedInputFrameV2 = Frame;
	}
	bool Valid = !IsTestInputOverrideEnabled() && Input.Status == EConsumeStatus::Ready
		&& Input.Frame && Input.Reservation && Input.Targets.Valid && ValidateProducedInputFrameV2(*Input.Frame);
	if (Valid)
	{
		if (Input.Frame->GetData().Reset) ResetProducedInputState();
		WheeledPhysicalInput.Throttle = Input.Targets.ThrottleValue;
		WheeledPhysicalInput.Brake = Input.Targets.BrakeValue;
		WheeledPhysicalInput.Steer = Input.Targets.SteeringValue;
		Valid = ApplyProducedInputFrameV2(*Input.Frame);
	}
	if (Valid) Valid = Stream->ConfirmPhysicalCommit(*Input.Reservation, true)
		&& Stream->PreparePublication(*Input.Reservation);
	if (!Valid)
	{
		if (Input.Reservation) Stream->Abort(*Input.Reservation, EAbortReason::ApplicationFailed);
		InputReservationV2.reset(); ReservedInputFrameV2.reset(); ConsumedFrameInputStreamV2.reset();
		Stream->RequestStop(); bInputFrameRejectedV2 = true;
		WheeledPhysicalInput.Throttle = 0; WheeledPhysicalInput.Brake = 0; WheeledPhysicalInput.Steer = 0;
		ResetProducedInputState(); return true;
	}
	return true;
}

bool USpeedWheeledComponent::ValidateCanonicalFrameCommit(uint64 Frame) const
{
	if (bInputFrameRejectedV2 || (LegacyWheeledOwner && !LegacyWheeledOwner->CanComplete(Frame))
		|| !PrepareWheeledNetworkInput(Frame)) return false;
	if (CanonicalInputSnapshot) return bCanonicalInputPending && CanonicalInputSnapshot->Input.GetData().ConsumptionFrame == Frame;
	if (!InputReservationV2) return !ConsumedFrameInputStreamV2;
	return ReservedInputFrameV2 && *ReservedInputFrameV2 == Frame && ConsumedFrameInputStreamV2
		&& ConsumedFrameInputStreamV2->PrepareFinalization(*InputReservationV2);
}

bool USpeedWheeledComponent::CommitCanonicalFrame(uint64 Frame) noexcept
{
	ClearWheelPrimarySuspensionMisses();
	if (LegacyWheeledOwner && !LegacyWheeledOwner->Complete(Frame)) return false;
	PublishedWheeledNetworkInput.store(PreparedWheeledNetworkInput, std::memory_order_seq_cst);
	PreparedWheeledNetworkInput.reset();
	if (CanonicalInputSnapshot)
	{
		if (bInputFrameRejectedV2 || !bCanonicalInputPending || CanonicalInputSnapshot->Input.GetData().ConsumptionFrame != Frame) return false;
		bCanonicalInputPending = false;
		return true;
	}
	if (!InputReservationV2) return !bInputFrameRejectedV2 && !ConsumedFrameInputStreamV2;
	(void)Frame; // Validated and locked before the irreversible world publication.
	ConsumedFrameInputStreamV2->FinalizePreparedPublication();
	InputReservationV2.reset(); ReservedInputFrameV2.reset(); ConsumedFrameInputStreamV2.reset();
	return true;
}

void USpeedWheeledComponent::AbortCanonicalFrame(uint64, ECanonicalFrameAbortReason) noexcept
{
	ClearWheelPrimarySuspensionMisses();
	PreparedCanonicalInputFrame.Reset();
	if (LegacyWheeledOwner) LegacyWheeledOwner->Abort();
	PreparedWheeledNetworkInput.reset();
	PublishedWheeledNetworkInput.store(std::shared_ptr<const FCompletedWheeledInput>{}, std::memory_order_seq_cst);
	if (CanonicalInputSnapshot)
	{
		CanonicalInputSnapshot.reset(); bCanonicalInputPending = false; bInputFrameRejectedV2 = true;
	}
	if (!InputReservationV2) return;
	try
	{
		if (ConsumedFrameInputStreamV2)
			ConsumedFrameInputStreamV2->Abort(*InputReservationV2, Speed::Input::V2::EAbortReason::SnapshotPublicationFailed);
	}
	catch (...) {} // Terminal owner failure; never publish this reservation.
	InputReservationV2.reset(); ReservedInputFrameV2.reset(); ConsumedFrameInputStreamV2.reset();
	bInputFrameRejectedV2 = true;
}



namespace SpeedCameraInputPacking
{
uint32 Pack(const FSpeedCarCameraPhysicalInput& I)
{
	return uint32(I.Version) | (uint32(I.Flags) << 8) | (uint32(uint8(I.Yaw)) << 16) | (uint32(uint8(I.Pitch)) << 24);
}
FSpeedCarCameraPhysicalInput Unpack(uint32 Bits)
{
	FSpeedCarCameraPhysicalInput I;
	I.Version = uint8(Bits); I.Flags = uint8(Bits >> 8);
	I.Yaw = int8(uint8(Bits >> 16)); I.Pitch = int8(uint8(Bits >> 24));
	return I;
}
}

void USpeedWheeledComponent::EnableGenericCameraInput(bool bEnabled)
{
	check(IsInGameThread());
	FScopeLock CameraLock(&PendingCameraInputMutex);
	ClearHeldCameraInput();
	PendingCameraInputCommands.Reset();
	LastCameraCaptureHistoryFrame = INDEX_NONE;
	LastCameraCaptureActivationFrame = INDEX_NONE;
	LastCapturedCameraInput = FSpeedCarCameraPhysicalInput();
	bGenericCameraInputEnabled.store(bEnabled, std::memory_order_release);
}
bool USpeedWheeledComponent::PublishHeldCameraInput(const FSpeedCarCameraPhysicalInput& Input)
{
	check(IsInGameThread());
	if (!Input.IsValid()) return false;
	PendingCameraInput.store(SpeedCameraInputPacking::Pack(Input), std::memory_order_release);
	return true;
}
void USpeedWheeledComponent::ClearHeldCameraInput()
{
	PublishHeldCameraInput(FSpeedCarCameraPhysicalInput());
}
bool USpeedWheeledComponent::SetHeldCameraBack(bool bBack)
{
	check(IsInGameThread());
	auto I = SpeedCameraInputPacking::Unpack(PendingCameraInput.load(std::memory_order_acquire));
	I.Flags = 1 | (bBack ? 2 : 0);
	return PublishHeldCameraInput(I);
}
bool USpeedWheeledComponent::SetHeldCameraYaw(float Value)
{
	check(IsInGameThread());
	if (!FMath::IsFinite(Value)) return false;
	auto I = SpeedCameraInputPacking::Unpack(PendingCameraInput.load(std::memory_order_acquire));
	I.Flags |= 1;
	I.Yaw = FMath::RoundToInt(FMath::Clamp(Value, -1.0f, 1.0f) * 127.0f);
	return PublishHeldCameraInput(I);
}
bool USpeedWheeledComponent::SetHeldCameraPitch(float Value)
{
	check(IsInGameThread());
	if (!FMath::IsFinite(Value)) return false;
	auto I = SpeedCameraInputPacking::Unpack(PendingCameraInput.load(std::memory_order_acquire));
	I.Flags |= 1;
	I.Pitch = FMath::RoundToInt(FMath::Clamp(Value, -1.0f, 1.0f) * 127.0f);
	return PublishHeldCameraInput(I);
}
FSpeedCarCameraPhysicalInput USpeedWheeledComponent::CaptureNetworkCameraInput(
	int32 HistoryFrame, int32 ActivationFrame) const
{
	if(CanonicalCameraYawAction>=0 || CanonicalCameraPitchAction>=0)return FSpeedCarCameraPhysicalInput();
	FScopeLock CameraLock(&PendingCameraInputMutex);
	if (!bGenericCameraInputEnabled.load(std::memory_order_acquire) || IsTestInputOverrideEnabled() ||
		HistoryFrame == INDEX_NONE || ActivationFrame == INDEX_NONE) return FSpeedCarCameraPhysicalInput();
	if (HistoryFrame == LastCameraCaptureHistoryFrame && ActivationFrame == LastCameraCaptureActivationFrame)
		return LastCapturedCameraInput;
	const auto Input = SpeedCameraInputPacking::Unpack(PendingCameraInput.load(std::memory_order_acquire));
#if WITH_DEV_AUTOMATION_TESTS
	++CameraMailboxReadCount;
#endif
	if (!Input.IsValid()) return FSpeedCarCameraPhysicalInput();
	LastCameraCaptureHistoryFrame = HistoryFrame;
	LastCameraCaptureActivationFrame = ActivationFrame;
	LastCapturedCameraInput = Input;
	QueueCameraInputLocked(ActivationFrame, Input);
	return Input;
}

void USpeedWheeledComponent::QueueCameraInputForFrame(int32 ActivationFrame,
	const FSpeedCarCameraPhysicalInput& Input) const
{
	if(CanonicalCameraYawAction>=0 || CanonicalCameraPitchAction>=0)return;
	if (ActivationFrame == INDEX_NONE || !Input.IsValid()) return;
	FScopeLock CameraLock(&PendingCameraInputMutex);
	if (!bGenericCameraInputEnabled.load(std::memory_order_acquire) || IsTestInputOverrideEnabled()) return;
	QueueCameraInputLocked(ActivationFrame, Input);
}

void USpeedWheeledComponent::QueueCameraInputLocked(int32 ActivationFrame,
	const FSpeedCarCameraPhysicalInput& Input) const
{
	for (auto& Command : PendingCameraInputCommands)
	{
		if (Command.ActivationFrame == ActivationFrame) { Command.Input = Input; return; }
	}
	FPendingCameraInputCommand Command;
	Command.ActivationFrame = ActivationFrame;
	Command.Input = Input;
	PendingCameraInputCommands.Add(Command);
	PendingCameraInputCommands.Sort([](const FPendingCameraInputCommand& A, const FPendingCameraInputCommand& B)
		{ return A.ActivationFrame < B.ActivationFrame; });
	while (PendingCameraInputCommands.Num() > MaxPendingCameraInputs) PendingCameraInputCommands.RemoveAt(0);
}

void USpeedWheeledComponent::ConsumeQueuedCameraInputsForFrame(int32 CurrentFrame)
{
	if(CanonicalCameraYawAction>=0 || CanonicalCameraPitchAction>=0)return;
	FScopeLock CameraLock(&PendingCameraInputMutex);
	if (!bGenericCameraInputEnabled.load(std::memory_order_acquire) || IsTestInputOverrideEnabled()) return;
	int32 LastDue = INDEX_NONE;
	for (int32 Index = 0; Index < PendingCameraInputCommands.Num(); ++Index)
	{
		if (PendingCameraInputCommands[Index].ActivationFrame > CurrentFrame) break;
		LastDue = Index;
	}
	if (LastDue == INDEX_NONE) return;
	// Whole held value, once, after wheel processing. Multiple overdue captures
	// select the latest frame; no second GT read and no camera slew/state hash.
	const auto Input = PendingCameraInputCommands[LastDue].Input;
	WheeledPhysicalInput.Camera = Input;
	PendingCameraInputCommands.RemoveAt(0, LastDue + 1);
#if WITH_DEV_AUTOMATION_TESTS
	++CameraInputApplyCount;
#endif
}
bool USpeedWheeledComponent::ApplyProducedInputFrameV2(const Speed::Input::V2::FInputFrame& Frame)
{
    // Disabled by default: existing game adapters and the old explicit queue
    // retain their exact behavior. Enabled slots are immutable car setup.
    if(CanonicalCameraYawAction<0 && CanonicalCameraPitchAction<0)return true;
    FSpeedCarCameraPhysicalInput Camera;
    const auto Contract=Frame.GetContract();if(!Contract)return false;
    const auto ReadAxis=[&](int32 Slot,int8& Value)
    {
        if(Slot==-1){Value=0;return true;}
        if(Slot<0 || Slot>=int32(Speed::Input::ActionCount))return false;
        const auto* A=Contract->Find(Speed::Input::FActionId(Slot));
        if(!A || A->Type!=Speed::Input::V2::EActionType::Axis1D || A->Wiring!=Speed::Input::V2::EActionWiring::Wired || !A->Signed || A->Quantization!=127)return false;
        const auto V=Frame.GetData().Values[Slot];if(V < -127 || V>127)return false;
        Value=int8(V);return true;
    };
    if(!ReadAxis(CanonicalCameraYawAction,Camera.Yaw) || !ReadAxis(CanonicalCameraPitchAction,Camera.Pitch))return false;
    if(bGenericCameraInputEnabled.load(std::memory_order_acquire))Camera.Flags=1;
    else {Camera.Yaw=0;Camera.Pitch=0;}
    if(!Camera.IsValid())return false;
    WheeledPhysicalInput.Camera=Camera;
    return true;
}

void USpeedWheeledComponent::AppendWheelPresentationSnapshot(TArray<FSimulationWheelVisual>& Out) const
{
    Out.Reset();
    if(!bPublishWheelPresentation)return;
    Out.Reserve(WheelSubBodies.Num());
    for(const auto& Wheel:WheelSubBodies)
    {
        if(!Wheel) {Out.Reset();return;}
        const auto& R=Wheel->GetRenderData();
        FSimulationWheelVisual& V=Out.AddDefaulted_GetRef();
        V.Ordinal=uint32(Wheel->Idx());V.SuspensionOffset=Wheel->SpringDisplacement();
        V.SteeringRotation=R.SteerRotation;V.RollingRotation=R.RollRotation;
        V.bGrounded=Wheel->IsOnGround();
        V.bLandedThisFrame=V.bGrounded && !Wheel->WasOnGroundPreviousFrame();
        V.Throttle=float(WheeledPhysicalInput.Throttle)/255.f;
        V.Brake=float(WheeledPhysicalInput.Brake)/255.f;
    }
}

void USpeedWheeledComponent::AppendPresentationSnapshot(TArray<uint8>& OutPayload) const
{
	OutPayload.Reset();
	if (!bGenericCameraInputEnabled.load(std::memory_order_acquire) || !WheeledPhysicalInput.Camera.IsValid()) return;
	FSpeedCarCameraInputSnapshot Snapshot;
	Snapshot.bOnGround = IsOnTheGround();
	Snapshot.bBackCamera = WheeledPhysicalInput.Camera.IsBack();
	Snapshot.CameraYaw = static_cast<float>(WheeledPhysicalInput.Camera.Yaw) / 127.0f;
	Snapshot.CameraPitch = static_cast<float>(WheeledPhysicalInput.Camera.Pitch) / 127.0f;
	Snapshot.Write(OutPayload);
}



void USpeedWheeledComponent::RestoreWheeledPhysicalInputFromState()
{
	WheeledPhysicalInput.bCanMove = CanMove();
	WheeledPhysicalInput.Throttle = WheeledPhysicsState.PhysicalThrottleInput;
	WheeledPhysicalInput.Brake = WheeledPhysicsState.PhysicalBrakeInput;
	WheeledPhysicalInput.Steer = WheeledPhysicsState.PhysicalSteerInput;
}

void USpeedWheeledComponent::SyncWheeledPhysicalInputToState()
{
	WheeledPhysicsState.PhysicalThrottleInput = WheeledPhysicalInput.Throttle;
	WheeledPhysicsState.PhysicalBrakeInput = WheeledPhysicalInput.Brake;
	WheeledPhysicsState.PhysicalSteerInput = WheeledPhysicalInput.Steer;
}





void USpeedWheeledComponent::SetTestInputOverrideEnabled(const bool bEnabled)
{
	if (Speed::Input::FPresentationInputScope::IsActive()) return;
	bTestInputOverrideEnabled.store(bEnabled, std::memory_order_release);
	FScopeLock CameraLock(&PendingCameraInputMutex);
	PendingCameraInputCommands.Reset();
	LastCameraCaptureHistoryFrame = INDEX_NONE;
	LastCameraCaptureActivationFrame = INDEX_NONE;
}





void USpeedWheeledComponent::UpdateState(float DeltaTime)
{
	// DO NOTHING HERE
}

void USpeedWheeledComponent::RecordPhysicsState()
{
	const int32 LF = GetCurrentFrame();
	const int32 Idx = LF % SpeedConstants::RecordedHistorySize;

	SyncWheeledPhysicalInputToState();

	RecordedBaseFrames[Idx] = LF;
	RecordedBaseStates[Idx] = BasePhysicsState;
	RecordedWheeledStates[Idx] = WheeledPhysicsState;

	// Print Kinematic state for debugging for the first 3 frames after can move
	/*if (CanMove() && NumFrame() - SinceCanMoveFrame < 3)
	{
		// Print kinematic state here
		UE_LOG(LogTemp, Log, TEXT("[%s(%s)] Recorded Kinematic State at frame %d: %s"), *GetOwner()->GetName(), *GetRole(), LF, *BasePhysicsState.Kinematic.ToString());
	}*/
}

bool USpeedWheeledComponent::GetBaseState(const int32& LocalFrame, FBasePhysicsState& OutState) const
{
	const int32 Idx = LocalFrame % SpeedConstants::RecordedHistorySize;
	if (RecordedBaseFrames[Idx] == LocalFrame)
	{
		OutState = RecordedBaseStates[Idx];
		return true;
	}
	return false;
}

bool USpeedWheeledComponent::GetWheeledState(const int32& LocalFrame, FWheeledPhysicsState& OutState) const
{
	const int32 Idx = LocalFrame % SpeedConstants::RecordedHistorySize;
	if (RecordedBaseFrames[Idx] == LocalFrame)
	{
		OutState = RecordedWheeledStates[Idx];
		return true;
	}
	return false;
}

void USpeedWheeledComponent::HandleGravity()
{
	if (bEnableGravity)
	{
		AddPhysAcceleration(FVector(0.0f, 0.0f, GravityZ));
	}
}

void USpeedWheeledComponent::PreGameplayTick(const float& DeltaTime, const float& SimTime)
{
	HandleGroundAirState();
	HandleGroundFriction(DeltaTime);
	HandleDamping(DeltaTime);
	HandleAngularDamping(DeltaTime);
	BeforeSupportAcceleration = GetPhysAcceleration();
	BeforeSupportAngularAcceleration = GetPhysAngularAcceleration();
	HandleSuspension(DeltaTime);
	/*if (CanMove() && CVarIAmSpeedDebugKinematics.GetValueOnAnyThread() != 0 && NumFrame() % 30 == 0)
	{
		UE_LOG(SpeedPhysicsLog, Log,
			TEXT("[%s(%s)][End PreGameplayTick] SinceCanMove=%d Wheels=%d COM=%s COMV=%s COMA=%s W=%s Alpha=%s"),
			*GetOwner()->GetName(),
			*GetRole(),
			NbFramesSinceCanMove(),
			NumWheelsOnGround(),
			*GetPhysCOM().ToString(),
			*GetPhysCOMVelocity().ToString(),
			*GetPhysAccelerationAtPoint(GetPhysCOM()).ToString(),
			*GetPhysAngularVelocity().ToString(),
			*GetPhysAngularAcceleration().ToString());
	}*/
}
void USpeedWheeledComponent::HandleDamping(const float& delta)
{
	if (PhysDamping <= 0.0)
	{
		return;
	}

	const FVector COMVelocity = GetPhysCOMVelocity();
	FVector NewCOMVelocity = (1 - PhysDamping) * COMVelocity;
	const float Speed = COMVelocity.Size();
	if (Speed <= 1.0f)
	{
		NewCOMVelocity = FVector::ZeroVector;
	}
	const FVector AccelerationToApply = (NewCOMVelocity - COMVelocity) / delta;
	AddPhysAcceleration(AccelerationToApply);
}
void USpeedWheeledComponent::HandleRestForce()
{
	if (!HitboxSubBody)
		return;

	if (!HitboxSubBody->HasPersistentGroundContact())
		return;

	const TArray<FVector>& Contacts = HitboxSubBody->GetGroundContacts();
	if (Contacts.Num() == 0)
		return;

	const bool bEdgeSupport = (Contacts.Num() == 2);

	// IMPORTANT: use persistent ground plane normal
	const FVector N = HitboxSubBody->GetGroundPlaneNormal().GetSafeNormal();

	// Total acceleration (world-space)
	const FVector Accel = GetPhysAcceleration();

	// --- HARD STOP: never apply rest force if we are separating from the plane ---
	const FVector Vcm = GetPhysCOMVelocity();
	const float vN = FVector::DotProduct(Vcm, N);

	// If separating or stationary relative to plane, DO NOT apply rest force
	constexpr float VN_SEP_EPS = 3.0f; // cm/s
	if (vN >= VN_SEP_EPS)
		return;

	// Now check acceleration INTO the plane
	const float aN = FVector::DotProduct(Accel, N);
	if (aN >= 0.f)
		return;

	// Reaction force cancels normal acceleration
	const FVector RestForce = -Mass * aN * N;

	// ---------------------------------------------------------------------
	// Force application policy:
	//  - Face contact (>=3): distribute on manifold (stability)
	//  - Edge contact (==2): apply at COM to avoid creating stabilizing torque
	// ---------------------------------------------------------------------
	if (!bEdgeSupport)
	{
		const FVector ForcePerContact = RestForce / float(Contacts.Num());
		for (const FVector& P : Contacts)
		{
			AddPhysForceAtPoint(ForcePerContact, P, HitboxSubBody);
		}
	}
	else
	{
		// Apply at COM: same net force, near-zero artificial torque
		const FVector COM = HitboxSubBody->GetKinematicsFromOwner(NumFrame() + 1).Location;
		// AddForceOnHitboxAtLocation(RestForce, COM, Delta);
		AddPhysAcceleration(-aN * N);
	}

	// ---------------------------------------------------------------------
	// Angular edge constraint: DISABLE on edge support and during edge recover
	// because it prevents the car from falling off the edge.
	// ---------------------------------------------------------------------
	if (!bEdgeSupport)
	{
		FVector LockAxisWorld = FVector::ZeroVector;
		if (HitboxSubBody->ComputeEdgeLockAxis(
			HitboxSubBody->GetGroundPlaneNormal(),
			Contacts,
			LockAxisWorld))
		{
			// remove forbidden component in WORLD space directly
			const float a = FVector::DotProduct(GetPhysAngularAcceleration(), LockAxisWorld);
			constexpr float A_EPS = 0.02f;
			if (FMath::Abs(a) > A_EPS)
			{
				const FVector CorrectionWorld = -a * LockAxisWorld;
				AddPhysAngularAcceleration(CorrectionWorld);
			}
		}
	}
}

void USpeedWheeledComponent::UpdateAutoRecoverState()
{
}

bool USpeedWheeledComponent::TryApplyWheelFramePassiveLongitudinalFriction(
	const float,
	const float)
{
	return false;
}

bool USpeedWheeledComponent::TryApplyCustomWheelFrameLateralFriction(const float)
{
	return false;
}

FVector USpeedWheeledComponent::GetWheelFrictionApplicationPoint(
	const USWheelSubBody&,
	const FVector& ContactPoint,
	const FVector& SurfaceNormal) const
{
	FVector ChassisUp = GetPhysUpVector().GetSafeNormal();
	if (ChassisUp.IsNearlyZero())
	{
		ChassisUp = SurfaceNormal;
	}

	const FVector PhysCOM = GetPhysCOM();
	const FVector ContactArm = ContactPoint - PhysCOM;
	return PhysCOM + ContactArm - FVector::DotProduct(ContactArm, ChassisUp) * ChassisUp;
}


// RocketSim ground handling port: ZealanL/RocketSim c2baacb8f4b441dd8505e63c2aeb5a1679b60b02.
// MIT attribution and exact source paths are in ThirdPartyNotices/RocketSim-ground-handling.txt.
// This selects tire/drive laws only. IAS integration, contact acquisition, inertia,
// geometry, suspension and the physical clock are intentionally not replaced.
void USpeedWheeledComponent::ConfigureRocketSimGroundHandlingDefaults()
{
    bUseWheelFrameLateralFriction = true;
    bUseExplicitSteeringForce = false;
    bUseLegacySteeringVelocityState = false;
    bUseDriveModelLongitudinalFriction = true;
    bClampWheelFrameLateralImpulse = false;
    WheelFrameNormalInputFullFraction = 1.0f;
    WheelFrameNormalHalfInputFraction = 0.5f;
    WheelFrameLateralFrictionScale = 1.0f;
    WheelFrameZeroSteerLateralFrictionScale = 1.0f;
    WheelFrameLateralResponseScale = 1.0f;
    WheelFrameFrontLateralResponseScale = 1.0f;
    WheelFrameRearLateralResponseScale = 1.0f;
    WheelFrameSteeringRearLateralFrictionScale = 1.0f;
    WheelFrameLongitudinalScrubScale = 0.0f;
    WheelFrameLateralForwardLossScale = 1.0f;
    WheelFrameSteeringCurvatureScale = 1.0f;
    WheelFrameSteeringReferenceWheelbaseCm = 0.0f;
    WheelFrameUnsteeredAligningYawMaxRate = 0.0f;
    // Mode 1 uses the pinned 0.2 bilateral law, not exponential impulse relaxation.
    // WheelFrameLateralImpulseTimeConstant remains an inactive legacy field in this mode.
    LateralFrictionSlipThreshold = 5.0f;
    LateralForwardLossScaleCurve.Empty();
    LateralForwardLossSlipScaleCurve.Empty();
    SteeringForwardLossSpeedScaleCurve.Empty();
    SteerAngleFromSpeedCurve = {
        FVector2D(0.f, .53356f), FVector2D(500.f, .31930f),
        FVector2D(1000.f, .18203f), FVector2D(1500.f, .10570f),
        FVector2D(1750.f, .08507f), FVector2D(3000.f, .03454f)};
    HandbrakeSteerAngleFromSpeedCurve = {
        FVector2D(0.f, .39235f), FVector2D(2500.f, .12610f)};
    LateralFrictionScaleCurve = {FVector2D(0.f, 1.f), FVector2D(1.f, .2f)};
    LongitudinalFrictionScaleCurve.Empty();
    NonAcceleratingFrictionScaleCurve = {
        FVector2D(0.f, .1f), FVector2D(.7075f, .5f), FVector2D(1.f, 1.f)};
    DriveSpeedAccelScaleCurve = {
        FVector2D(0.f, 1.f), FVector2D(1400.f, .1f), FVector2D(1410.f, 0.f)};
    WheelFrameHandbrakeRiseRate = 5.0f;
    WheelFrameHandbrakeFallRate = 2.0f;
    WheelFrameHandbrakeNeutralFallRate = 0.0f;
    WheelFrameHandbrakeLateralImpulseScale = 1.0f;
    HandbrakeLateralImpulseScaleCurve.Empty();
    HandbrakeFrontLateralFrictionFactorCurve = {FVector2D(0.f, .1f)};
    HandbrakeRearLateralFrictionFactorCurve = {FVector2D(0.f, .1f)};
    HandbrakeFrontLateralFrictionSpeedScaleCurve.Empty();
    HandbrakeRearLateralFrictionSpeedScaleCurve.Empty();
    HandbrakeSteeringRearLateralFrictionScaleCurve = {FVector2D(0.f, 1.f)};
    HandbrakeSteeringRearLateralFrictionSlipScaleCurve = {FVector2D(0.f, 1.f)};
    HandbrakeLowSlipYawCorrectionScaleCurve = {FVector2D(0.f, 1.f)};
    HandbrakeLongitudinalFrictionFactorCurve = {
        FVector2D(0.f, .5f), FVector2D(1.f, .9f)};
    WheelFrameHandbrakeEntryDuration = 0.0f;
    WheelFrameHandbrakeEntryRearReleaseScale = 1.0f;
    WheelFrameHandbrakeFrontLateralResponseScale = 1.0f;
    WheelFrameHandbrakeRearLateralResponseScale = 1.0f;
    WheelFrameHandbrakeReverseFrontLateralResponseScale = 0.0f;
    WheelFrameHandbrakeReverseRearLateralResponseScale = 0.0f;
    WheelFrameHBContactResponseModel = 0;
    WheelFrameHandbrakeDriveForceScale = 1.0f;
    WheelFrameHandbrakeHalfInputFraction = 0.5f;
    WheelFrameHandbrakeQuarterInputFraction = 0.25f;
    ThrottleDeadzone = .001f;
    StoppingForwardSpeed = 25.0f;
    BrakingNoThrottleSpeedThreshold = .01f;
    CoastingBrakeFactor = .15f;
    MaxThrottleSpeed = 1410.f;
    ThrottleAccel = 1600.f;
    BrakeAccel = 3500.f;
    RocketSimGroundHandlingVersion = 1;
}

static TAutoConsoleVariable<int32> CVarIAmSpeedGroundForceContactAlongSuspension(
	TEXT("p.IAmSpeed.WheelFrame.GroundForceContactAlongSuspension"), -1,
	TEXT("Where the reference ground handling applies tire forces. 0: at the swept contact point. 1: where the suspension axis through the wheel centre meets the contact plane. Negative: each car's own value."));

static TAutoConsoleVariable<float> CVarIAmSpeedGroundSlipPointHeight(
	TEXT("p.IAmSpeed.WheelFrame.GroundSlipPointHeight"), -1000.0f,
	TEXT("Height in cm above the mass centre where the reference ground handling measures the slip of each wheel. -1000 or less: each car's own value."));

static FVector GroundSlipPoint(const USWheelSubBody& Wheel, const FVector& Up, const float CarValue)
{
    const float Forced = CVarIAmSpeedGroundSlipPointHeight.GetValueOnAnyThread();
    // The height is measured on the floor. On a sphere let through, the captures agree with the wheel itself.
    const float Height = Wheel.RestsOnSphereItLetsThrough() ? 0.0f : Forced <= -1000.0f ? CarValue : Forced;
    return Height == 0.0f ? Wheel.SteeringPos() : Wheel.SteeringPos() + Height * Up;
}

static FVector GroundForceContactPoint(const USWheelSubBody& Wheel, const bool bCarValue)
{
    const int32 Forced = CVarIAmSpeedGroundForceContactAlongSuspension.GetValueOnAnyThread();
    FVector Point;
    return (Forced < 0 ? bCarValue : Forced != 0) && Wheel.TryGetSuspensionAxisContactPoint(Point) ? Point : Wheel.GetHitContactPoint();
}

void USpeedWheeledComponent::ApplyRocketSimGroundLateralFriction(const float Delta)
{
    if (Delta <= 0.f || GetPhysMass() <= 0.f) return;
    UpdateWheelFrameHandbrakeValue(Delta);
    LateralTireSupportVelocity = FVector::ZeroVector;
    LateralTireSupportSpin = FVector::ZeroVector;
    AddRocketSimGroundLateralForces();
}

void USpeedWheeledComponent::RenewRocketSimGroundLateralFriction()
{
    if (LateralTireFrame != NumFrame()) return;
    // Taken back as it is: a body contact must not cut a part of it.
    SetPhysAcceleration(GetPhysAcceleration() - LateralTireAcceleration);
    SetPhysAngularAcceleration(GetPhysAngularAcceleration() - LateralTireAngularAcceleration);
    AddRocketSimGroundLateralForces();
}

void USpeedWheeledComponent::RenewRocketSimGroundLateralFrictionAfterSupport(const float Delta)
{
    if (LateralTireFrame != NumFrame() || Delta <= 0.f) return;
    LateralTireSupportVelocity = (GetPhysAcceleration() - BeforeSupportAcceleration) * Delta;
    LateralTireSupportSpin = (GetPhysAngularAcceleration() - BeforeSupportAngularAcceleration) * Delta;
    RenewRocketSimGroundLateralFriction();
}

void USpeedWheeledComponent::AddRocketSimGroundLateralForces()
{
    const float PhysicalMass = GetPhysMass();
    const FVector AccelerationBefore = GetPhysAcceleration();
    const FVector AngularAccelerationBefore = GetPhysAngularAcceleration();
    const float H = WheelFrameHandbrakeValue;
    const float Angle = FMath::Clamp(GetPhysSteeringInput(), -1.f, 1.f)
        * ComputeWheelFrameSteerAngle(FMath::Abs(GetPhysForwardSpeed()), 0.f, 0.f);
    const bool bSticky = HasBoostThrottleForRocketSimGroundHandling()
        || GetPhysThrottleInput() - GetPhysBrakeInput() != 0.f;
    const FVector COM = GetPhysCOM();
    const FVector Up = GetPhysUpVector().GetSafeNormal();
    const FMatrix InvInertia = ComputeWorldInvInertiaTensor();
    const bool bBodyPlane = KeepsLateralTireForceInBodyPlane();
    const bool bDebug = CVarIAmSpeedDebugWheelFrictionDetailed.GetValueOnAnyThread() != 0;
    const uint32 DebugEvery = static_cast<uint32>(FMath::Max(1, CVarIAmSpeedWheelFrameDebugIntervalFrames.GetValueOnAnyThread()));
    for (int32 Index = 0; Index < WheelSubBodies.Num(); ++Index)
    {
        const auto& Wheel = WheelSubBodies[Index];
        if (!Wheel || !Wheel->IsOnGround()) continue;
        const FVector Normal = Wheel->GetHitContactNormal().GetSafeNormal();
        if (Normal.IsNearlyZero() || Up.IsNearlyZero()) continue;
        const float TireShare = GetTireForceShare(*Wheel);
        if (TireShare <= 0.f) continue;
        // Car::_UpdateWheels uses the unprojected wheel axle for its curve input.
        FVector CurveAxle = GetPhysRightVector().GetSafeNormal();
        if (Index < 2) CurveAxle = FQuat(Up, Angle).RotateVector(CurveAxle);
        const FVector CurveLongitudinal = FVector::CrossProduct(CurveAxle, Normal);
        // btVehicleRL projects the axle only for the contact constraint/force.
        FVector Axle = bBodyPlane ? CurveAxle : CurveAxle - FVector::DotProduct(CurveAxle, Normal) * Normal;
        if (!Axle.Normalize()) continue;
        // Captures on a sphere let through: the axle is not projected. Else two wheels on both flanks of the sphere would brake a car that goes straight.
        if (Wheel->RestsOnSphereItLetsThrough()) Axle = CurveAxle;
        const FVector Longitudinal = FVector::CrossProduct(Axle, Normal).GetSafeNormal();
        const FVector Contact = GroundForceContactPoint(*Wheel, bGroundForceContactAlongSuspension || bBodyPlane);
        const FVector SlipPoint = GroundSlipPoint(*Wheel, Up, GroundSlipPointHeight);
        FVector HardVelocity = GetPhysVelocityAtPoint(SlipPoint) + LateralTireSupportVelocity
            + FVector::CrossProduct(LateralTireSupportSpin, SlipPoint - COM);
        FVector ContactVelocity = GetPhysVelocityAtPoint(Contact) + LateralTireSupportVelocity
            + FVector::CrossProduct(LateralTireSupportSpin, Contact - COM);
        FVector SupportVelocity;
        if (Wheel->TryGetPrescribedSupportVelocity(SlipPoint, SupportVelocity)) HardVelocity -= SupportVelocity;
        if (Wheel->TryGetPrescribedSupportVelocity(Contact, SupportVelocity)) ContactVelocity -= SupportVelocity;
        const float HardLat = FVector::DotProduct(HardVelocity, CurveAxle);
        const float HardLong = FVector::DotProduct(HardVelocity, CurveLongitudinal);
        const float Slip = FMath::Abs(HardLat) > 5.f
            ? FMath::Abs(HardLat) / (FMath::Abs(HardLong) + FMath::Abs(HardLat)) : 0.f;
        float Grip = EvaluateLinearFloatCurve(LateralFrictionScaleCurve, Slip, 1.f);
        Grip *= FMath::Lerp(1.f, .1f, H);
        if (!bSticky) Grip *= EvaluateLinearFloatCurve(NonAcceleratingFrictionScaleCurve, Normal.Z, 1.f);
        const FVector Arm = Contact - COM;
        const FVector RxAxis = FVector::CrossProduct(Arm, Axle);
        const FVector EffectiveMassTerm = FVector::CrossProduct(InvInertia.TransformVector(RxAxis), Arm);
        const float Denom = (1.f / PhysicalMass) + FVector::DotProduct(EffectiveMassTerm, Axle);
        if (!FMath::IsFinite(Denom) || Denom <= 0.f) continue;
        const float ContactLat = FVector::DotProduct(ContactVelocity, Axle);
        // btContactConstraint.cpp: damping .2; btVehicleRL.cpp: mass/3, then dt.
        // AddPhysForceAtPoint supplies that same force to the existing IAS integrator.
        const FVector Force = Axle * (-.2f * ContactLat / Denom) * (PhysicalMass / 3.f) * Grip * TireShare;
        const FVector Point = COM + Arm - FVector::DotProduct(Arm, Up) * Up;
        AddPhysForceAtPoint(Force, Point);
        if (bDebug && NumFrame() % DebugEvery == 0)
            UE_LOG(SpeedPhysicsLog, Log, TEXT("[RocketSimGroundWheel] Version=1 Frame=%d Wheel=%d H=%.6f Slip=%.6f Grip=%.6f Denom=%.9f ContactLat=%.6f Force=%s Point=%s"),
                NumFrame(), Index, H, Slip, Grip, Denom, ContactLat, *Force.ToString(), *Point.ToString());
    }
    LateralTireAcceleration = GetPhysAcceleration() - AccelerationBefore;
    LateralTireAngularAcceleration = GetPhysAngularAcceleration() - AngularAccelerationBefore;
    LateralTireFrame = NumFrame();
}

void USpeedWheeledComponent::ApplyRocketSimGroundDriveAcceleration()
{
    const float PhysicalMass = GetPhysMass();
    const uint8 Grounded = NumWheelsOnGround();
    // Car::_UpdateWheels: boost with remaining fuel forces realThrottle=1.
    const float SignedThrottle = HasBoostThrottleForRocketSimGroundHandling() ? 1.f
        : FMath::Clamp(GetPhysThrottleInput() - GetPhysBrakeInput(), -1.f, 1.f);
    const float Speed = GetPhysForwardSpeed();
    const float AbsSpeed = FMath::Abs(Speed);
    float EngineThrottle = SignedThrottle;
    float Brake = 0.f;
    if (!IsHandbrakingForWheelFriction())
    {
        if (FMath::Abs(SignedThrottle) >= .001f)
        {
            if (AbsSpeed > 25.f && FMath::Sign(SignedThrottle) != FMath::Sign(Speed))
            {
                Brake = 1.f;
                if (AbsSpeed > .01f) EngineThrottle = 0.f;
            }
        }
        else
        {
            EngineThrottle = 0.f;
            Brake = AbsSpeed < 25.f ? 1.f : .15f;
        }
    }
    float DriveScale = EvaluateLinearFloatCurve(DriveSpeedAccelScaleCurve, AbsSpeed, 0.f);
    if (Grounded < 3) DriveScale *= .25f;
    // RLConst CAR_MASS_BT=180; four wheels give1600cm/s2 at zero speed.
    const float EngineForcePerWheel = EngineThrottle * (180.f * 400.f) * DriveScale;
    const float BrakeLimit = Brake * (180.f * (14.25f + 1.f / 3.f));
    const float H = WheelFrameHandbrakeValue;
    const float Angle = FMath::Clamp(GetPhysSteeringInput(), -1.f, 1.f)
        * ComputeWheelFrameSteerAngle(AbsSpeed, 0.f, 0.f);
    const bool bSticky = SignedThrottle != 0.f;
    const FVector COM = GetPhysCOM();
    const FVector Up = GetPhysUpVector().GetSafeNormal();
    const bool bDebug = CVarIAmSpeedDebugWheelFrictionDetailed.GetValueOnAnyThread() != 0;
    const uint32 DebugEvery = static_cast<uint32>(FMath::Max(1, CVarIAmSpeedWheelFrameDebugIntervalFrames.GetValueOnAnyThread()));

    FVector LandingCOMVelocity = FVector::ZeroVector;
    const float LandingBrakeFraction = [&]()
    {
        if (bSticky || GetPhysThrottleInput() != 0.f || GetPhysBrakeInput() != 0.f
            || H > 0.f || Brake <= 0.f || WheelSubBodies.Num() != 4 || (Grounded != 2 && Grounded != 4))
        {
            return 1.f;
        }

        const bool bSuspensionDisabled = DisableSuspensionThisFrame();
        const bool bUsePartialAxle = Grounded == 2 && bSuspensionDisabled;
        const bool bUseLoadedAxles = Grounded == 4 && !bSuspensionDisabled && Brake == 1.f;
        if (!bUsePartialAxle && !bUseLoadedAxles)
        {
            return 1.f;
        }

        constexpr double NormalTolerance = 0.001;
        constexpr double ContactPlaneToleranceCm = 0.1;
        constexpr double MinDescentSpeedCmS = 25.0;
        FVector SupportNormal = FVector::ZeroVector;
        FVector SupportPoint = FVector::ZeroVector;
        double AxleNormalSpeedSum[2] = {};
        int32 AxleContactCount[2] = {};

        for (int32 Index = 0; Index < WheelSubBodies.Num(); ++Index)
        {
            const auto& Wheel = WheelSubBodies[Index];
            if (!Wheel || !Wheel->IsOnGround())
            {
                continue;
            }
            if (bUseLoadedAxles && !(Wheel->GetSuspensionForce() > 0.f))
            {
                return 1.f;
            }

            const FVector Normal = Wheel->GetHitContactNormal().GetSafeNormal();
            const FVector Contact = Wheel->GetHitContactPoint();
            FVector SupportVelocity = FVector::ZeroVector;
            if (Normal.IsNearlyZero()
                || (Wheel->TryGetPrescribedSupportVelocity(Contact, SupportVelocity) && !SupportVelocity.IsNearlyZero()))
            {
                return 1.f;
            }

            if (SupportNormal.IsZero())
            {
                SupportNormal = Normal;
                SupportPoint = Contact;
            }
            else if (!Normal.Equals(SupportNormal, NormalTolerance)
                || FMath::Abs(FVector::DotProduct(Contact - SupportPoint, SupportNormal)) > ContactPlaneToleranceCm)
            {
                return 1.f;
            }

            // The drive path assigns indices 0 and 1 to the front axle.
            const int32 Axle = Index < 2 ? 0 : 1;
            ++AxleContactCount[Axle];
            if (bUseLoadedAxles)
            {
                AxleNormalSpeedSum[Axle] +=
                    FVector::DotProduct(GetPhysVelocityAtPoint(Contact), SupportNormal);
            }
        }

        LandingCOMVelocity = GetPhysCOMVelocity();
        const double DescentSpeed = -FVector::DotProduct(LandingCOMVelocity, SupportNormal);
        if (DescentSpeed <= MinDescentSpeedCmS)
        {
            return 1.f;
        }
        if (bUsePartialAxle)
        {
            // A pivot on two contacts of the same axle can have no applied suspension.
            return AxleContactCount[0] == 2 || AxleContactCount[1] == 2 ? 0.f : 1.f;
        }
        if (AxleContactCount[0] != 2 || AxleContactCount[1] != 2)
        {
            return 1.f;
        }
        const double AxleNormalSpeedSpread = 0.5 * FMath::Abs(AxleNormalSpeedSum[0] - AxleNormalSpeedSum[1]);
        return AxleNormalSpeedSpread > DescentSpeed ? .15f : 1.f;
    }();

    for (int32 Index = 0; Index < WheelSubBodies.Num(); ++Index)
    {
        const auto& Wheel = WheelSubBodies[Index];
        if (!Wheel || !Wheel->IsOnGround()) continue;
        const FVector Normal = Wheel->GetHitContactNormal().GetSafeNormal();
        if (Normal.IsNearlyZero() || Up.IsNearlyZero()) continue;
        const float TireShare = GetTireForceShare(*Wheel);
        if (TireShare <= 0.f) continue;
        // Car::_UpdateWheels uses the unprojected wheel axle for its curve input.
        FVector CurveAxle = GetPhysRightVector().GetSafeNormal();
        if (Index < 2) CurveAxle = FQuat(Up, Angle).RotateVector(CurveAxle);
        const FVector CurveLongitudinal = FVector::CrossProduct(CurveAxle, Normal);
        // btVehicleRL projects the axle only for the contact constraint/force.
        FVector Axle = CurveAxle - FVector::DotProduct(CurveAxle, Normal) * Normal;
        if (!Axle.Normalize()) continue;
        const FVector Longitudinal = FVector::CrossProduct(Axle, Normal).GetSafeNormal();
        const FVector Contact = GroundForceContactPoint(*Wheel, bGroundForceContactAlongSuspension);
        const FVector SlipPoint = GroundSlipPoint(*Wheel, Up, GroundSlipPointHeight);
        FVector HardVelocity = GetPhysVelocityAtPoint(SlipPoint);
        FVector ContactVelocity = GetPhysVelocityAtPoint(Contact);
        FVector SupportVelocity;
        if (Wheel->TryGetPrescribedSupportVelocity(SlipPoint, SupportVelocity)) HardVelocity -= SupportVelocity;
        if (Wheel->TryGetPrescribedSupportVelocity(Contact, SupportVelocity)) ContactVelocity -= SupportVelocity;
        const float HardLat = FVector::DotProduct(HardVelocity, CurveAxle);
        const float HardLong = FVector::DotProduct(HardVelocity, CurveLongitudinal);
        const float Slip = FMath::Abs(HardLat) > 5.f
            ? FMath::Abs(HardLat) / (FMath::Abs(HardLong) + FMath::Abs(HardLat)) : 0.f;
        float Grip = H > 0.f ? FMath::Lerp(1.f, EvaluateLinearFloatCurve(HandbrakeLongitudinalFrictionFactorCurve, Slip, 1.f), H) : 1.f;
        if (!bSticky) Grip *= EvaluateLinearFloatCurve(NonAcceleratingFrictionScaleCurve, Normal.Z, 1.f);
        float ForceAmount = EngineForcePerWheel;
        if (EngineForcePerWheel == 0.f)
        {
            const float ContactLong = FVector::DotProduct(ContactVelocity, Longitudinal);
            // Source rolling-friction velocity clamp, with both units converted to cm.
            const float RollingForce = -ContactLong * 113.73963f;
            float WheelBrakeLimit = BrakeLimit;
            if (LandingBrakeFraction < 1.f)
            {
                // Wheel slip can decrease while the brake adds longitudinal kinetic energy to the chassis.
                const double ChassisLong = FVector::DotProduct(LandingCOMVelocity, Longitudinal);
                const float LandingBrakeLimit = BrakeLimit * LandingBrakeFraction;
                if (RollingForce * ChassisLong > 0.0 && FMath::Abs(RollingForce) > LandingBrakeLimit)
                {
                    WheelBrakeLimit = LandingBrakeLimit;
                    if (bDebug && NumFrame() % DebugEvery == 0)
                    {
                        UE_LOG(SpeedPhysicsLog, Log, TEXT("[NeutralLandingBrake] Frame=%d Wheel=%d Grounded=%d Fraction=%.6f ContactLong=%.6f ChassisLong=%.6f Limit=%.6f"),
                            NumFrame(), Index, Grounded, LandingBrakeFraction, ContactLong, ChassisLong, WheelBrakeLimit);
                    }
                }
            }

            ForceAmount = WheelBrakeLimit > 0.f
                ? FMath::Clamp(RollingForce, -WheelBrakeLimit, WheelBrakeLimit) * (PhysicalMass / 3.f) : 0.f;
        }
        const FVector Force = Longitudinal * ForceAmount * Grip * TireShare;
        const FVector Arm = Contact - COM;
        const FVector Point = COM + Arm - FVector::DotProduct(Arm, Up) * Up;
        AddPhysForceAtPoint(Force, Point);
        if (bDebug && NumFrame() % DebugEvery == 0)
            UE_LOG(SpeedPhysicsLog, Log, TEXT("[RocketSimGroundDrive] Version=1 Frame=%d Wheel=%d H=%.6f Engine=%.6f Brake=%.6f Slip=%.6f Grip=%.6f Force=%s"),
                NumFrame(), Index, H, EngineThrottle, Brake, Slip, Grip, *Force.ToString());
    }
    // Preserve the existing IAS partial-contact air-throttle contribution.
    if (Grounded < 4)
    {
        FVector AirForward = GetPhysForwardVector();
        const FVector GroundNormal = GetNormalFromWheels().GetSafeNormal();
        AirForward -= FVector::DotProduct(AirForward, GroundNormal) * GroundNormal;
        if (AirForward.Normalize())
        {
            const float AirAccel = EngineThrottle >= 0.f ? EngineThrottle * AirForwardThrottle : EngineThrottle * AirBackwardThrottle;
            AddPhysAcceleration(AirForward * AirAccel * (1.f - static_cast<float>(Grounded) / 4.f));
        }
    }
}

void USpeedWheeledComponent::ApplyWheelFrameLateralFriction(const float& delta)
{
    if (RocketSimGroundHandlingVersion == 1)
    {
        ApplyRocketSimGroundLateralFriction(delta);
        return;
    }
	if (delta <= KINDA_SMALL_NUMBER)
		return;
	if (TryApplyCustomWheelFrameLateralFriction(delta))
		return;

	UpdateWheelFrameHandbrakeValue(delta);

	if (GetLocalSideFriction() <= KINDA_SMALL_NUMBER)
		return;

	const float ForwardSpeed = GetPhysForwardSpeed();
	const float AbsForwardSpeed = FMath::Abs(ForwardSpeed);
	const float SteeringRearReverseScaleOverride = CVarIAmSpeedWheelFrameSteeringRearLateralFrictionReverseScale.GetValueOnAnyThread();
	const bool bUseSteeringRearReverseScale = ForwardSpeed < -KINDA_SMALL_NUMBER && SteeringRearReverseScaleOverride >= 0.0f;
	float DebugNormalRearAppliedScale = 1.0f;

	const float PlanarGroundSpeed = GetPhysCOMVelocity().Size2D();
	const float AbsSteeringInput = FMath::Abs(FMath::Clamp(GetPhysSteeringInput(), -1.0f, 1.0f));
	const float TargetRadius = ComputeSteeringRadius(ForwardSpeed, AbsSteeringInput);
	float Wheelbase = 0.0f;
	{
		const FVector SurfaceNormal = GetNormalFromWheels().GetSafeNormal();
		FVector ForwardDir = GetPhysForwardVector() - FVector::DotProduct(GetPhysForwardVector(), SurfaceNormal) * SurfaceNormal;
		if (ForwardDir.Normalize())
		{
			float MinForwardOffset = BIG_NUMBER;
			float MaxForwardOffset = -BIG_NUMBER;
			for (const TObjectPtr<USWheelSubBody>& Wheel : WheelSubBodies)
			{
				if (!Wheel)
					continue;

				const float ForwardOffset = FVector::DotProduct(Wheel->SteeringPos() - GetPhysCOM(), ForwardDir);
				MinForwardOffset = FMath::Min(MinForwardOffset, ForwardOffset);
				MaxForwardOffset = FMath::Max(MaxForwardOffset, ForwardOffset);
			}
			Wheelbase = FMath::Max(0.0f, MaxForwardOffset - MinForwardOffset);
		}
	}
	const float MaxSteerAngle = ComputeWheelFrameSteerAngle(AbsForwardSpeed, TargetRadius, Wheelbase);
	float NormalSteerFraction = 0.0f;
	const bool bUseNormalSteerFraction = TryComputeWheelFrameNormalSteeringInputFraction(NormalSteerFraction);
	const float ReferenceSteerAngle = bUseNormalSteerFraction
		? NormalSteerFraction * MaxSteerAngle
		: FMath::Clamp(GetPhysSteeringInput(), -1.0f, 1.0f)
			* SteeringInputCalibrationScale(GetPhysSteeringInput()) * MaxSteerAngle;
	const float SteerAngle = AdaptWheelFrameSteerAngleToReferenceGeometry(ReferenceSteerAngle);
	const float SlipThreshold = FMath::Max(0.0f, LateralFrictionSlipThreshold);
	const bool bIsAccelerating = IsAcceleratingForWheelFriction();
	const float GroundedWheelCountForFriction = FMath::Max(1.0f, static_cast<float>(NumWheelsOnGround()));
	const float MaxTotalLateralAccel = FMath::Max(0.0f, GetLocalSideFriction()) * (GroundedWheelCountForFriction / 4.0f);
	const float MaxLateralAccelPerWheel = MaxTotalLateralAccel / GroundedWheelCountForFriction;
	const int32 ClampLateralImpulseOverride = CVarIAmSpeedWheelFrameClampLateralImpulse.GetValueOnAnyThread();
	const bool bClampLateralImpulse = ClampLateralImpulseOverride >= 0 ? ClampLateralImpulseOverride != 0 : bClampWheelFrameLateralImpulse;
	const bool bDebugWheelFriction = CVarIAmSpeedDebugWheelFriction.GetValueOnAnyThread() != 0;
	const bool bDebugWheelFrictionDetailed = CVarIAmSpeedDebugWheelFrictionDetailed.GetValueOnAnyThread() != 0;
	const uint32 DetailedDebugIntervalFrames = static_cast<uint32>(FMath::Max(1, CVarIAmSpeedWheelFrameDebugIntervalFrames.GetValueOnAnyThread()));
	int32 DebugGroundedWheels = 0;
	float DebugAbsLatSpeedSum = 0.0f;
	float DebugAbsLongSpeedSum = 0.0f;
	float DebugMaxAbsLatSpeed = 0.0f;
	float DebugFrictionInputSum = 0.0f;
	float DebugFrictionScaleSum = 0.0f;
	float DebugLatAccelSum = 0.0f;
	float DebugScrubAccelSum = 0.0f;
	FVector DebugTotalForce = FVector::ZeroVector;
	FVector DebugAppliedAccel = FVector::ZeroVector;
	FVector DebugApplicationPointSum = FVector::ZeroVector;
	int32 DebugApplicationPointCount = 0;
	float DebugYawTorque = 0.0f;
	float DebugFrontYawTorque = 0.0f;
	float DebugRearYawTorque = 0.0f;
	float DebugFrontAbsLatSpeedSum = 0.0f;
	float DebugRearAbsLatSpeedSum = 0.0f;
	int32 DebugFrontWheelCount = 0;
	int32 DebugRearWheelCount = 0;
	const float HandbrakeFrictionValue = WheelFrameHandbrakeValue;
	float DebugSteeringRearReleaseScale = 1.0f;

	for (int32 WheelIndex = 0; WheelIndex < WheelSubBodies.Num(); ++WheelIndex)
	{
		const TObjectPtr<USWheelSubBody>& Wheel = WheelSubBodies[WheelIndex];
		if (!Wheel || !Wheel->IsOnGround())
			continue;

		const FVector SurfaceNormal = Wheel->GetHitContactNormal().GetSafeNormal();
		if (SurfaceNormal.IsNearlyZero())
			continue;

		const float FrictionStateScale = bIsAccelerating ? 1.0f :
			FMath::Max(0.0f, EvaluateLinearFloatCurve(NonAcceleratingFrictionScaleCurve, SurfaceNormal.Z, 1.0f));

		FVector ForwardDir = GetPhysForwardVector() - FVector::DotProduct(GetPhysForwardVector(), SurfaceNormal) * SurfaceNormal;
		if (!ForwardDir.Normalize())
			continue;

		FVector LateralDir = FVector::CrossProduct(SurfaceNormal, ForwardDir).GetSafeNormal();
		const bool bFrontWheel = WheelIndex < 2;
		if (bFrontWheel && !FMath::IsNearlyZero(SteerAngle))
		{
			LateralDir = FQuat(SurfaceNormal, SteerAngle).RotateVector(LateralDir).GetSafeNormal();
		}

		const FVector LongitudinalDir = FVector::CrossProduct(LateralDir, SurfaceNormal).GetSafeNormal();
		const FVector ContactPoint = Wheel->GetHitContactPoint();
		const FVector HardPoint = Wheel->SteeringPos();

		// RocketSim evaluates its tire friction curve from the projected hard point,
		// then resolves the bilateral lateral impulse at the actual wheel contact.
		FVector HardPointVelocity = GetPhysVelocityAtPoint(HardPoint);
        FVector PrescribedSurfaceVelocity;
        if(Wheel->TryGetPrescribedSupportVelocity(HardPoint,PrescribedSurfaceVelocity))HardPointVelocity-=PrescribedSurfaceVelocity;
		const float CurveLateralSpeed = FVector::DotProduct(HardPointVelocity, LateralDir);
		const float CurveLongitudinalSpeed = FVector::DotProduct(HardPointVelocity, LongitudinalDir);
		const float AbsCurveLateralSpeed = FMath::Abs(CurveLateralSpeed);
		const float AbsLongitudinalSpeed = FMath::Abs(CurveLongitudinalSpeed);
		FVector ContactVelocity = GetPhysVelocityAtPoint(ContactPoint);
        if(Wheel->TryGetPrescribedSupportVelocity(ContactPoint,PrescribedSurfaceVelocity))ContactVelocity-=PrescribedSurfaceVelocity;
		const float LateralSpeed = FVector::DotProduct(ContactVelocity, LateralDir);
		FVector ChassisUp = GetPhysUpVector().GetSafeNormal();
		if (ChassisUp.IsNearlyZero())
		{
			ChassisUp = SurfaceNormal;
		}
		const FVector PhysCOM = GetPhysCOM();
		const FVector ContactArm = ContactPoint - PhysCOM;
		const FVector ProjectedContactArm = ContactArm - FVector::DotProduct(ContactArm, ChassisUp) * ChassisUp;
		const FVector ForceApplicationPoint = GetWheelFrictionApplicationPoint(*Wheel, ContactPoint, SurfaceNormal);
		if (bDebugWheelFriction)
		{
			++DebugGroundedWheels;
			const float AbsLateralSpeed = FMath::Abs(LateralSpeed);
			DebugAbsLatSpeedSum += AbsLateralSpeed;
			DebugAbsLongSpeedSum += AbsLongitudinalSpeed;
			DebugMaxAbsLatSpeed = FMath::Max(DebugMaxAbsLatSpeed, AbsLateralSpeed);
			if (bFrontWheel)
			{
				DebugFrontAbsLatSpeedSum += AbsLateralSpeed;
				++DebugFrontWheelCount;
			}
			else
			{
				DebugRearAbsLatSpeedSum += AbsLateralSpeed;
				++DebugRearWheelCount;
			}
		}
		if (!FMath::IsNearlyZero(LateralSpeed))
		{
			const float AbsLateralSpeed = FMath::Abs(LateralSpeed);
			float FrictionCurveInput = 0.0f;
			if (AbsCurveLateralSpeed > SlipThreshold)
			{
				FrictionCurveInput = FMath::Abs(CurveLateralSpeed) / FMath::Max(KINDA_SMALL_NUMBER, AbsLongitudinalSpeed + FMath::Abs(CurveLateralSpeed));
			}

			float FrictionScale = FMath::Max(0.0f, EvaluateLinearFloatCurve(LateralFrictionScaleCurve, FrictionCurveInput, 1.0f));
			if (HandbrakeFrictionValue > KINDA_SMALL_NUMBER)
			{
				const bool bIsFrontWheel = WheelIndex <= 1;
				const float DirectionBlend = IsHandbrakingForwardForWheelFriction() ? 1.0f : 0.0f;

				const float FrontFactorOverride = CVarIAmSpeedWheelFrameHandbrakeFrontLateralFrictionFactor.GetValueOnAnyThread();
				const float FrontCurveFactor = FMath::Max(
					0.0f,
					FrontFactorOverride >= 0.0f
						? FrontFactorOverride
						: EvaluateLinearFloatCurve(HandbrakeFrontLateralFrictionFactorCurve, FrictionCurveInput, 1.0f)
				);
				const float RearFactorOverride = CVarIAmSpeedWheelFrameHandbrakeRearLateralFrictionFactor.GetValueOnAnyThread();
				const float RearCurveFactor = FMath::Max(
					0.0f,
					RearFactorOverride >= 0.0f
						? RearFactorOverride
						: EvaluateLinearFloatCurve(HandbrakeRearLateralFrictionFactorCurve, FrictionCurveInput, 1.0f)
				);
				const float FrontSpeedScale = FMath::Max(
					0.0f,
					EvaluateLinearFloatCurve(HandbrakeFrontLateralFrictionSpeedScaleCurve, AbsForwardSpeed, 1.0f)
				);
				const float RearSpeedScale = FMath::Max(
					0.0f,
					EvaluateLinearFloatCurve(HandbrakeRearLateralFrictionSpeedScaleCurve, AbsForwardSpeed, 1.0f)
				);

				float EntryAssist = 0.0f;
				const float EntryDuration = FMath::Max(0.0f, WheelFrameHandbrakeEntryDuration);
				if (EntryDuration > KINDA_SMALL_NUMBER)
				{
					const float EntryTimeAlpha = 1.0f - FMath::SmoothStep(0.0f, EntryDuration, WheelFrameHandbrakeActiveTime);
					const float EntrySpeedAlpha = FMath::SmoothStep(
						FMath::Max(0.0f, WheelFrameHandbrakeEntryMinSpeed),
						FMath::Max(WheelFrameHandbrakeEntryMinSpeed + 1.0f, WheelFrameHandbrakeEntryFullSpeed),
						AbsForwardSpeed);
					const float EntrySteeringAlpha = FMath::Clamp(
						(FMath::Abs(GetPhysSteeringInput()) - FMath::Clamp(WheelFrameHandbrakeEntryMinSteering, 0.0f, 1.0f)) /
						FMath::Max(KINDA_SMALL_NUMBER, 1.0f - FMath::Clamp(WheelFrameHandbrakeEntryMinSteering, 0.0f, 1.0f)),
						0.0f,
						1.0f);
					EntryAssist = EntryTimeAlpha * EntrySpeedAlpha * EntrySteeringAlpha;
				}

				const float FrontFactor = FrontCurveFactor * FrontSpeedScale;
				const float EntryRearReleaseScale = FMath::Lerp(1.0f, FMath::Max(0.0f, WheelFrameHandbrakeEntryRearReleaseScale), EntryAssist);
				const float FullSteeringRearReleaseScale = FMath::Max(
					0.0f,
					EvaluateLinearFloatCurve(HandbrakeSteeringRearLateralFrictionScaleCurve, PlanarGroundSpeed, 1.0f)
				);
				const float SteeringRearReleaseSlipAlpha = FMath::Max(
					0.0f,
					EvaluateLinearFloatCurve(HandbrakeSteeringRearLateralFrictionSlipScaleCurve, FrictionCurveInput, 1.0f)
				);
				const float FullSteeringRearReleaseWithSlipScale = FMath::Lerp(
					1.0f,
					FullSteeringRearReleaseScale,
					SteeringRearReleaseSlipAlpha
				);
				const float SteeringRearReleaseScale = FMath::Lerp(
					1.0f,
					FullSteeringRearReleaseWithSlipScale,
					FMath::Clamp(FMath::Abs(GetPhysSteeringInput()), 0.0f, 1.0f)
				);
				DebugSteeringRearReleaseScale = SteeringRearReleaseScale;
				const float RearFactor = RearCurveFactor * RearSpeedScale * EntryRearReleaseScale * SteeringRearReleaseScale;

				// In forward motion:
				//   front wheel -> FrontCurveFactor
				//   rear wheel  -> RearCurveFactor
				//
				// In reverse motion:
				//   front wheel -> RearCurveFactor
				//   rear wheel  -> FrontCurveFactor
				const float ForwardModeFactor = bIsFrontWheel ? FrontFactor : RearFactor;
				const float ReverseModeFactor = bIsFrontWheel ? RearFactor : FrontFactor;

				const float RawHandbrakeFactor = FMath::Lerp(ReverseModeFactor, ForwardModeFactor, DirectionBlend);
				const float PrimaryAxleResponse = bIsFrontWheel
					? WheelFrameHandbrakeFrontLateralResponseScale : WheelFrameHandbrakeRearLateralResponseScale;
				const float ReverseAxleResponse = bIsFrontWheel
					? WheelFrameHandbrakeReverseFrontLateralResponseScale : WheelFrameHandbrakeReverseRearLateralResponseScale;
				const float PhysicalAxleResponse = DirectionBlend == 0.0f && ReverseAxleResponse > 0.0f
					? ReverseAxleResponse : PrimaryAxleResponse;
				// Keep the identity branch's arithmetic unchanged. Allocation follows the
				// actual wheel axle, independently of forward/reverse tire-factor mapping.
				const float AllocatedHandbrakeFactor = PhysicalAxleResponse == 1.0f
					? RawHandbrakeFactor : RawHandbrakeFactor * FMath::Max(0.0f, PhysicalAxleResponse);
				const float LowSlipYawCorrectionScale = FMath::Max(
					0.0f,
					EvaluateLinearFloatCurve(HandbrakeLowSlipYawCorrectionScaleCurve, FrictionCurveInput, 1.0f)
				);
				const float HandbrakeFactor = 1.0f + (AllocatedHandbrakeFactor - 1.0f) * LowSlipYawCorrectionScale;

				FrictionScale *= FMath::Lerp(1.0f, HandbrakeFactor, HandbrakeFrictionValue);
			}

			const float LateralImpulseRelaxation = 1.0f - FMath::Exp(-delta / FMath::Max(KINDA_SMALL_NUMBER, WheelFrameLateralImpulseTimeConstant));
			const float LateralScaleOverride = CVarIAmSpeedWheelFrameLateralFrictionScale.GetValueOnAnyThread();
			const float AxleResponseScale = bFrontWheel ? WheelFrameFrontLateralResponseScale : WheelFrameRearLateralResponseScale;
			const float LateralScale = (LateralScaleOverride >= 0.0f ? LateralScaleOverride : WheelFrameLateralFrictionScale)
				* FMath::Max(0.0f, WheelFrameLateralResponseScale) * FMath::Max(0.0f, AxleResponseScale);
			const float ZeroSteerLateralScaleOverride = CVarIAmSpeedWheelFrameZeroSteerLateralFrictionScale.GetValueOnAnyThread();
			const float ZeroSteerLateralScale = FMath::Clamp(
				ZeroSteerLateralScaleOverride >= 0.0f ? ZeroSteerLateralScaleOverride : WheelFrameZeroSteerLateralFrictionScale,
				0.0f,
				1.0f
			);
			const float SteeringLateralScale = HandbrakeFrictionValue > KINDA_SMALL_NUMBER
				? 1.0f
				: FMath::Lerp(ZeroSteerLateralScale, 1.0f, AbsSteeringInput);
			const float SteeringRearLateralScaleOverride = CVarIAmSpeedWheelFrameSteeringRearLateralFrictionScale.GetValueOnAnyThread();
			const float SteeringRearLateralFullScale = FMath::Max(
				0.0f,
				bUseSteeringRearReverseScale
					? SteeringRearReverseScaleOverride
					: (SteeringRearLateralScaleOverride >= 0.0f
						? SteeringRearLateralScaleOverride
						: WheelFrameSteeringRearLateralFrictionScale)
			);
			const float SteeringRearLateralScale = HandbrakeFrictionValue > KINDA_SMALL_NUMBER || bFrontWheel
				? 1.0f
				: FMath::Lerp(1.0f, SteeringRearLateralFullScale, AbsSteeringInput);
			if (!bFrontWheel)
			{
				DebugNormalRearAppliedScale = SteeringRearLateralScale;
			}

			const float ScrubScaleOverride = CVarIAmSpeedWheelFrameLongitudinalScrubScale.GetValueOnAnyThread();
			const float ScrubScale = ScrubScaleOverride >= 0.0f ? ScrubScaleOverride : WheelFrameLongitudinalScrubScale;
			const float HandbrakeImpulseScaleOverride = CVarIAmSpeedWheelFrameHandbrakeLateralImpulseScale.GetValueOnAnyThread();
			const float HandbrakeScalarImpulseScale = HandbrakeImpulseScaleOverride >= 0.0f
				? HandbrakeImpulseScaleOverride
				: WheelFrameHandbrakeLateralImpulseScale;
			const float HandbrakeImpulseScale = HandbrakeImpulseScaleOverride >= 0.0f
				? HandbrakeScalarImpulseScale
				: EvaluateLinearFloatCurve(
					HandbrakeLateralImpulseScaleCurve,
					FrictionCurveInput,
					HandbrakeScalarImpulseScale);
			const float HandbrakeRelaxationScale = FMath::Lerp(1.0f, FMath::Max(0.0f, HandbrakeImpulseScale), HandbrakeFrictionValue);
			const float CombinedFrictionScale = FrictionScale * FrictionStateScale
				* FMath::Max(0.0f, LateralScale) * SteeringLateralScale
				* SteeringRearLateralScale
				* LateralImpulseRelaxation * HandbrakeRelaxationScale;
			const FVector WheelArm = ContactArm;
			const FMatrix InvInertia = ComputeWorldInvInertiaTensor();
			const FVector RxAxis = FVector::CrossProduct(WheelArm, LateralDir);
			const FVector EffectiveMassTerm = FVector::CrossProduct(InvInertia.TransformVector(RxAxis), WheelArm);
			const float InvEffectiveMass = FMath::Max(KINDA_SMALL_NUMBER, (1.0f / Mass) + FVector::DotProduct(EffectiveMassTerm, LateralDir));
			const int32 HBContactResponseOverride = CVarIAmSpeedHBContactResponseModel.GetValueOnAnyThread();
			const int32 HBContactResponseModel = HBContactResponseOverride < 0
				? WheelFrameHBContactResponseModel : HBContactResponseOverride;
			float ResponseInvEffectiveMass = InvEffectiveMass;
			if (HBContactResponseModel == 1 && HandbrakeFrictionValue > KINDA_SMALL_NUMBER)
			{
				// Velocity is measured at contact; the existing force may use a different arm.
				const FVector ApplicationArm = ForceApplicationPoint - PhysCOM;
				const FVector ApplicationRxAxis = FVector::CrossProduct(ApplicationArm, LateralDir);
				const FVector MixedMassTerm = FVector::CrossProduct(InvInertia.TransformVector(ApplicationRxAxis), WheelArm);
				const float MixedInvEffectiveMass = (1.0f / Mass) + FVector::DotProduct(MixedMassTerm, LateralDir);
				if (FMath::IsFinite(MixedInvEffectiveMass) && MixedInvEffectiveMass > KINDA_SMALL_NUMBER)
				{
					ResponseInvEffectiveMass = MixedInvEffectiveMass;
				}
			}
			const float UnclampedLateralImpulse = (AbsLateralSpeed / ResponseInvEffectiveMass) * CombinedFrictionScale;
			const float MaxLateralImpulse = MaxLateralAccelPerWheel * Mass * delta;
			const float LateralImpulse = bClampLateralImpulse && MaxLateralImpulse > 0.0f
				? FMath::Min(UnclampedLateralImpulse, MaxLateralImpulse)
				: UnclampedLateralImpulse;
			const bool bLateralImpulseClamped = bClampLateralImpulse && MaxLateralImpulse > 0.0f && UnclampedLateralImpulse > MaxLateralImpulse;
			if (bDebugWheelFrictionDetailed && NumFrame() % DetailedDebugIntervalFrames == 0)
			{
				const float ContactArmForward = FVector::DotProduct(ContactArm, LongitudinalDir);
				const float ContactArmLateral = FVector::DotProduct(ContactArm, LateralDir);
				const float ProjectedArmForward = FVector::DotProduct(ProjectedContactArm, LongitudinalDir);
				const float ProjectedArmLateral = FVector::DotProduct(ProjectedContactArm, LateralDir);
				UE_LOG(SpeedPhysicsLog, Log,
					TEXT("[%s(%s)][WheelFrameBilateral] COMLocal=%s COMWorld=%s Frame=%d Wheel=%d ContactArm(Long=%.2f,Lat=%.2f) ProjectedArm(Long=%.2f,Lat=%.2f) Denom=%.8f EffectiveMass=%.2f RawImpulse=%.2f AppliedImpulse=%.2f"),
					*GetOwner()->GetName(), *GetRole(), *CenterOfMass.ToString(), *PhysCOM.ToString(), NumFrame(), WheelIndex,
					ContactArmForward, ContactArmLateral, ProjectedArmForward, ProjectedArmLateral,
					InvEffectiveMass, 1.0f / InvEffectiveMass, UnclampedLateralImpulse, LateralImpulse);
			}
			const float UnclampedAccelToApply = UnclampedLateralImpulse / (Mass * delta);
			const float AccelToApply = LateralImpulse / (Mass * delta);
			const FVector RawLateralForce = -FMath::Sign(LateralSpeed) * LateralDir * (LateralImpulse / delta);
			const float ForwardLossScaleOverride = CVarIAmSpeedWheelFrameLateralForwardLossScale.GetValueOnAnyThread();
			const float ForwardLossScaleMultiplier = FMath::Max(0.0f, ForwardLossScaleOverride >= 0.0f ? ForwardLossScaleOverride : WheelFrameLateralForwardLossScale);
			const float ForwardLossCurveScale = FMath::Max(0.0f, EvaluateLinearFloatCurve(LateralForwardLossScaleCurve, AbsForwardSpeed, 1.0f));
			const float ForwardLossSlipScale = FMath::Max(0.0f, EvaluateLinearFloatCurve(LateralForwardLossSlipScaleCurve, FrictionCurveInput, 1.0f));
			const float SteeringForwardLossSpeedScale = HandbrakeFrictionValue > KINDA_SMALL_NUMBER
				? 1.0f
				: FMath::Max(0.0f, EvaluateLinearFloatCurve(SteeringForwardLossSpeedScaleCurve, AbsForwardSpeed, 1.0f));
			// RocketSim applies the lateral wheel impulse directly along the steered axle.
			// Its natural forward component is enough during a handbrake; scaling it again
			// adds artificial longitudinal drag and changes the yaw moment balance.
			const float ForwardLossScale = HandbrakeFrictionValue > KINDA_SMALL_NUMBER
				? 1.0f
				: ForwardLossCurveScale * ForwardLossSlipScale * SteeringForwardLossSpeedScale * ForwardLossScaleMultiplier;
			FVector LateralForce = RawLateralForce;
			const FVector ForwardComponent = FVector::DotProduct(RawLateralForce, ForwardDir) * ForwardDir;
			const bool bForwardComponentOpposesTravel =
				ForwardSpeed * FVector::DotProduct(ForwardComponent, ForwardDir) < -KINDA_SMALL_NUMBER;
			/*if (HandbrakeFrictionValue > KINDA_SMALL_NUMBER)
			{
				FVector CarRightDir = GetPhysRightVector() - FVector::DotProduct(GetPhysRightVector(), SurfaceNormal) * SurfaceNormal;
				if (CarRightDir.Normalize())
				{
					const float CarSideSpeed = FVector::DotProduct(WheelVelocity, CarRightDir);
					LateralForce = -FMath::Sign(CarSideSpeed) * CarRightDir * RawLateralForce.Size();
				}
				else
				{
					LateralForce = FVector::ZeroVector;
				}
			}
			else */
			// Forward-loss tuning represents additional drag from a turn. Apply it only
			// when the wheel-frame force already opposes signed longitudinal travel.
			// Otherwise it would artificially accelerate the car while reversing.
			if (bForwardComponentOpposesTravel && !FMath::IsNearlyEqual(ForwardLossScale, 1.0f))
			{
				LateralForce = (RawLateralForce - ForwardComponent) + ForwardComponent * ForwardLossScale;
			}
			const float EffectiveScrubScale = HandbrakeFrictionValue > KINDA_SMALL_NUMBER ? 0.0f : ScrubScale;
			const float ScrubAccel = AccelToApply * FMath::Clamp(AbsSteeringInput, 0.0f, 1.0f) * FMath::Max(0.0f, EffectiveScrubScale);
			const FVector ScrubForce = AbsLongitudinalSpeed > KINDA_SMALL_NUMBER
				? -FMath::Sign(CurveLongitudinalSpeed) * LongitudinalDir * ScrubAccel * (Mass / 3.0f)
				: FVector::ZeroVector;
			const FVector Force = LateralForce + ScrubForce;
			const float WheelYawTorque = FVector::DotProduct(FVector::CrossProduct(ProjectedContactArm, Force), SurfaceNormal);
			if (bDebugWheelFrictionDetailed && NumFrame() % DetailedDebugIntervalFrames == 0)
			{
				const float ArmForward = FVector::DotProduct(ContactArm, LongitudinalDir);
				const float ArmRight = FVector::DotProduct(ContactArm, LateralDir);
				const float ArmUp = FVector::DotProduct(ContactArm, ChassisUp);
				const float ForceForward = FVector::DotProduct(Force, LongitudinalDir);
				const float ForceRight = FVector::DotProduct(Force, LateralDir);
				UE_LOG(SpeedPhysicsLog, Log,
					TEXT("[%s(%s)][WheelFrameWheel] Frame=%d Wheel=%d Front=%d Handbrake=%.3f Clamp=%d Clamped=%d Arm(Long=%.2f,Lat=%.2f,U=%.2f) HardPoint=%s ContactPoint=%s CurveV(Lat=%.2f,Long=%.2f) ContactLat=%.2f FrictionInput=%.3f FrictionScale=%.3f CombinedScale=%.4f ForwardLoss(Speed=%.3f,Slip=%.3f,Steering=%.3f) UnclampedAccel=%.1f AppliedAccel=%.1f Force(Long=%.1f,Lat=%.1f) YawTorque=%.1f"),
					*GetOwner()->GetName(), *GetRole(), NumFrame(), WheelIndex, bFrontWheel ? 1 : 0, HandbrakeFrictionValue,
					bClampLateralImpulse ? 1 : 0, bLateralImpulseClamped ? 1 : 0,
					ArmForward, ArmRight, ArmUp, *HardPoint.ToString(), *ContactPoint.ToString(), CurveLateralSpeed, CurveLongitudinalSpeed, LateralSpeed,
					FrictionCurveInput, FrictionScale, CombinedFrictionScale, ForwardLossCurveScale, ForwardLossSlipScale, SteeringForwardLossSpeedScale, UnclampedAccelToApply, AccelToApply,
					ForceForward, ForceRight, WheelYawTorque);
			}
			const FVector AccelBefore = GetPhysAcceleration();
			AddPhysForceAtPoint(Force, ForceApplicationPoint);
			if (bDebugWheelFriction)
			{
				DebugFrictionInputSum += FrictionCurveInput;
				DebugFrictionScaleSum += FrictionScale;
				DebugLatAccelSum += AccelToApply;
				DebugScrubAccelSum += ScrubAccel;
				DebugTotalForce += Force;
				DebugAppliedAccel += GetPhysAcceleration() - AccelBefore;
				DebugApplicationPointSum += ForceApplicationPoint;
				++DebugApplicationPointCount;

				DebugYawTorque += WheelYawTorque;
				if (bFrontWheel)
				{
					DebugFrontYawTorque += WheelYawTorque;
				}
				else
				{
					DebugRearYawTorque += WheelYawTorque;
				}
			}
		}

	}

	const float AligningMaxRateOverride =
		CVarIAmSpeedWheelFrameUnsteeredAligningYawMaxRate.GetValueOnAnyThread();
	const float AligningMaxRate = FMath::Max(0.0f, AligningMaxRateOverride >= 0.0f
		? AligningMaxRateOverride : WheelFrameUnsteeredAligningYawMaxRate);
	if (AligningMaxRate > KINDA_SMALL_NUMBER && NumWheelsOnGround() == 4
		&& AbsSteeringInput <= KINDA_SMALL_NUMBER
		&& HandbrakeFrictionValue <= KINDA_SMALL_NUMBER)
	{
		const FVector SurfaceNormal = GetNormalFromWheels().GetSafeNormal();
		FVector SurfaceRight = FVector::CrossProduct(
			SurfaceNormal, GetPhysForwardVector()).GetSafeNormal();
		if (!SurfaceNormal.IsNearlyZero() && !SurfaceRight.IsNearlyZero())
		{
			const float SideSpeed = FVector::DotProduct(
				GetPhysCOMVelocity(), SurfaceRight);
			const float FullSlipOverride =
				CVarIAmSpeedWheelFrameUnsteeredAligningYawFullSlipSpeed.GetValueOnAnyThread();
			const float FullSlipSpeed = FMath::Max(1.0f, FullSlipOverride >= 0.0f
				? FullSlipOverride : WheelFrameUnsteeredAligningYawFullSlipSpeed);
			const float MinSlipOverride =
				CVarIAmSpeedWheelFrameUnsteeredAligningYawMinSlipSpeed.GetValueOnAnyThread();
			const float MinSlipSpeed = FMath::Clamp(MinSlipOverride >= 0.0f
				? MinSlipOverride : WheelFrameUnsteeredAligningYawMinSlipSpeed,
				0.0f, FullSlipSpeed - KINDA_SMALL_NUMBER);
			const float SlipAuthority = FMath::Clamp(
				(FMath::Abs(SideSpeed) - MinSlipSpeed)
					/ FMath::Max(1.0f, FullSlipSpeed - MinSlipSpeed),
				0.0f, 1.0f);
			const float TargetYawRate = -FMath::Sign(SideSpeed) * AligningMaxRate
				* SlipAuthority;
			const float TimeConstantOverride =
				CVarIAmSpeedWheelFrameUnsteeredAligningYawTimeConstant.GetValueOnAnyThread();
			const float TimeConstant = FMath::Max(delta, TimeConstantOverride >= 0.0f
				? TimeConstantOverride : WheelFrameUnsteeredAligningYawTimeConstant);
			const float CurrentYawRate = FVector::DotProduct(
				GetPhysAngularVelocity(), SurfaceNormal);
			// Default mode scales the whole correction by slip authority.
			// The diagnostic candidate preserves residual damping while the
			// target remains slip-scaled; full authority agrees in both modes.
			const float AligningYawAcceleration =
				IAmSpeedSteering::ComputeUnsteeredAligningYawAcceleration(
					TargetYawRate, CurrentYawRate, TimeConstant, SlipAuthority,
					CVarIAmSpeedWheelFrameUnsteeredAligningYawResidualDamping.GetValueOnAnyThread() == 1);
			AddPhysAngularAcceleration(SurfaceNormal * AligningYawAcceleration);
		}
	}
	if (bDebugWheelFriction && DebugGroundedWheels > 0)
	{
		const bool bHasDriveInput =
			FMath::Abs(GetPhysThrottleInput()) > 0.3f ||
			FMath::Abs(GetPhysBrakeInput()) > 0.3f;
		const bool bTurnTimingActive = bHasDriveInput && FMath::Abs(GetPhysSteeringInput()) > 0.3f;
		if (bTurnTimingActive && TurnStartFrame == INDEX_NONE)
		{
			TurnStartFrame = NumFrame();
			LastTurnSummaryFrame = INDEX_NONE;
		}
		else if (!bTurnTimingActive)
		{
			TurnStartFrame = INDEX_NONE;
			LastTurnSummaryFrame = INDEX_NONE;
		}
		const FVector UpVector = GetNormalFromWheels();
		const float YawRate = FVector::DotProduct(GetPhysAngularVelocity(), UpVector);
		const float AllowedYawRate = FVector::DotProduct(WheeledPhysicsState.AllowedAngularVelocity, UpVector);
		const float Radius = FMath::Abs(YawRate) > KINDA_SMALL_NUMBER ? AbsForwardSpeed / FMath::Abs(YawRate) : 0.0f;
		FVector ForwardDir = GetPhysForwardVector() - FVector::DotProduct(GetPhysForwardVector(), UpVector) * UpVector;
		ForwardDir.Normalize();
		const FVector RightDir = FVector::CrossProduct(UpVector, ForwardDir).GetSafeNormal();
		const float ForwardAccel = FVector::DotProduct(DebugTotalForce, ForwardDir) / Mass;
		const float SideAccel = FVector::DotProduct(DebugTotalForce, RightDir) / Mass;
		const float AppliedForwardAccel = FVector::DotProduct(DebugAppliedAccel, ForwardDir);
		const float AppliedSideAccel = FVector::DotProduct(DebugAppliedAccel, RightDir);
		const float SideSpeed = FVector::DotProduct(GetPhysCOMVelocity(), RightDir);
		const FVector DebugAverageApplicationPoint = DebugApplicationPointCount > 0 ? DebugApplicationPointSum / static_cast<float>(DebugApplicationPointCount) : FVector::ZeroVector;
		const FVector COMVelocity = GetPhysCOMVelocity();
		const float GroundSpeed = (COMVelocity - FVector::DotProduct(COMVelocity, UpVector) * UpVector).Size();
		const float DebugAvgFrontAbsLatSpeed = DebugFrontWheelCount > 0 ? DebugFrontAbsLatSpeedSum / DebugFrontWheelCount : 0.0f;
		const float DebugAvgRearAbsLatSpeed = DebugRearWheelCount > 0 ? DebugRearAbsLatSpeedSum / DebugRearWheelCount : 0.0f;
		const float BasisForwardRate = FVector::DotProduct(GetPhysCOMVelocity(), FVector::CrossProduct(GetPhysAngularVelocity(), ForwardDir));
		const float TotalForwardRateNow = FVector::DotProduct(GetPhysAcceleration(), ForwardDir) + BasisForwardRate;
		const float TurnTime = (NumFrame() - TurnStartFrame) / 300.f;
		const float SmishTargetSpeed = GetSmishTurnTargetSpeed(TurnTime, GetPhysForwardSpeed());
		const uint32 SummaryIntervalFrames = static_cast<uint32>(FMath::Max(1, CVarIAmSpeedWheelFrameTurnSummaryIntervalFrames.GetValueOnAnyThread()));
		if (TurnStartFrame != INDEX_NONE && (LastTurnSummaryFrame == INDEX_NONE || NumFrame() - LastTurnSummaryFrame >= SummaryIntervalFrames))
		{
			LastTurnSummaryFrame = NumFrame();
			const float SpeedError = GetPhysForwardSpeed() - SmishTargetSpeed;
			const float RadiusRatio = TargetRadius > KINDA_SMALL_NUMBER ? Radius / TargetRadius : 0.0f;
			const float SlipAngleDeg = FMath::RadiansToDegrees(FMath::Atan2(SideSpeed, ForwardSpeed));
			const float DebugAverageFrictionInput = DebugFrictionInputSum / DebugGroundedWheels;
			const float DebugForwardLossSlipScale = FMath::Max(0.0f, EvaluateLinearFloatCurve(LateralForwardLossSlipScaleCurve, DebugAverageFrictionInput, 1.0f));
			const float DebugSteeringForwardLossSpeedScale = HandbrakeFrictionValue > KINDA_SMALL_NUMBER ? 1.0f : FMath::Max(0.0f, EvaluateLinearFloatCurve(SteeringForwardLossSpeedScaleCurve, AbsForwardSpeed, 1.0f));
			UE_LOG(SpeedPhysicsLog, Warning,
				TEXT("[%s(%s)][WheelTurnSummary] Frame=%d TurnTime=%.3f Speed=%.1f SmishTargetSpeed=%.1f SpeedError=%.1f Radius=%.1f TargetRadius=%.1f RadiusRatio=%.3f YawRate=%.3f Steering=%.2f SteerAngle=%.4f Handbrake=%.3f RearRelease=%.3f WheelFrame=%d LegacySteering=%d AllowedYaw=%.3f SideSpeed=%.1f SlipAngleDeg=%.2fdeg ForwardLossCurveScale=%.3f ForwardLossSlipScale=%.3f SteeringForwardLossSpeedScale=%.3f ForwardLossMultiplier=%.3f EffectiveForwardLossScale=%.3f AvgLatAccel=%.1f AvgScrubAccel=%.1f FrictionForwardAccel=%.1f FrictionSideAccel=%.1f BasisForwardRate=%.1f TotalForwardRateNow=%.1f"),
				*GetOwner()->GetName(), *GetRole(), NumFrame(), TurnTime, GetPhysForwardSpeed(), SmishTargetSpeed, SpeedError, Radius, TargetRadius, RadiusRatio,
				YawRate, GetPhysSteeringInput(), SteerAngle, HandbrakeFrictionValue, DebugSteeringRearReleaseScale, bUseWheelFrameLateralFriction ? 1 : 0, bUseLegacySteeringVelocityState ? 1 : 0, AllowedYawRate, SideSpeed, SlipAngleDeg, FMath::Max(0.0f, EvaluateLinearFloatCurve(LateralForwardLossScaleCurve, AbsForwardSpeed, 1.0f)), DebugForwardLossSlipScale, DebugSteeringForwardLossSpeedScale, FMath::Max(0.0f, CVarIAmSpeedWheelFrameLateralForwardLossScale.GetValueOnAnyThread() >= 0.0f ? CVarIAmSpeedWheelFrameLateralForwardLossScale.GetValueOnAnyThread() : WheelFrameLateralForwardLossScale), FMath::Max(0.0f, EvaluateLinearFloatCurve(LateralForwardLossScaleCurve, AbsForwardSpeed, 1.0f)) * DebugForwardLossSlipScale * DebugSteeringForwardLossSpeedScale * FMath::Max(0.0f, CVarIAmSpeedWheelFrameLateralForwardLossScale.GetValueOnAnyThread() >= 0.0f ? CVarIAmSpeedWheelFrameLateralForwardLossScale.GetValueOnAnyThread() : WheelFrameLateralForwardLossScale), DebugLatAccelSum / DebugGroundedWheels, DebugScrubAccelSum / DebugGroundedWheels,
				ForwardAccel, SideAccel, BasisForwardRate, TotalForwardRateNow);
		}
		const uint32 DebugIntervalFrames = static_cast<uint32>(FMath::Max(1, CVarIAmSpeedWheelFrameDebugIntervalFrames.GetValueOnAnyThread()));
		if (NumFrame() % DebugIntervalFrames == 0)
			UE_LOG(SpeedPhysicsLog, Log,
			TEXT("[%s(%s)][WheelFrameFriction] Frame=%d Speed=%.1f GroundSpeed=%.1f SideSpeed=%.1f Steering=%.2f SteerAngle=%.4f Handbrake=%.3f RearRelease=%.3f TargetRadius=%.1f Wheelbase=%.1f Grounded=%d AvgAbsLat=%.2f MaxAbsLat=%.2f AvgAbsLong=%.2f AvgFrictionInput=%.3f AvgFrictionScale=%.3f AvgLatAccel=%.1f AvgScrubAccel=%.1f FrontAbsLat=%.1f RearAbsLat=%.1f FrontYawTorque=%.1f RearYawTorque=%.1f ForwardAccel=%.1f SideAccel=%.1f AppliedForwardAccel=%.1f AppliedSideAccel=%.1f"
				"BasisForwardRate=%.1f TotalForwardRateNow=%.1f TotalForce=%s AvgApplicationPoint=%s YawTorque=%.1f YawRate=%.3f Radius=%.1f TurnTime=%.3f SmishTargetSpeed=%.1f SignedForwardSpeed=%.6f NormalRearScale=%.6f NormalRearReverseActive=%d"),
			*GetOwner()->GetName(), *GetRole(), NumFrame(), GetPhysForwardSpeed(), GroundSpeed, SideSpeed, GetPhysSteeringInput(), SteerAngle, HandbrakeFrictionValue, DebugSteeringRearReleaseScale, TargetRadius, Wheelbase, DebugGroundedWheels,
			DebugAbsLatSpeedSum / DebugGroundedWheels, DebugMaxAbsLatSpeed, DebugAbsLongSpeedSum / DebugGroundedWheels,
			DebugFrictionInputSum / DebugGroundedWheels, DebugFrictionScaleSum / DebugGroundedWheels, DebugLatAccelSum / DebugGroundedWheels, DebugScrubAccelSum / DebugGroundedWheels, DebugAvgFrontAbsLatSpeed, DebugAvgRearAbsLatSpeed, DebugFrontYawTorque, DebugRearYawTorque,
			ForwardAccel, SideAccel, AppliedForwardAccel, AppliedSideAccel, BasisForwardRate, TotalForwardRateNow, *DebugTotalForce.ToString(), *DebugAverageApplicationPoint.ToString(), DebugYawTorque, YawRate, Radius, TurnTime, SmishTargetSpeed, ForwardSpeed, DebugNormalRearAppliedScale, bUseSteeringRearReverseScale ? 1 : 0);
	}
}

void USpeedWheeledComponent::HandleGroundFriction(const float& delta)
{
    if (RocketSimGroundHandlingVersion == 1)
    {
        // The reference updates the analog handbrake even without wheel contact.
        UpdateWheelFrameHandbrakeValue(delta);
        ApplyRocketSimGroundLateralFriction(delta);
        return;
    }
	unsigned char NbWheelsOnGround = NumWheelsOnGround();
	if (NbWheelsOnGround == 0)
	{
		return;
	}

	FVector UpVector = GetNormalFromWheels(); // surface normal
	const FVector COMVelocity = GetPhysCOMVelocity();
	FVector GroundVelocity = COMVelocity - (COMVelocity.Dot(UpVector)) * UpVector;
	float GroundSpeed = GroundVelocity.Size();

	// compute right vector
	FVector PhysRightVector = GetPhysRightVector();
	FVector RightVector = PhysRightVector - (PhysRightVector.Dot(UpVector)) * UpVector;
	RightVector.Normalize();

	// compute forward vector
	FVector PhysForwardVector = GetPhysForwardVector();
	FVector ForwardVector = PhysForwardVector - (PhysForwardVector.Dot(UpVector)) * UpVector;
	ForwardVector.Normalize();

	float ForwardSpeed = COMVelocity.Dot(ForwardVector);
	float SideSpeed = COMVelocity.Dot(RightVector);
	auto LocalForwardFriction = (GetLocalForwardFriction() * NumWheelsOnGround()) / 4;
	/*if (CanMove() && CVarIAmSpeedDebugKinematics.GetValueOnAnyThread() != 0 && NumFrame() % 30 == 0)
	{
		UE_LOG(SpeedPhysicsLog, Log, TEXT("[%s(%s)][Start HandleGroundFriction] For NbFramesSinceCanMove = %d, LocalForwardFriction=%f, SideFriction=%f"),
			*GetOwner()->GetName(), *GetRole(), NbFramesSinceCanMove(), LocalForwardFriction, GetLocalSideFriction());
	}*/

	const bool bNoDriveInput = !HasDriveInputForGroundFriction();
	const bool bNoSteeringInput = FMath::Abs(GetPhysSteeringInput()) < ThrottleDeadzone;
	const bool bWheelFrameHandbrakeActive = bUseWheelFrameLateralFriction &&
		(IsHandbrakingForWheelFriction() || WheelFrameHandbrakeValue > KINDA_SMALL_NUMBER);

	//linearDamping = 600;
	if (GroundSpeed != 0.0)
	{

// Dampen forward velocity
		if (!bWheelFrameHandbrakeActive && !bUseDriveModelLongitudinalFriction && ForwardSpeed != 0.0f)
		{
			if (FMath::Abs(ForwardSpeed) < LocalForwardFriction * delta)
			{
				// AddPhysAcceleration(-(ForwardSpeed / delta) * ForwardVector); // may not work now with quantization of velocity, so we directly set velocity to 0
				AddPhysVelocity(-ForwardSpeed * ForwardVector); // remove forward velocity
			}
			else
			{
				FVector ForwardVelocityVector = FMath::Sign(ForwardSpeed) * ForwardVector;
				AddPhysAcceleration(-LocalForwardFriction * ForwardVelocityVector);
				// GEngine->AddOnScreenDebugMessage(-1, 0.0f, FColor::Red, FString::Printf(TEXT("[%s] LocalForwardFriction: %f"), *SkycarOwner->GetRole(),
				//	LocalForwardFriction));
			}
		}
		if (!bWheelFrameHandbrakeActive && bUseDriveModelLongitudinalFriction && bNoDriveInput)
		{
			if (TryApplyWheelFramePassiveLongitudinalFriction(delta, LocalForwardFriction))
			{
				// The wheel-frame implementation owns passive longitudinal friction this tick.
			}
			else if (ForwardSpeed != 0.0f && FMath::Abs(ForwardSpeed) < LocalForwardFriction * delta)
			{
				AddPhysVelocity(-ForwardSpeed * ForwardVector);
			}
			else if (ForwardSpeed != 0.0f)
			{
				AddPhysAcceleration(-LocalForwardFriction * FMath::Sign(ForwardSpeed) * ForwardVector);
			}
		}

		// Dampen side velocity
		if (!bUseWheelFrameLateralFriction && SideSpeed != 0.0f)
		{
			float allowedSideSpeed = WheeledPhysicsState.AllowedSideVelocity.Dot(RightVector);
			float overSpeed = FMath::Sign(SideSpeed) * (SideSpeed - allowedSideSpeed);
			if (overSpeed <= 0.0f)
			{
				// no need to dampen side speed
				return;
			}

			float LocalSideDamping = (GetLocalSideFriction()) * (static_cast<float>(NbWheelsOnGround) / 4.0f);
			if (overSpeed < LocalSideDamping * delta)
			{
				// addForce(-FMath::Sign(SideSpeed) * overSpeed * RightVector / delta, delta); // may not work now with quantization of velocity, so we directly set velocity to allowed side speed
				AddPhysVelocity(- FMath::Sign(SideSpeed) * overSpeed * RightVector); // remove side velocity
			}
			else
			{
				FVector SideVelocityVector = FMath::Sign(SideSpeed) * RightVector;
				AddPhysAcceleration(-LocalSideDamping * SideVelocityVector);
				// GEngine->AddOnScreenDebugMessage(-1, 0.0f, FColor::Red, FString::Printf(TEXT("[%s] LocalSideDamping: %f"), *SkycarOwner->GetRole(),
				//	LocalSideDamping));
			}
		}
	}

	if (bUseWheelFrameLateralFriction)
	{
		if (!bWheelFrameHandbrakeActive && (bNoDriveInput || bNoSteeringInput) &&
			FMath::Abs(SideSpeed) <= LateralFrictionSlipThreshold)
		{
			// Wheel-frame friction owns lateral deceleration. Only remove quantization-scale residue here.
			AddPhysVelocity(-SideSpeed * RightVector);
		}

		// Wheel point velocity may be non-zero even while the chassis COM is stationary (e.g. a beyblade landing).
		ApplyWheelFrameLateralFriction(delta);
		/*if (CanMove() && CVarIAmSpeedDebugKinematics.GetValueOnAnyThread() != 0 && NumFrame() % 30 == 0)
		{
			UE_LOG(SpeedPhysicsLog, Log, TEXT("[%s(%s)][End HandleGroundFriction] SinceCanMove=%d Wheels=%d COMKinematic=(%s)"),
				*GetOwner()->GetName(), *GetRole(), NbFramesSinceCanMove(), NbWheelsOnGround, *GetKinematicState().ToString());
		}*/
	}
}

static TAutoConsoleVariable<int32> CVarIAmSpeedWheelSphereLetThrough(
	TEXT("p.IAmSpeed.WheelSphere.LetThrough"), -1,
	TEXT("What a wheel is for a sphere. 0: a solid body the sphere bounces on. 1: a suspension probe that the sphere sinks into until it meets the solid body behind. Negative: each car's own value."));
static TAutoConsoleVariable<float> CVarIAmSpeedWheelSphereRestAcceleration(
	TEXT("p.IAmSpeed.WheelSphere.RestAcceleration"), -1.0f,
	TEXT("With p.IAmSpeed.WheelSphere.LetThrough, the acceleration in cm/s2 that each wheel gives the sphere it rests on, along the contact normal. Negative: each car's own value."));

static TAutoConsoleVariable<int32> CVarIAmSpeedWheelSpherePushBeforeImpact(
	TEXT("p.IAmSpeed.WheelSphere.PushBeforeImpact"), 0,
	TEXT("With p.IAmSpeed.WheelSphere.LetThrough, when the body meets the sphere its wheels sink into. 0: the body answers alone, and the wheels push from the next step. Otherwise the wheels brake the car over one step for that contact, then the car gives this push back, so they never push it twice. 1 or 3: that only, with whole pushes at every step. 2: the pushes of each wheel before the contact, this one included, last the time it has been in the sphere plus half a step, so the hit no longer depends on when it comes inside the step. 4: as 2, for every push: each one covers the step centred on its instant, for the part of it that the wheel spends in the sphere under its own push. The wheel leaves the sphere as fast as it came, after one whole push at least, whenever it arrives and leaves inside a step; one that comes and goes between two steps gives all of it before. When the body sends the sphere back first, the wheels take back what they gave for time it does not spend in them, and give what they owe until the end of the step."));

static TAutoConsoleVariable<int32> CVarIAmSpeedWheelSpherePushFromStepStart(
	TEXT("p.IAmSpeed.WheelSphere.PushFromStepStart"), 0,
	TEXT("With p.IAmSpeed.WheelSphere.LetThrough, how far the push of the wheels on the sphere they sink into moves the car within a step. 0: as every other force, by its mean over the step. 1: as if the step started with it, and a car that touches nothing else also turns at the angular velocity of the end of the step, as in free flight. Its velocities, and those that a contact reads, stay the same. Nothing to do when p.IAmSpeed.Body.AdvanceAtEndOfStepVelocity is on. Must match on every simulating peer."),
	ECVF_Default);

bool USpeedWheeledComponent::PushesOffSpheresFromStepStart()
{
	return CVarIAmSpeedWheelSpherePushFromStepStart.GetValueOnAnyThread() != 0;
}

void USpeedWheeledComponent::PushOffSphereBeforeImpact(const USphereSubBody& Sphere, const FVector& Point, const FVector& Normal, float Delta, float TimePassed, FWheelPushAhead& OutAhead)
{
	const int32 Form = CVarIAmSpeedWheelSpherePushBeforeImpact.GetValueOnAnyThread();
	if (Form == 0 || Delta <= 0.0f || !WheelsLetSpheresThrough()) return;
	const bool bAroundStep = Form == 4;
	const ISpeedComponent* Owner = Sphere.GetParentComponent();
	if (!Owner || Owner == this) return;
	FVector Away = Normal.GetSafeNormal();
	if (FVector::DotProduct(Away, Owner->GetPhysCOM() - Point) < 0.0) Away = -Away;
	const double Closing = FVector::DotProduct(GetPhysVelocityAtPoint(Point) - Owner->GetPhysVelocityAtPoint(Point), Away);
	// A sphere that rests on the body meets it at every step, and the wheels already push the car once per step: nothing is added
	// at rest, and all of it from 100 cm/s.
	const double Share = FMath::Clamp(Closing / 100.0, 0.0, 1.0);
	if (Share <= 0.0) return;
	OutAhead.Away = Away;
	OutAhead.Point = Point;
	OutAhead.Recount = bAroundStep ? FMath::Clamp((Closing - 100.0) / 300.0, 0.0, 1.0) : 0.0;
	if (OutAhead.Recount > 0.0)
	{
		for (const auto& Wheel : WheelSubBodies)
		{
			if (Wheel) Wheel->ObserveSphereBeforeImpact(Sphere, Delta);
		}
	}

	// All the wheels read the same speed, then push together.
	TArray<FVector, TInlineAllocator<4>> Forces, Points;
	TArray<double, TInlineAllocator<4>> Seconds;
	for (const auto& Wheel : WheelSubBodies)
	{
		FVector Force, At;
		double Steps = 1.0;
		if (!Wheel || !Wheel->TryComputePushOffSphere(Sphere, Delta, Force, At, TimePassed, (Form == 2 || bAroundStep) ? &Steps : nullptr,
			bAroundStep)) continue;
		Seconds.Add(Steps * Delta);
		Forces.Add(Force);
		Points.Add(At);
	}
	const FVector VelocityBefore = GetPhysCOMVelocity(), AngularVelocityBefore = GetPhysAngularVelocity();
	for (int32 Index = 0; Index < Forces.Num(); ++Index)
	{
		AddPhysImpulseAtPoint(Forces[Index] * (Share * Seconds[Index]), Points[Index]);
	}
	if (Forces.Num() == 0) return;
	UpdateSubBodiesKinematics();
	OutAhead = { GetPhysCOMVelocity() - VelocityBefore, GetPhysAngularVelocity() - AngularVelocityBefore, Away, Point, OutAhead.Recount };
	PushAheadVelocity = OutAhead.Velocity;
}

double USpeedWheeledComponent::GiveBackPushAhead(const FWheelPushAhead& Ahead, const ISpeedComponent& Met)
{
	PushAheadVelocity = FVector::ZeroVector;
	if (Ahead.Velocity.IsZero() && Ahead.AngularVelocity.IsZero()) return 1.0;
	const double Leaving = FVector::DotProduct(Met.GetPhysVelocityAtPoint(Ahead.Point) - GetPhysVelocityAtPoint(Ahead.Point), Ahead.Away);
	const double Closing = -FVector::DotProduct(Ahead.Velocity + FVector::CrossProduct(Ahead.AngularVelocity, Ahead.Point - GetPhysCOM()), Ahead.Away);
	const double Part = Closing <= 0.0 ? 1.0 : FMath::Clamp(Leaving / Closing, 0.0, 1.0);
	SetPhysCOMVelocity(GetPhysCOMVelocity() - Part * Ahead.Velocity);
	SetPhysAngularVelocity(GetPhysAngularVelocity() - Part * Ahead.AngularVelocity);
	UpdateSubBodiesKinematics();
	return Part;
}

void USpeedWheeledComponent::RecountPushesAfterImpact(const FWheelPushAhead& Ahead, const USphereSubBody& Sphere, float Delta, float TimePassed)
{
	const ISpeedComponent* Met = Sphere.GetParentComponent();
	if (Ahead.Recount <= 0.0 || !Met) return;
	// All the wheels read the same speed, then change it together.
	TArray<TPair<USWheelSubBody*, USWheelSubBody::FPushRecount>, TInlineAllocator<4>> Recounts;
	FWheelPushAhead Taken;
	Taken.Away = Ahead.Away;
	Taken.Point = Ahead.Point;
	for (USWheelSubBody* Wheel : WheelSubBodies)
	{
		USWheelSubBody::FPushRecount Recount;
		if (!Wheel || !Wheel->ReadPushRecount(Sphere, Delta, TimePassed, Recount)) continue;
		Taken.Velocity += Ahead.Recount * Recount.Velocity;
		Taken.AngularVelocity += Ahead.Recount * Recount.Spin;
		Recounts.Emplace(Wheel, Recount);
	}
	if (Recounts.IsEmpty()) return;
	for (const auto& Recount : Recounts)
	{
		if (!Recount.Value.Impulse.IsZero()) AddPhysImpulseAtPoint(Ahead.Recount * Recount.Value.Impulse, Recount.Value.Point);
	}
	const double Part = Ahead.Recount * GiveBackPushAhead(Taken, *Met);
	for (const auto& Recount : Recounts) Recount.Key->BookPushRecount(Recount.Value, Part * Recount.Value.Taken);
	UpdateSubBodiesKinematics();
}

bool USpeedWheeledComponent::WheelsLetSpheresThrough() const
{
	const int32 Forced = CVarIAmSpeedWheelSphereLetThrough.GetValueOnAnyThread();
	return Forced < 0 ? bWheelsLetSpheresThrough : Forced != 0;
}

float USpeedWheeledComponent::GetWheelSphereRestAcceleration() const
{
	const float Forced = CVarIAmSpeedWheelSphereRestAcceleration.GetValueOnAnyThread();
	return Forced < 0.0f ? WheelSphereRestAcceleration : Forced;
}

void USpeedWheeledComponent::HandleSuspension(const float& delta)
{
	PushOffSpheres.Reset();
	if (delta <= KINDA_SMALL_NUMBER)
	{
		// A step played again may have the number of an earlier one: nothing of that one must stay.
		for (auto& Wheel : WheelSubBodies) Wheel->ForgetPushOnSphere();
		return;
	}
	IAMSPEED_OWN_SCOPE(*this, Suspension);
	BeforeSuspensionUpdate(delta);
	const int32 PushForm = CVarIAmSpeedWheelSpherePushBeforeImpact.GetValueOnAnyThread();
	const bool bAroundStep = PushForm == 4, bPushesByTime = PushForm == 2 || bAroundStep;

	// 1) Update suspension for each wheel
	for (auto& Wheel : WheelSubBodies)
	{
		Wheel->UpdatePhysicsState(delta);
		if (bPushesByTime) Wheel->MeasurePushOnSphere(delta, bAroundStep);
		else Wheel->ForgetPushOnSphere();
		Wheel->UpdateSuspension(delta);
	}

	if (DisableSuspensionThisFrame())
	{
		// No wheel pushes in this step.
		for (auto& Wheel : WheelSubBodies) Wheel->ForgetPushOnSphere();
		return;
	}

	// 2) Apply suspension force + wall force
	for (auto& Axle : SkySimulation->PVehicle->GetAxles())
	{
		if (Axle.Setup.WheelIndex.Num() != 2)
			continue;

		uint16 WheelIdxA = Axle.Setup.WheelIndex[0];
		uint16 WheelIdxB = Axle.Setup.WheelIndex[1];

		auto& WheelA = WheelSubBodies[WheelIdxA];
		auto& WheelB = WheelSubBodies[WheelIdxB];

		// --- Base spring and damping forces ---
		auto ApplyWheelSuspension = [this, delta](USWheelSubBody& W)
			{
				if (!W.IsOnGround())
					return;

                if (TryApplyWheelSuspensionForce(W, W.GetSuspensionForce())) return;
				const FVector SuspensionDir = GetPhysUpVector().GetSafeNormal();
				const FVector ContactNormal = W.GetHitContactNormal().GetSafeNormal();
				const float Load = W.GetSuspensionForce();
				const float Dot = FVector::DotProduct(SuspensionDir, ContactNormal);
				const float LegacyScale = 1.f;

				const float Denominator = FMath::Max(Dot, 0.1f);
				const float InvDotScale = FMath::Clamp(1.0f / Denominator, 0.0f, 10.0f);
				const float InvDotBlend = FMath::Clamp(CVarSkyLeagueSuspensionInvDotBlend.GetValueOnAnyThread(), 0.0f, 1.0f);
				const float Scale = FMath::Lerp(LegacyScale, InvDotScale, InvDotBlend);

				const float NormalBlend = FMath::Clamp(CVarSkyLeagueSuspensionNormalBlend.GetValueOnAnyThread(), 0.0f, 1.0f);
				const FVector ForceDirection = FMath::Lerp(SuspensionDir, ContactNormal, NormalBlend).GetSafeNormal();
				FVector Force = ForceDirection * Load * Scale;
				// const FVector ApplicationPoint = W.WorldPos();
				const FVector ApplicationPoint = W.GetSuspensionForceApplicationPoint();
				/*if (NumFrame() - SinceCanMoveFrame < 3)
				{
					UE_LOG(
						LogTemp,
						Warning,
						TEXT("[ApplyWheelSuspension] For Frame=%d on wheel=%d. Delta=%fs, HitNormal=%s, ApplicationPoint=%s, Force=%f SpringDisplacement=%fcm"), NumFrame(), W.Idx(), delta,
						*W.GetHitContactNormal().ToString(), *ApplicationPoint.ToString(), Load, W.SpringDisplacement());
				}*/
				/*UE_LOG(
					SpeedPhysicsLog,
					Warning,
					TEXT("[ApplyWheelSuspension] For Frame=%d on wheel=%d. Force=%s, ApplicationPoint=%s, Kinematic=%s"), NumFrame(), W.Idx(),
					*Force.ToString(), *ApplicationPoint.ToString(), *BasePhysicsState.Kinematic.ToString());
					if (W.Idx() == 0)
					{
						UE_LOG(
							SpeedPhysicsLog,
							Warning,
							TEXT("[ApplyWheelSuspension] For Frame=%d on wheel=%d. ChassisUp=%s, HitNormal=%s, ApplicationPoint=%s, HitDistance=%fcm Force=%f Vel=%fcm/s SpringDisplacement=%fcm"), NumFrame(), W.Idx(), *GetPhysUpVector().ToString(),
							*W.GetHitContactNormal().ToString(), *ApplicationPoint.ToString(), W.GetHit().Distance, Load, GetPhysCOMVelocity().Size(), W.SpringDisplacement());
					}*/
				AddPhysForceAtPoint(Force, ApplicationPoint);

#if !(UE_BUILD_SHIPPING)
				if (CVarSkyLeagueSuspensionDebug.GetValueOnAnyThread() != 0)
				{
					UE_LOG(SpeedPhysicsLog, Log,
						TEXT("[Suspension] Frame=%d Wheel=%d Load=%.2f Dot=%.3f Scale=%.3f NormalBlend=%.2f InvDotBlend=%.2f Force=%s Point=%s"),
						NumFrame(), W.Idx(), Load, Dot, Scale, NormalBlend, InvDotBlend, *Force.ToString(), *ApplicationPoint.ToString());
				}
#endif
			};

		// What the wheels that rest on a sphere they let through give the car. See p.IAmSpeed.WheelSphere.PushFromStepStart.
		const auto ApplyAndMeasure = [this, &ApplyWheelSuspension](USWheelSubBody& W)
		{
			const FVector PushBefore = GetPhysAcceleration(), TurnBefore = GetPhysAngularAcceleration();
			ApplyWheelSuspension(W);
			if (!W.RestsOnSphereItLetsThrough()) return;
			if (!PushOffSpheres.IsSet()) PushOffSpheres.Emplace();
			const FVector Given = GetPhysAcceleration() - PushBefore, GivenTurn = GetPhysAngularAcceleration() - TurnBefore;
			PushOffSpheres->Acceleration += Given;
			PushOffSpheres->SpinAcceleration += GivenTurn;
			W.KeepPushOnSphere(Given, GivenTurn);
		};
		ApplyAndMeasure(*WheelA);
		ApplyAndMeasure(*WheelB);
	}
	if (bAroundStep) PushOffNearbySpheres(delta);
}

// Two limits. Each wheel finds the part of its push from its own effect on the car alone: several wheels near the same sphere can
// together send the car back faster than it came. And this push goes along the normal of the contact: a car that applies the forces of
// its wheels itself, with TryApplyWheelSuspensionForce, is not asked here.
void USpeedWheeledComponent::PushOffNearbySpheres(float Delta)
{
	const FVector Push = GetPhysAcceleration(), Turn = GetPhysAngularAcceleration();
	const auto Apply = [&]()
	{
		bool bPushes = false;
		for (const auto& Wheel : WheelSubBodies)
		{
			FVector Force, Point;
			if (!Wheel || !Wheel->TryComputePushNearSphere(Force, Point)) continue;
			const FVector Before = GetPhysAcceleration(), TurnBefore = GetPhysAngularAcceleration();
			AddPhysForceAtPoint(Force, Point);
			Wheel->KeepPushOnSphere(GetPhysAcceleration() - Before, GetPhysAngularAcceleration() - TurnBefore);
			bPushes = true;
		}
		return bPushes;
	};
	// Whether a wheel changes its push once it knows what all of them give. They read the same sum: their order does not matter.
	const auto Settle = [&]()
	{
		FVector Given = GetPhysAcceleration() - Push, GivenTurn = GetPhysAngularAcceleration() - Turn;
		if (PushOffSpheres.IsSet())
		{
			Given += PushOffSpheres->Acceleration;
			GivenTurn += PushOffSpheres->SpinAcceleration;
		}
		bool bChanges = false;
		for (const auto& Wheel : WheelSubBodies)
		{
			if (Wheel && Wheel->PushAllAtOnceIfGoneByNextStep(Given, GivenTurn, Delta)) bChanges = true;
		}
		return bChanges;
	};
	if (!Apply()) return;
	// Each wheel changes its push once at most, so this ends.
	while (Delta > 0.0f && Settle())
	{
		SetPhysAcceleration(Push);
		SetPhysAngularAcceleration(Turn);
		Apply();
	}
	if (!PushOffSpheres.IsSet()) PushOffSpheres.Emplace();
	PushOffSpheres->Near = GetPhysAcceleration() - Push;
	PushOffSpheres->NearSpin = GetPhysAngularAcceleration() - Turn;
	PushOffSpheres->Acceleration += PushOffSpheres->Near;
	PushOffSpheres->SpinAcceleration += PushOffSpheres->NearSpin;
}

void USpeedWheeledComponent::ForgetPushOffSpheres()
{
	if (PushOffSpheres.IsSet() && !(PushOffSpheres->Near.IsZero() && PushOffSpheres->NearSpin.IsZero()))
	{
		AddPhysAcceleration(-PushOffSpheres->Near);
		AddPhysAngularAcceleration(-PushOffSpheres->NearSpin);
	}
	PushOffSpheres.Reset();
	// Nor is there anything left for an impact to take back.
	for (const auto& Wheel : WheelSubBodies)
	{
		if (Wheel) Wheel->KeepPushOnSphere(FVector::ZeroVector, FVector::ZeroVector);
	}
}

void USpeedWheeledComponent::RenewPushOffSpheres()
{
	if (!PushOffSpheres.IsSet()) return;
	// The wheels take back what they gave, then all of them read the same velocity.
	const FVector Others = GetPhysAcceleration() - PushOffSpheres->Acceleration;
	const FVector OthersTurn = GetPhysAngularAcceleration() - PushOffSpheres->SpinAcceleration;
	SetPhysAcceleration(Others);
	SetPhysAngularAcceleration(OthersTurn);
	// One that no longer pushes at this velocity leaves nothing for a later impact of this step to take back.
	for (const auto& Wheel : WheelSubBodies)
	{
		if (Wheel) Wheel->KeepPushOnSphere(FVector::ZeroVector, FVector::ZeroVector);
	}
	for (const auto& Wheel : WheelSubBodies)
	{
		if (!Wheel || !Wheel->RenewPushOnSphere()) continue;
		const FVector Before = GetPhysAcceleration(), TurnBefore = GetPhysAngularAcceleration();
		if (!TryApplyWheelSuspensionForce(*Wheel, Wheel->GetSuspensionForce()))
			AddPhysForceAtPoint(Wheel->GetSuspensionForce() * Wheel->GetHitContactNormal().GetSafeNormal(), Wheel->GetSuspensionForceApplicationPoint());
		Wheel->KeepPushOnSphere(GetPhysAcceleration() - Before, GetPhysAngularAcceleration() - TurnBefore);
	}
	PushOffSpheres->Acceleration = GetPhysAcceleration() - Others;
	PushOffSpheres->SpinAcceleration = GetPhysAngularAcceleration() - OthersTurn;
	PushOffSpheres->Near = PushOffSpheres->NearSpin = FVector::ZeroVector;
	PushOffNearbySpheres(0.0f);
}

void USpeedWheeledComponent::HandleAngularDamping(const float& delta)
{
	const auto AngularVelocityToDampen = GetPhysAngularVelocity() - WheeledPhysicsState.AllowedAngularVelocity;
	if (!OneWheelOnGround())
	{
		DampenAirAngularVelocity(AngularVelocityToDampen, delta);
		return;
	}

	// The wheel-frame model owns ground yaw through tire forces. Neither the
	// aerial drag nor the legacy ground damping may counteract that response.
	if (!bUseWheelFrameLateralFriction || bUseLegacySteeringVelocityState)
	{
		const auto GroundNormal = GetNormalFromWheels();
		const auto GroundAngularVelocity = FVector::DotProduct(AngularVelocityToDampen, GroundNormal) * GroundNormal;
		DampenAngularVelocity(GroundAngularDamping, GroundAngularVelocity, delta);
	}
}

void USpeedWheeledComponent::DampenAngularVelocity(const float& DampingFactor, const FVector& VelocityToDampen, const float& delta)
{
	if (DampingFactor <= 0)
	{
		return;
	}

	auto velocityLength = VelocityToDampen.Length();
	if (velocityLength == 0.0)
	{
		return;
	}
	if (velocityLength <= DampingFactor * delta)
	{
		AddPhysAngularVelocity(-VelocityToDampen);
	}
	else
	{
		auto velocityNormalized = VelocityToDampen / velocityLength;
		auto newVelocity = (1 - DampingFactor / 100.0) * VelocityToDampen;
		auto AngAccelToApply = (newVelocity - VelocityToDampen) / delta;
		AddPhysAngularAcceleration(AngAccelToApply);
	}
}

void USpeedWheeledComponent::DampenAirAngularVelocity(const FVector& VelocityToDampen, const float& delta)
{
	// get axes
	const FVector RollAxis = GetPhysForwardVector();
	const FVector PitchAxis = GetPhysRightVector();
	const FVector YawAxis = GetPhysUpVector();
	const float RollVelocity = FVector::DotProduct(VelocityToDampen, RollAxis);
	const float PitchVelocity = FVector::DotProduct(VelocityToDampen, PitchAxis);
	const float YawVelocity = FVector::DotProduct(VelocityToDampen, YawAxis);

	// get drag coefficients
	const float roll_drag = RollDragCoeff;
	const float pitch_drag = PitchDragCoeff;
	const float yaw_drag = YawDragCoeff;

	const UBoxSubBody* ContactHitbox = GetHitboxSubBodyForConfiguration();
	const int32 ContactFrame = ContactHitbox ? ContactHitbox->GetLastResolvedGroundHitFrame() : INDEX_NONE;
	const int32 CurrentFrame = static_cast<int32>(NumFrame());
	const bool bContactDragRequested = CVarIAmSpeedHullContactContinuousAngularDrag.GetValueOnAnyThread() != 0;
	const bool bFreshContactFrame = ContactFrame >= 0 && ContactFrame >= CurrentFrame - 1 && ContactFrame <= CurrentFrame;
	const bool bContinuousContactDrag = bContactDragRequested && bFreshContactFrame &&
		ContactHitbox && ContactHitbox->HasCurrentExactPlanarContact();
#if !UE_BUILD_SHIPPING
	// Observe the evaluated decision, never replay the native contact query.
	static const auto* ContactDebug = IConsoleManager::Get().FindTConsoleVariableDataInt(TEXT("p.IAmSpeed.AutoRecoverContactDebug"));
	if (bContactDragRequested && bFreshContactFrame && ContactDebug && ContactDebug->GetValueOnAnyThread() != 0)
		UE_LOG(SpeedPhysicsLog, Display, TEXT("[HullContactAngularDrag] frame=%d resolved=%d admitted=%d cached=%d roll=%.17g pitch=%.17g yaw=%.17g dt=%.17g"),
			CurrentFrame, ContactFrame, bContinuousContactDrag ? 1 : 0,
			ContactHitbox && ContactHitbox->HasPhysicsTickGroundContact() ? 1 : 0,
			double(RollVelocity), double(PitchVelocity), double(YawVelocity), double(delta));
#endif

	// compute new angular velocities along each axis
	const float NewRollVelocity = !bContinuousContactDrag && FMath::Abs(RollVelocity) <= roll_drag * delta ? 0.0 :
		RollVelocity * (1.0 - roll_drag * delta);
	const float NewPitchVelocity = !bContinuousContactDrag && FMath::Abs(PitchVelocity) <= pitch_drag * delta ? 0.0 :
		PitchVelocity * (1.0 - pitch_drag * delta);
	const float NewYawVelocity = !bContinuousContactDrag && FMath::Abs(YawVelocity) <= yaw_drag * delta ? 0.0 :
		YawVelocity * (1.0 - yaw_drag * delta);

	const FVector TargetAngularVelocity = NewRollVelocity * RollAxis + NewPitchVelocity * PitchAxis + NewYawVelocity * YawAxis;
	FVector VelocityToSet = FVector::ZeroVector;
	if (NewRollVelocity != 0)
	{
		VelocityToSet += RollVelocity * RollAxis;
	}
	if (NewPitchVelocity != 0)
	{
		VelocityToSet += PitchVelocity * PitchAxis;
	}
	if (NewYawVelocity != 0)
	{
		VelocityToSet += YawVelocity * YawAxis;
	}
	SetDampenedAirAngularVelocity(TargetAngularVelocity, VelocityToSet, delta);
}

void USpeedWheeledComponent::SetDampenedAirAngularVelocity(const FVector& TargetAngularVelocity, const FVector& AngVelocityToSetNow, const float& delta)
{
	const FVector VelocityToSet = AngVelocityToSetNow + WheeledPhysicsState.AllowedAngularVelocity;
	SetPhysAngularVelocity(VelocityToSet);
	const FVector TorqueToApply = (TargetAngularVelocity - AngVelocityToSetNow) / delta;
	AddPhysAngularAcceleration(TorqueToApply);
}

void USpeedWheeledComponent::GameplayTick(const float& DeltaTime, const float& SimTime)
{
	HandleInputs(DeltaTime);
	/*if (CanMove() && CVarIAmSpeedDebugKinematics.GetValueOnAnyThread() != 0 && NumFrame() % 1 == 0)
	{
		UE_LOG(SpeedPhysicsLog, Log,
			TEXT("[%s(%s)][GameplayTick] SinceCanMove=%d COM=%s COMV=%s COMA=%s W=%s Alpha=%s"),
			*GetOwner()->GetName(),
			*GetRole(),
			NbFramesSinceCanMove(),
			*GetPhysCOM().ToString(),
			*GetPhysCOMVelocity().ToString(),
			*GetPhysAccelerationAtPoint(GetPhysCOM()).ToString(),
			*GetPhysAngularVelocity().ToString(),
			*GetPhysAngularAcceleration().ToString());
	}*/
}
void USpeedWheeledComponent::HandleInputs(const float& DeltaTime)
{
	HandleSteering(DeltaTime);
	HandleAcceleration();
}

void USpeedWheeledComponent::ApplyAccelKinematicsConstraint(const float& delta)
{
	applyAccelerationConstraint(delta);
	applyAngularAccelerationConstraint(delta);
}

void USpeedWheeledComponent::applyAccelerationConstraint(const float& delta)
{
	VelocityChangeOverLimit = FVector::ZeroVector;
	if (IsSpeedLimitPreservedByExactSupport(delta)) return;
	const FVector COMVelocity = GetPhysCOMVelocity();
	const FVector NewCOMVelocity = SSBox::AdvanceVelocity(COMVelocity, GetPhysAcceleration(), delta);
	const FVector ClampedCOMVelocity = NewCOMVelocity.GetClampedToMaxSize(GetPhysMaxSpeed());
	VelocityChangeOverLimit = NewCOMVelocity - ClampedCOMVelocity;
	const FVector ActualAcceleration = (ClampedCOMVelocity - COMVelocity) / delta;
	SetPhysAcceleration(ActualAcceleration);
}
void USpeedWheeledComponent::applyAngularAccelerationConstraint(const float& delta)
{
	const FVector AngularAccel = GetPhysAngularAcceleration();
	const FVector AngularVelocity = GetPhysAngularVelocity();
	FVector NewAngularVelocity = SSBox::AdvanceAngularVelocity(AngularVelocity, AngularAccel, delta);
	const float SpeedLimit = GetPhysMaxAngularSpeed();
	NewAngularVelocity = NewAngularVelocity.GetClampedToMaxSize(SpeedLimit);
	const FVector ActualAngularAccel = (NewAngularVelocity - AngularVelocity) / delta;

	if (CVarIAmSpeedDebugSteering.GetValueOnAnyThread() != 0 && NumFrame() % 30 == 0)
	{
		UE_LOG(SpeedPhysicsLog, Log,
			TEXT("[%s(%s)][AngularConstraint] Frame=%d W=%s RequestedA=%s ActualA=%s CapDelta=%s MaxW=%.3f"),
			*GetOwner()->GetName(), *GetRole(), NumFrame(),
			*AngularVelocity.ToString(), *AngularAccel.ToString(), *ActualAngularAccel.ToString(),
			*(ActualAngularAccel - AngularAccel).ToString(), GetPhysMaxAngularSpeed());
	}

	SetPhysAngularAcceleration(ActualAngularAccel);
	const auto* Owner = static_cast<const ISpeedComponent*>(this);
	if (Speed::FCanonicalAngularPreparation::IsRecording(Owner, delta))
	{
		Speed::FCanonicalAngularPreparation::Record(Owner, delta, GetKinematicState(),
			AngularVelocity, AngularAccel, ActualAngularAccel, SpeedLimit, NumWheelsOnGround() == 0);
	}
}
void USpeedWheeledComponent::PostGameplayTick(const float& DeltaTime, const float& SimTime)
{
	WheeledPhysicalInput.bCanMove = CanMove();
	/*// Print Kinematic state for debugging for the first 3 frames after can move
	if (CanMove() && NumFrame() - GetSinceCanMoveFrame() < 3)
	{
		// Print kinematic state here
		UE_LOG(LogTemp, Log, TEXT("[%s(%s)] PostGameplayTick Kinematic State at frame %d: %s"), *GetOwner()->GetName(), *GetRole(), NumFrame(), *BasePhysicsState.Kinematic.ToString());
	}*/
}


float USpeedWheeledComponent::GetSteeringSpeedCap() const
{
	const float steeringAbs = FMath::Abs(GetPhysSteeringInput());
	constexpr float MaxSteeringLoss = 0.11857f;

	return MaxThrottleSpeed * (1.f - MaxSteeringLoss * steeringAbs);
}

float USpeedWheeledComponent::GetMaxThrottleSpeed() const
{
	return MaxThrottleSpeed;
}

bool USpeedWheeledComponent::IsAffectedByGravity() const
{
	return bEnableGravity;
}

void USpeedWheeledComponent::SetIsAffectedByGravity(bool value)
{
	bEnableGravity = value;
}

void USpeedWheeledComponent::EnableGravity()
{
	bEnableGravity = true;
}


bool USpeedWheeledComponent::HasAuthority() const
{
	return GetWorld()->GetAuthGameMode() != nullptr;
}

bool USpeedWheeledComponent::IsOwningClient() const
{
	return GetOwnerRole() == ROLE_AutonomousProxy;
}

bool USpeedWheeledComponent::IsRemoteClient() const
{
	return !HasAuthority() && !IsOwningClient();
}

FString USpeedWheeledComponent::GetRole() const
{
	if (HasAuthority())
	{
		return TEXT("Server");
	}
	else if (IsOwningClient())
	{
		return TEXT("Client");
	}
	else if (IsRemoteClient())
	{
		return TEXT("Remote");
	}
	return TEXT("Unknown");
}

unsigned char USpeedWheeledComponent::NumWheelsOnGround() const
{
	return static_cast<unsigned char>(WheeledGameState.NbWheelsOnGround);
}

const TArray<TObjectPtr<USWheelSubBody>>& USpeedWheeledComponent::GetWheelSubBodies() const
{
	return WheelSubBodies;
}

void USpeedWheeledComponent::UpdateWheelVisuals()
{
	for (auto& W : WheelSubBodies)
	{
		const SWheelRenderData& R = W->GetRenderData();

		FRotator steerRot(R.SteerRotation);
		FRotator rollRot(R.RollRotation);
		PVehicleOutput->Wheels[W->Idx()].SteeringAngle = steerRot.Yaw;
		PVehicleOutput->Wheels[W->Idx()].AngularPosition = W->GetRollAngle();
	}
}

void USpeedWheeledComponent::RecoverWheelState()
{
	for (auto& W : WheelSubBodies)
	{
		if (!W->HasSuspensionSim())
		{
			UE_LOG(LogTemp, Error, TEXT("[WheelSuspensionBinding] missing suspension sim for wheel %d during RecoverWheelState"), W->Idx());
			continue;
		}
		// float rollAngle = WheeledPhysicsState.WheelsAngularPosition[W->Idx()];
		// W->SetRollAngle(rollAngle);
		// float omega = WheeledPhysicsState.WheelsOmega[W->Idx()];
		// W->SetAngularVelocity(omega);
		float lastDisplacement = WheeledPhysicsState.SuspensionLastDisplacement[W->Idx()];
		W->SetLastDisplacement(lastDisplacement);
		// What the last step played left on the wheel, this one or a later one, is not part of a state to go back to.
		W->ForgetSphereAtImpact();
		W->ForgetPushOnSphere();
	}
}

void USpeedWheeledComponent::RegisterWheelState()
{
	for (auto& W : WheelSubBodies)
	{
		WheeledPhysicsState.SuspensionLastDisplacement[W->Idx()] = W->GetLastDisplacement();
	}
}

void USpeedWheeledComponent::ResetWheelTransientStateForCurrentPose(
	const bool bUseGroundContactGeometry)
{
	WheeledPhysicsState.AllowedSideVelocity = FVector::ZeroVector;
	WheeledPhysicsState.AllowedAngularVelocity = FVector::ZeroVector;
	WheeledPhysicsState.FramesSinceLastImpact = 0;

	for (auto& W : WheelSubBodies)
	{
		// A support sweep can be published after the suspension simulator last ran
		// in its airborne state. At a countdown release or authoritative reset,
		// initialize the transient from the geometry of that established contact;
		// carrying the stale air length into the first movable frame creates a
		// fictitious compression delta and damping impulse.
		const float CurrentDisplacement = bUseGroundContactGeometry && W->IsOnGround()
			? W->ContactSpringDisplacement()
			: W->SpringDisplacement();
		W->SetLastDisplacement(CurrentDisplacement);
		W->SetAngularVelocity(0.0f);
		W->ForgetPushOnSphere();
		WheeledPhysicsState.SuspensionLastDisplacement[W->Idx()] = CurrentDisplacement;
	}
}

float USpeedWheeledComponent::GetSuspensionOffset(int WheelIndex)
{
	if (WheelIndex < 0 || WheelIndex >= WheelSubBodies.Num())
	{
		return 0.0f;
	}
	if (!CanMove())
	{
		return 0.0f;
	}
	return WheelSubBodies[WheelIndex]->GetSuspensionOffset();
}

bool USpeedWheeledComponent::CanMove() const
{
	return WheeledPhysicsState.nbFramesbeforeCanMove == 0;
}

bool USpeedWheeledComponent::CountdownHasStarted() const
{
	return WheeledPhysicsState.bStartCountdown;
}

void USpeedWheeledComponent::StartConfrontationInSec(const float& Time)
{
	StartConfrontationLocal(Time);
}

void USpeedWheeledComponent::StartConfrontationLocal(const float& TimeSec)
{
	/*
	GEngine->AddOnScreenDebugMessage(-1, 5.0f, FColor::Blue, FString::Printf(TEXT("[%s] Car will be able to move in %ds"),
		*GetRole(), TimeSec));
	}*/
	FreezeMovement();
	const uint32 Now = NumFrame();
	uint16 BaseNbFrame = FMath::RoundToInt(TimeSec * EngineFPS);
	WheeledPhysicsState.nbFramesbeforeCanMove = FMath::Max(BaseNbFrame, MinNbFramesBeforeCanMove);
	WheeledPhysicsState.bStartCountdown = WheeledPhysicsState.nbFramesbeforeCanMove > 0;
	SinceCanMoveFrame = INDEX_NONE;
	if (!WheeledPhysicsState.bStartCountdown)
	{
		SinceCanMoveFrame = NumFrame();
		UnFreezeMovement();
	}
}

void USpeedWheeledComponent::StartConfrontationMulti_Implementation(const float& TimeSec)
{
	StartConfrontationLocal(TimeSec);
}

void USpeedWheeledComponent::StartTestWithVelocity(const FVector& InitialVelocity)
{
	StartTestWithVelocityMulti(InitialVelocity);
}

void USpeedWheeledComponent::StartTestWithVelocity(const FVector& InitialVelocity, const FVector& InitialAngularVelocity)
{
	StartTestWithVelocityAndAngularVelocityMulti(InitialVelocity, InitialAngularVelocity);
}

void USpeedWheeledComponent::StartTestWithVelocityLocal(const FVector& InitialVelocity)
{
	RegisterTestVelocity(InitialVelocity);
}

void USpeedWheeledComponent::StartTestWithVelocityLocal(const FVector& InitialVelocity, const FVector& InitialAngularVelocity)
{
	RegisterTestVelocity(InitialVelocity, InitialAngularVelocity);
}

void USpeedWheeledComponent::InitializeWheelFrameHandbrakeState(const float InitialValue, const float InitialActiveTime)
{
	WheelFrameHandbrakeValue = FMath::Clamp(InitialValue, 0.0f, 1.0f);
	WheelFrameHandbrakeActiveTime = FMath::Max(0.0f, InitialActiveTime);
	LastWheelFrameHandbrakeUpdateFrame = INDEX_NONE;
}

void USpeedWheeledComponent::StartTestWithVelocityMulti_Implementation(const FVector& InitialVelocity)
{
	StartTestWithVelocityLocal(InitialVelocity);
}

void USpeedWheeledComponent::StartTestWithVelocityAndAngularVelocityMulti_Implementation(const FVector& InitialVelocity, const FVector& InitialAngularVelocity)
{
	StartTestWithVelocityLocal(InitialVelocity, InitialAngularVelocity);
}

void USpeedWheeledComponent::SetCannotMove()
{
	// GEngine->AddOnScreenDebugMessage(-1, 5.0f, FColor::Blue, FString::Printf(TEXT("[Server] Car cannot Move")));
	SetCannotMoveMulti();
}

void USpeedWheeledComponent::SetCannotMoveLocal()
{
	FreezeMovement();
	WheeledPhysicsState.bStartCountdown = false;
	WheeledPhysicsState.nbFramesbeforeCanMove = 1;
	SinceCanMoveFrame = INDEX_NONE;
	bSimTimelineWasCanMove = false;
}

void USpeedWheeledComponent::SetCannotMoveMulti_Implementation()
{
	// GEngine->AddOnScreenDebugMessage(-1, 5.0f, FColor::Blue, FString::Printf(TEXT("[Client] Car cannot Move")));
	SetCannotMoveLocal();
}

void USpeedWheeledComponent::UpdateWheelOnGroundStates()
{
	WheeledGameState.NbWheelsOnGround = 0;
	for (const auto& W : WheelSubBodies)
	{
		if (W->IsOnGround())
		{
			WheeledGameState.NbWheelsOnGround++;
		}
	}
}

float USpeedWheeledComponent::GetPhysThrottleInput() const
{
	return static_cast<float>(WheeledPhysicalInput.Throttle) / 255.0f;
}

float USpeedWheeledComponent::GetPhysBrakeInput() const
{
	return static_cast<float>(WheeledPhysicalInput.Brake) / 255.0f;
}

float USpeedWheeledComponent::GetPhysSteeringInput() const
{
	return static_cast<float>(WheeledPhysicalInput.Steer) / 127.0f;
}

void USpeedWheeledComponent::SetPhysThrottleInput(const float& Throttle)
{
	// Kept for ABI/Blueprint callers during migration. It cannot become a
	// GameThread writer into the physical-frame input path.
	ensureMsgf(false, TEXT("SetPhysThrottleInput: submit an InputProducer frame instead of a live component value"));
}

void USpeedWheeledComponent::SetPhysBrakeInput(const float& Brake)
{
	// Kept for ABI/Blueprint callers during migration. It cannot become a
	// GameThread writer into the physical-frame input path.
	ensureMsgf(false, TEXT("SetPhysBrakeInput: submit an InputProducer frame instead of a live component value"));
}

void USpeedWheeledComponent::SetPhysSteeringInput(const float& Steering)
{
	// Kept for ABI/Blueprint callers during migration. It cannot become a
	// GameThread writer into the physical-frame input path.
	ensureMsgf(false, TEXT("SetPhysSteeringInput: submit an InputProducer frame instead of a live component value"));
}

TArray<SWheelGroundContact>& USpeedWheeledComponent::GetPendingWheelContacts()
{
	return PendingWheelContacts;
}

const TArray<SWheelGroundContact>& USpeedWheeledComponent::GetPendingWheelContacts() const
{
	return PendingWheelContacts;
}

void USpeedWheeledComponent::RegisterWheelGroundContact(const SWheelGroundContact& Contact)
{
	PendingWheelContacts.Add(Contact);
}

float USpeedWheeledComponent::GetForwardFriction() const
{
	return GroundFriction.X;
}

float USpeedWheeledComponent::GetSideFriction() const
{
	return GroundFriction.Y;
}

float USpeedWheeledComponent::GetLocalForwardFriction() const
{
	return GetForwardFriction();
}

float USpeedWheeledComponent::GetLocalSideFriction() const
{
	return GetSideFriction();
}

bool USpeedWheeledComponent::LeftFrontWheelIsOnGround() const
{
	return WheelIdxIsOnGround(0);
}

bool USpeedWheeledComponent::RightFrontWheelIsOnGround() const
{
	return WheelIdxIsOnGround(1);
}

bool USpeedWheeledComponent::LeftRearWheelIsOnGround() const
{
	return WheelIdxIsOnGround(2);
}

bool USpeedWheeledComponent::RightRearWheelIsOnGround() const
{
	return WheelIdxIsOnGround(3);
}

bool USpeedWheeledComponent::FrontWheelsAreOnGround() const
{
	return LeftFrontWheelIsOnGround() && RightFrontWheelIsOnGround();
}

bool USpeedWheeledComponent::RearWheelsAreOnGround() const
{
	return LeftRearWheelIsOnGround() && RightRearWheelIsOnGround();
}

bool USpeedWheeledComponent::LeftWheelsAreOnGround() const
{
	return LeftFrontWheelIsOnGround() && LeftRearWheelIsOnGround();
}

bool USpeedWheeledComponent::RightWheelsAreOnGround() const
{
	return RightFrontWheelIsOnGround() && RightRearWheelIsOnGround();
}

void USpeedWheeledComponent::HandlePhysicsAutoRecover()
{

}

void USpeedWheeledComponent::HandleGroundAirState()
{
	if (IsOnTheGround())
		SetGroundState();
	else
		SetAirState();
}

void USpeedWheeledComponent::SetGroundState()
{
	bool WasInAir = !WheeledGameState.bGroundState;
	if (WasInAir)
	{
#if !(UE_BUILD_SHIPPING)
		// UE_LOG(SpeedPhysicsLog, Log, TEXT("[%s(%s)][GROUND LANDING] At Frame = %d, Time in air: %fs"),
		//	*GetOwner()->GetName(), *GetRole(), NumFrame(), WheeledGameState.NbFrameSinceInAir * (1.0 / EngineFPS));
#endif
		// PrintKinematics();
	}

	// update ground state
	WheeledGameState.bGroundState = true;
	WheeledPhysicsState.NbFramesSinceGroundContact = 0;
	WheeledGameState.NbFrameSinceInAir = 0;

	SetGroundStatePrv(WasInAir);
}

void USpeedWheeledComponent::SetAirState()
{
	// if car was on ground, store current date
	bool WasOnGround = WheeledGameState.bGroundState;
	if (WasOnGround)
	{
#if !(UE_BUILD_SHIPPING)
		// UE_LOG(SpeedPhysicsLog, Log, TEXT("[%s(%s)][AIR TAKEOFF] At Frame = %d, Kinematics: %s"),
		//	*GetOwner()->GetName(), *GetRole(), NumFrame(), *BasePhysicsState.Kinematic.ToString());
#endif
	}
	// update ground state
	WheeledGameState.bGroundState = false;
	WheeledPhysicsState.NbFramesSinceGroundContact++;
	WheeledGameState.NbFrameSinceInAir++;

	SetAirStatePrv();
}

void USpeedWheeledComponent::SetGroundStatePrv(bool bWasInAir)
{
}

void USpeedWheeledComponent::SetAirStatePrv()
{
}

void USpeedWheeledComponent::HandleAcceleration()
{
	if (!CanMove())
	{
		// GEngine->AddOnScreenDebugMessage(-1, 0.0f, FColor::Red, FString::Printf(TEXT("[%s] Cannot move for the moment!!!!"), *GetRole()));
		return;
	}
    if (RocketSimGroundHandlingVersion == 1 && NumWheelsOnGround() > 0)
    {
        ApplyRocketSimGroundDriveAcceleration();
        return;
    }
	const float TotalAccel = ComputeDriveAccel();
	ApplyDriveAcceleration(TotalAccel);
}

bool USpeedWheeledComponent::IsAcceleratingForWheelFriction() const
{
	return FMath::Abs(GetPhysThrottleInput() - GetPhysBrakeInput()) >= ThrottleDeadzone;
}

bool USpeedWheeledComponent::HasDriveInputForGroundFriction() const
{
	return FMath::Abs(GetPhysThrottleInput()) >= ThrottleDeadzone || FMath::Abs(GetPhysBrakeInput()) >= ThrottleDeadzone;
}

bool USpeedWheeledComponent::IsHandbrakingForWheelFriction() const
{
	return false;
}

bool USpeedWheeledComponent::IsHandbrakingForwardForWheelFriction() const
{
	return GetPhysForwardSpeed() >= 0.0f;
}

void USpeedWheeledComponent::UpdateWheelFrameHandbrakeValue(const float& Delta)
{
	if (LastWheelFrameHandbrakeUpdateFrame == NumFrame())
	{
		return;
	}

	LastWheelFrameHandbrakeUpdateFrame = NumFrame();
	const float Target = IsHandbrakingForWheelFriction() ? 1.0f : 0.0f;
	const bool bRising = Target > WheelFrameHandbrakeValue;
	float Rate = bRising ? WheelFrameHandbrakeRiseRate : WheelFrameHandbrakeFallRate;
	const bool bReferenceGround = RocketSimGroundHandlingVersion == 1;
	const bool bMayUseNeutralRelease = bReferenceGround && Target == 0.0f && WheelFrameHandbrakeNeutralFallRate > 0.0f
		&& WheelFrameHandbrakeValue > KINDA_SMALL_NUMBER && NumWheelsOnGround() == 4
		&& FMath::Abs(GetPhysSteeringInput()) < ThrottleDeadzone
		&& !HasDriveInputForGroundFriction() && !HasBoostThrottleForRocketSimGroundHandling();
	if (bReferenceGround && (bRising || bMayUseNeutralRelease))
	{
		const FVector CenterVelocity = GetPhysVelocityAtPoint(GetPhysCOM());
		const double LateralSpeed = FMath::Abs(FVector::DotProduct(CenterVelocity, GetPhysRightVector()));
		const double LongitudinalSpeed = FMath::Abs(GetPhysForwardSpeed());
		// Use the RS1 tire slip dead zone when observing the direction at low speed.
		if (LateralSpeed > FMath::Max(LongitudinalSpeed, 5.0))
		{
			constexpr float LateralHandbrakeRiseRate = 12.0f;
			Rate = bRising ? LateralHandbrakeRiseRate : WheelFrameHandbrakeNeutralFallRate;
		}
	}
	if (Target > KINDA_SMALL_NUMBER)
	{
		WheelFrameHandbrakeActiveTime += Delta;
	}
	else
	{
		WheelFrameHandbrakeActiveTime = 0.0f;
	}
	WheelFrameHandbrakeValue = FMath::Clamp(
		FMath::FInterpConstantTo(WheelFrameHandbrakeValue, Target, Delta, FMath::Max(0.0f, Rate)),
		0.0f,
		1.0f);
}

float USpeedWheeledComponent::ComputeWheelFrameSteerAngle(const float& AbsForwardSpeed, const float& TargetRadius, const float& Wheelbase) const
{
	const float NormalSteerAngle = EvaluateLinearFloatCurve(SteerAngleFromSpeedCurve, AbsForwardSpeed, 0.0f);
    if (RocketSimGroundHandlingVersion == 1)
        return FMath::Lerp(NormalSteerAngle, EvaluateLinearFloatCurve(HandbrakeSteerAngleFromSpeedCurve, AbsForwardSpeed, NormalSteerAngle), WheelFrameHandbrakeValue);

	if (CVarIAmSpeedWheelFrameHandbrakeSteeringBlendModel.GetValueOnAnyThread() != 0
		&& !bUseLegacySteeringVelocityState
		&& (IsHandbrakingForWheelFriction() || WheelFrameHandbrakeValue > KINDA_SMALL_NUMBER)
		&& HandbrakeSteerAngleFromSpeedCurve.Num() > 0)
	{
		const float Input = FMath::Clamp(GetPhysSteeringInput(), -1.0f, 1.0f);
		const float RawFraction = Input * SteeringInputCalibrationScale(GetPhysSteeringInput());
		float NormalFraction = RawFraction;
		const float FullFractionCVar = CVarIAmSpeedWheelFrameNormalInputFullFraction.GetValueOnAnyThread();
		const float FullFractionOverride = FMath::IsFinite(FullFractionCVar) && FullFractionCVar < 0.0f
			? WheelFrameNormalInputFullFraction : FullFractionCVar;
		if (FMath::IsFinite(FullFractionOverride) && FullFractionOverride >= 0.0f && FMath::Abs(Input) > 0.75f)
		{
			// Use the accepted normal input endpoints at either end of the blend.
			// The normal-only call path below remains unchanged.
			const float ThreeQuarterFraction = 0.75f * SteeringInputCalibrationScale(0.75f);
			const float FullFraction = FMath::Clamp(FullFractionOverride, ThreeQuarterFraction, 1.0f);
			const float Fraction = FMath::Lerp(ThreeQuarterFraction, FullFraction, (FMath::Abs(Input) - 0.75f) * 4.0f);
			NormalFraction = Input < 0.0f ? -Fraction : Fraction;
		}
		const float NormalInputScale = FMath::Abs(RawFraction) > KINDA_SMALL_NUMBER
			? NormalFraction / RawFraction : 1.0f;
		const float HandbrakeAngle = EvaluateLinearFloatCurve(HandbrakeSteerAngleFromSpeedCurve, AbsForwardSpeed, NormalSteerAngle);
		const float HalfFractionCVar = CVarIAmSpeedWheelFrameHandbrakeHalfInputFraction.GetValueOnAnyThread();
		const float HalfFractionOverride = FMath::IsFinite(HalfFractionCVar) && HalfFractionCVar < 0.0f
			? WheelFrameHandbrakeHalfInputFraction : HalfFractionCVar;
		const float AbsInput = FMath::Abs(Input);
		constexpr float QuarterInput = 32.0f / 127.0f;
		constexpr float HalfInput = 64.0f / 127.0f;
		constexpr float ThreeQuarterInput = 95.0f / 127.0f;
		const float QuarterFractionCVar = CVarIAmSpeedWheelFrameHandbrakeQuarterInputFraction.GetValueOnAnyThread();
		const float QuarterFractionOverride = FMath::IsFinite(QuarterFractionCVar) && QuarterFractionCVar < 0.0f
			? WheelFrameHandbrakeQuarterInputFraction : QuarterFractionCVar;
		if (CVarIAmSpeedWheelFrameHandbrakeSteeringBlendModel.GetValueOnAnyThread() == 1
			&& FMath::IsFinite(QuarterFractionOverride) && QuarterFractionOverride >= 0.0f
			&& AbsInput > 0.0f && AbsInput < HalfInput)
		{
			const float ReferenceQuarterFraction = QuarterInput * SteeringInputCalibrationScale(QuarterInput);
			const float QuarterFraction = FMath::Clamp(QuarterFractionOverride, 0.25f, 0.45f);
			const float QuarterDelta = QuarterFraction - ReferenceQuarterFraction;
			const float AbsRawFraction = FMath::Abs(RawFraction);
			if (QuarterDelta != 0.0f && AbsRawFraction > 0.0f)
			{
				float CommandFraction = AbsRawFraction;
				if (FMath::IsFinite(HalfFractionOverride) && HalfFractionOverride >= 0.0f && AbsInput > QuarterInput)
				{
					const float ReferenceHalfFraction = HalfInput * SteeringInputCalibrationScale(HalfInput);
					const float HalfFraction = FMath::Clamp(HalfFractionOverride, 0.50f, 0.60f);
					const float HalfWeight = (AbsInput - QuarterInput) / (HalfInput - QuarterInput);
					CommandFraction = AbsRawFraction + (HalfFraction - ReferenceHalfFraction) * HalfWeight;
				}
				const float QuarterWeight = AbsInput <= QuarterInput
					? AbsInput / QuarterInput
					: (HalfInput - AbsInput) / (HalfInput - QuarterInput);
				CommandFraction += QuarterDelta * QuarterWeight;
				const float AdjustedHandbrakeAngle = HandbrakeAngle * (CommandFraction / AbsRawFraction);
				return FMath::Lerp(NormalSteerAngle * NormalInputScale, AdjustedHandbrakeAngle, WheelFrameHandbrakeValue);
			}
		}

		if (CVarIAmSpeedWheelFrameHandbrakeSteeringBlendModel.GetValueOnAnyThread() == 1
			&& FMath::IsFinite(HalfFractionOverride) && HalfFractionOverride >= 0.0f
			&& AbsInput > QuarterInput && AbsInput < ThreeQuarterInput)
		{
			const float ReferenceHalfFraction = HalfInput * SteeringInputCalibrationScale(HalfInput);
			const float HalfFraction = FMath::Clamp(HalfFractionOverride, 0.50f, 0.60f);
			const float Delta = HalfFraction - ReferenceHalfFraction;
			const float AbsRawFraction = FMath::Abs(RawFraction);
			if (Delta != 0.0f && AbsRawFraction > KINDA_SMALL_NUMBER)
			{
				const float Weight = AbsInput <= HalfInput
					? (AbsInput - QuarterInput) / (HalfInput - QuarterInput)
					: (ThreeQuarterInput - AbsInput) / (ThreeQuarterInput - HalfInput);
				const float CommandFraction = AbsRawFraction + Delta * Weight;
				const float AdjustedHandbrakeAngle = HandbrakeAngle * (CommandFraction / AbsRawFraction);
				return FMath::Lerp(NormalSteerAngle * NormalInputScale, AdjustedHandbrakeAngle, WheelFrameHandbrakeValue);
			}
		}

		// Optional compensatory ablation, not a claim that the inherited speed
		// basis is wrong: RocketSim also evaluates steering at forward speed.
		// Keep the inherited return below literal for default0 and low inputs.
		if (CVarIAmSpeedWheelFrameHandbrakeFullInputCOMSpeedModel.GetValueOnAnyThread() == 1
			&& FMath::Abs(Input) > 0.75f)
		{
			const float PlanarCOMSpeed = GetPhysCOMVelocity().Size2D();
			const float AbsRawFraction = FMath::Abs(RawFraction);
			const float AnchorFraction = 0.75f * SteeringInputCalibrationScale(0.75f);
			const float FullRawFraction = SteeringInputCalibrationScale(1.0f);
			if (FMath::IsFinite(PlanarCOMSpeed) && PlanarCOMSpeed >= 0.0f
				&& FMath::IsFinite(HandbrakeAngle) && HandbrakeAngle >= 0.0f
				&& AbsRawFraction > KINDA_SMALL_NUMBER
				&& AnchorFraction >= 0.0f && FullRawFraction >= AnchorFraction)
			{
				const float COMEndpointAngle = EvaluateLinearFloatCurve(
					HandbrakeSteerAngleFromSpeedCurve, PlanarCOMSpeed, HandbrakeAngle);
				if (FMath::IsFinite(COMEndpointAngle) && COMEndpointAngle >= 0.0f)
				{
					const float AnchorCommandAngle = AnchorFraction * HandbrakeAngle;
					const float InheritedFullCommandAngle = FullRawFraction * HandbrakeAngle;
					const float FullCommandAngle = FMath::Clamp(
						FullRawFraction * COMEndpointAngle, AnchorCommandAngle, InheritedFullCommandAngle);
					const float FullInputAlpha = FMath::Clamp((FMath::Abs(Input) - 0.75f) * 4.0f, 0.0f, 1.0f);
					const float CommandAngle = FMath::Lerp(AnchorCommandAngle, FullCommandAngle, FullInputAlpha);
					// Both tire and wheel-drive consumers apply RawFraction later.
					// Divide only to preserve that common existing call contract.
					const float BoundedHandbrakeAngle = CommandAngle / AbsRawFraction;
					return FMath::Lerp(NormalSteerAngle * NormalInputScale, BoundedHandbrakeAngle, WheelFrameHandbrakeValue);
				}
			}
		}
		// Callers apply RawFraction during handbrake. Interpolate commanded
		// wheel angles using the existing tire-friction state, without a timer.
		return FMath::Lerp(NormalSteerAngle * NormalInputScale, HandbrakeAngle, WheelFrameHandbrakeValue);
	}

	// Normal steering follows the explicit vehicle curve, matching RocketSim's
	// wheel model. TargetRadius remains a diagnostic target, not an input that
	// silently replaces the configured steering curve.
	if (WheelFrameHandbrakeValue <= KINDA_SMALL_NUMBER)
	{
		return NormalSteerAngle;
	}

	float MaxSteerAngle = NormalSteerAngle;
	const float CurvatureScaleOverride = CVarIAmSpeedWheelFrameSteeringCurvatureScale.GetValueOnAnyThread();
	const float CurvatureScale = FMath::Max(KINDA_SMALL_NUMBER, CurvatureScaleOverride >= 0.0f ? CurvatureScaleOverride : WheelFrameSteeringCurvatureScale);
	if (Wheelbase > KINDA_SMALL_NUMBER && FMath::IsFinite(TargetRadius) && TargetRadius > KINDA_SMALL_NUMBER)
	{
		MaxSteerAngle = FMath::Atan((Wheelbase * CurvatureScale) / FMath::Max(10.0f, TargetRadius));
	}

	if (HandbrakeSteerAngleFromSpeedCurve.Num() > 0)
	{
		const float HandbrakeSteerAngle = EvaluateLinearFloatCurve(HandbrakeSteerAngleFromSpeedCurve, AbsForwardSpeed, MaxSteerAngle);
		MaxSteerAngle = FMath::Lerp(MaxSteerAngle, HandbrakeSteerAngle, WheelFrameHandbrakeValue);
	}

	return MaxSteerAngle;
}
float USpeedWheeledComponent::GetConfiguredWheelbaseCm() const
{
    double MinX = TNumericLimits<double>::Max();
    double MaxX = -TNumericLimits<double>::Max();
    int32 Count = 0;
    for (const TObjectPtr<USWheelSubBody>& Wheel : WheelSubBodies)
    {
        if (!Wheel) continue;
        const double X = Wheel->GetLocalOffset().X;
        if (!FMath::IsFinite(X)) return 0.0f;
        MinX = FMath::Min(MinX, X); MaxX = FMath::Max(MaxX, X); ++Count;
    }
    return Count >= 2 ? static_cast<float>(FMath::Max(0.0, MaxX - MinX)) : 0.0f;
}

float USpeedWheeledComponent::AdaptWheelFrameSteerAngleToReferenceGeometry(float ReferenceSteerAngle) const
{
    const float Reference = WheelFrameSteeringReferenceWheelbaseCm;
    if (!FMath::IsFinite(Reference) || Reference <= KINDA_SMALL_NUMBER)
        return ReferenceSteerAngle;
    const float Configured = GetConfiguredWheelbaseCm();
    // Exact equal-geometry branch preserves the accepted reference response.
    // Scale the already commanded angle, including fractional inputs and the
    // handbrake blend. Mass/inertia, contact arms and body state stay physical.
    if (Configured <= KINDA_SMALL_NUMBER || Configured == Reference)
        return ReferenceSteerAngle;
    const double Curvature = FMath::Tan(static_cast<double>(ReferenceSteerAngle)) / Reference;
    return static_cast<float>(FMath::Atan(Configured * Curvature));
}

void USpeedWheeledComponent::ApplyDriveAcceleration(float Accel)
{
	if (Accel == 0.0f)
		return;

	const uint8 GroundedWheelCount = NumWheelsOnGround();
	if (!bUseWheelFrameLateralFriction || GroundedWheelCount == 0)
	{
		auto GroundNormal = GetNormalFromWheels();
		auto AccelVector = GetPhysForwardVector() - GetPhysForwardVector().Dot(GroundNormal) * GroundNormal;
		if (AccelVector.Normalize())
		{
			AddPhysAcceleration(AccelVector * Accel);
		}
		return;
	}

	const float ForwardSpeed = GetPhysForwardSpeed();
	const float AbsForwardSpeed = FMath::Abs(ForwardSpeed);
	const float PlanarGroundSpeed = GetPhysCOMVelocity().Size2D();
	const float AbsSteeringInput = FMath::Abs(FMath::Clamp(GetPhysSteeringInput(), -1.0f, 1.0f));
	const float TargetRadius = ComputeSteeringRadius(ForwardSpeed, AbsSteeringInput);
	float Wheelbase = 0.0f;
	{
		const FVector SurfaceNormal = GetNormalFromWheels().GetSafeNormal();
		FVector ForwardDir = GetPhysForwardVector() - FVector::DotProduct(GetPhysForwardVector(), SurfaceNormal) * SurfaceNormal;
		if (ForwardDir.Normalize())
		{
			float MinForwardOffset = BIG_NUMBER;
			float MaxForwardOffset = -BIG_NUMBER;
			for (const TObjectPtr<USWheelSubBody>& Wheel : WheelSubBodies)
			{
				if (!Wheel)
					continue;

				const float ForwardOffset = FVector::DotProduct(Wheel->SteeringPos() - GetPhysCOM(), ForwardDir);
				MinForwardOffset = FMath::Min(MinForwardOffset, ForwardOffset);
				MaxForwardOffset = FMath::Max(MaxForwardOffset, ForwardOffset);
			}
			Wheelbase = FMath::Max(0.0f, MaxForwardOffset - MinForwardOffset);
		}
	}
	const float MaxSteerAngle = ComputeWheelFrameSteerAngle(AbsForwardSpeed, TargetRadius, Wheelbase);
	float NormalSteerFraction = 0.0f;
	const bool bUseNormalSteerFraction = TryComputeWheelFrameNormalSteeringInputFraction(NormalSteerFraction);
	const float ReferenceSteerAngle = bUseNormalSteerFraction
		? NormalSteerFraction * MaxSteerAngle
		: FMath::Clamp(GetPhysSteeringInput(), -1.0f, 1.0f)
			* SteeringInputCalibrationScale(GetPhysSteeringInput()) * MaxSteerAngle;
	const float SteerAngle = AdaptWheelFrameSteerAngleToReferenceGeometry(ReferenceSteerAngle);
	const float SlipThreshold = FMath::Max(0.0f, LateralFrictionSlipThreshold);
	const float AccelPerWheel = Accel / static_cast<float>(GroundedWheelCount);
	const bool bIsAccelerating = IsAcceleratingForWheelFriction();
	const float HandbrakeFrictionValue = WheelFrameHandbrakeValue;
	float DebugSteeringRearReleaseScale = 1.0f;
	const bool bDebugWheelFriction = CVarIAmSpeedDebugWheelFriction.GetValueOnAnyThread() != 0;
	int32 DebugDriveWheelCount = 0;
	float DebugDriveAbsLatSpeedSum = 0.0f;
	float DebugDriveAbsLongSpeedSum = 0.0f;
	float DebugDriveFrictionInputSum = 0.0f;
	float DebugDriveLongitudinalScaleSum = 0.0f;
	FVector DebugDriveTotalForce = FVector::ZeroVector;
	FVector DebugDriveAppliedAccel = FVector::ZeroVector;
	float DebugDriveYawTorque = 0.0f;

	for (int32 WheelIndex = 0; WheelIndex < WheelSubBodies.Num(); ++WheelIndex)
	{
		const TObjectPtr<USWheelSubBody>& Wheel = WheelSubBodies[WheelIndex];
		if (!Wheel || !Wheel->IsOnGround())
			continue;

		const FVector SurfaceNormal = Wheel->GetHitContactNormal().GetSafeNormal();
		if (SurfaceNormal.IsNearlyZero())
			continue;

		const float FrictionStateScale = bIsAccelerating ? 1.0f :
			FMath::Max(0.0f, EvaluateLinearFloatCurve(NonAcceleratingFrictionScaleCurve, SurfaceNormal.Z, 1.0f));

		FVector ForwardDir = GetPhysForwardVector() - FVector::DotProduct(GetPhysForwardVector(), SurfaceNormal) * SurfaceNormal;
		if (!ForwardDir.Normalize())
			continue;

		FVector LateralDir = FVector::CrossProduct(SurfaceNormal, ForwardDir).GetSafeNormal();
		const bool bFrontWheel = WheelIndex < 2;
		if (bFrontWheel && !FMath::IsNearlyZero(SteerAngle))
		{
			LateralDir = FQuat(SurfaceNormal, SteerAngle).RotateVector(LateralDir).GetSafeNormal();
		}

		const FVector LongitudinalDir = FVector::CrossProduct(LateralDir, SurfaceNormal).GetSafeNormal();
		const FVector ContactPoint = Wheel->GetHitContactPoint();
		const FVector HardPoint = Wheel->SteeringPos();
		FVector WheelVelocity = GetPhysVelocityAtPoint(HardPoint);
        FVector PrescribedSurfaceVelocity;
        if(Wheel->TryGetPrescribedSupportVelocity(HardPoint,PrescribedSurfaceVelocity))WheelVelocity-=PrescribedSurfaceVelocity;
		const float LateralSpeed = FVector::DotProduct(WheelVelocity, LateralDir);
		const float LongitudinalSpeed = FVector::DotProduct(WheelVelocity, LongitudinalDir);
		const float AbsLateralSpeed = FMath::Abs(LateralSpeed);
		const float AbsLongitudinalSpeed = FMath::Abs(LongitudinalSpeed);
		FVector ChassisUp = GetPhysUpVector().GetSafeNormal();
		if (ChassisUp.IsNearlyZero())
		{
			ChassisUp = SurfaceNormal;
		}
		const FVector PhysCOM = GetPhysCOM();
		const FVector ContactArm = ContactPoint - PhysCOM;
		const FVector ProjectedContactArm = ContactArm - FVector::DotProduct(ContactArm, ChassisUp) * ChassisUp;
		const FVector ForceApplicationPoint = GetWheelFrictionApplicationPoint(*Wheel, ContactPoint, SurfaceNormal);
		if (bDebugWheelFriction)
		{
			++DebugDriveWheelCount;
			DebugDriveAbsLatSpeedSum += AbsLateralSpeed;
			DebugDriveAbsLongSpeedSum += AbsLongitudinalSpeed;
		}
		float FrictionCurveInput = 0.0f;
		if (AbsLateralSpeed > SlipThreshold)
		{
			FrictionCurveInput = AbsLateralSpeed / FMath::Max(KINDA_SMALL_NUMBER, AbsLongitudinalSpeed + AbsLateralSpeed);
		}

		float LongitudinalFrictionScale = FMath::Max(0.0f, EvaluateLinearFloatCurve(LongitudinalFrictionScaleCurve, FrictionCurveInput, 1.0f));
		if (HandbrakeFrictionValue > KINDA_SMALL_NUMBER)
		{
			const float HandbrakeFactor = FMath::Max(0.0f, EvaluateLinearFloatCurve(HandbrakeLongitudinalFrictionFactorCurve, FrictionCurveInput, 1.0f));
			LongitudinalFrictionScale *= FMath::Lerp(1.0f, HandbrakeFactor, HandbrakeFrictionValue);
		}
		const FVector Force = LongitudinalDir * AccelPerWheel * LongitudinalFrictionScale * FrictionStateScale * Mass;
		const FVector AccelBefore = GetPhysAcceleration();
		AddPhysForceAtPoint(Force, ForceApplicationPoint);
		if (bDebugWheelFriction)
		{
			DebugDriveFrictionInputSum += FrictionCurveInput;
			DebugDriveLongitudinalScaleSum += LongitudinalFrictionScale * FrictionStateScale;
			DebugDriveTotalForce += Force;
			DebugDriveAppliedAccel += GetPhysAcceleration() - AccelBefore;
			DebugDriveYawTorque += FVector::DotProduct(FVector::CrossProduct(ProjectedContactArm, Force), SurfaceNormal);
		}
	}

	const uint32 DebugIntervalFrames = static_cast<uint32>(FMath::Max(1, CVarIAmSpeedWheelFrameDebugIntervalFrames.GetValueOnAnyThread()));
	if (bDebugWheelFriction && DebugDriveWheelCount > 0 && NumFrame() % DebugIntervalFrames == 0)
	{
		const FVector UpVector = GetNormalFromWheels();
		const float YawRate = FVector::DotProduct(GetPhysAngularVelocity(), UpVector);
		const float AllowedYawRate = FVector::DotProduct(WheeledPhysicsState.AllowedAngularVelocity, UpVector);
		const float Radius = FMath::Abs(YawRate) > KINDA_SMALL_NUMBER ? AbsForwardSpeed / FMath::Abs(YawRate) : 0.0f;
		FVector ForwardDir = GetPhysForwardVector() - FVector::DotProduct(GetPhysForwardVector(), UpVector) * UpVector;
		ForwardDir.Normalize();
		const FVector RightDir = FVector::CrossProduct(UpVector, ForwardDir).GetSafeNormal();
		const float ForwardAccel = FVector::DotProduct(DebugDriveTotalForce, ForwardDir) / Mass;
		const float SideAccel = FVector::DotProduct(DebugDriveTotalForce, RightDir) / Mass;
		const float AppliedForwardAccel = FVector::DotProduct(DebugDriveAppliedAccel, ForwardDir);
		const float AppliedSideAccel = FVector::DotProduct(DebugDriveAppliedAccel, RightDir);
		const float SideSpeed = FVector::DotProduct(GetPhysCOMVelocity(), RightDir);
		const FVector COMVelocity = GetPhysCOMVelocity();
		const float GroundSpeed = (COMVelocity - FVector::DotProduct(COMVelocity, UpVector) * UpVector).Size();
		const float BasisForwardRate = FVector::DotProduct(GetPhysCOMVelocity(), FVector::CrossProduct(GetPhysAngularVelocity(), ForwardDir));
		const float TotalForwardRateNow = FVector::DotProduct(GetPhysAcceleration(), ForwardDir) + BasisForwardRate;
		UE_LOG(SpeedPhysicsLog, Log,
			TEXT("[%s(%s)][WheelDriveForce] Frame=%d Speed=%.1f GroundSpeed=%.1f SideSpeed=%.1f Accel=%.1f AccelPerWheel=%.1f Steering=%.2f SteerAngle=%.4f Handbrake=%.3f RearRelease=%.3f TargetRadius=%.1f Wheelbase=%.1f Grounded=%d AvgAbsLat=%.2f AvgAbsLong=%.2f AvgFrictionInput=%.3f AvgLongitudinalScale=%.3f ForwardAccel=%.1f SideAccel=%.1f AppliedForwardAccel=%.1f AppliedSideAccel=%.1f BasisForwardRate=%.1f TotalForwardRateNow=%.1f TotalForce=%s YawTorque=%.1f YawRate=%.3f Radius=%.1f"),
			*GetOwner()->GetName(), *GetRole(), NumFrame(), GetPhysForwardSpeed(), GroundSpeed, SideSpeed, Accel, AccelPerWheel, GetPhysSteeringInput(), SteerAngle, HandbrakeFrictionValue, DebugSteeringRearReleaseScale, TargetRadius, Wheelbase, DebugDriveWheelCount,
			DebugDriveAbsLatSpeedSum / DebugDriveWheelCount, DebugDriveAbsLongSpeedSum / DebugDriveWheelCount,
			DebugDriveFrictionInputSum / DebugDriveWheelCount, DebugDriveLongitudinalScaleSum / DebugDriveWheelCount,
			ForwardAccel, SideAccel, AppliedForwardAccel, AppliedSideAccel, BasisForwardRate, TotalForwardRateNow, *DebugDriveTotalForce.ToString(), DebugDriveYawTorque, YawRate, Radius);
	}
}
float USpeedWheeledComponent::ComputeThrottleAccel() const
{
	return ComputeAccel(GetPhysThrottleInput(), true);
}

float USpeedWheeledComponent::ComputeBrakeAccel() const
{
	return ComputeAccel(GetPhysBrakeInput(), false);
}

float USpeedWheeledComponent::ComputeDriveAccel() const
{
	const float signedThrottle = FMath::Clamp(GetPhysThrottleInput() - GetPhysBrakeInput(), -1.0f, 1.0f);
	return ComputeAccelFromSignedThrottle(signedThrottle);
}

float USpeedWheeledComponent::ComputeAccel(const float& InputValue, bool wantToMoveForward) const
{
	const float signedThrottle = wantToMoveForward ? InputValue : -InputValue;
	return ComputeAccelFromSignedThrottle(FMath::Clamp(signedThrottle, -1.0f, 1.0f));
}

float USpeedWheeledComponent::ComputeAccelFromSignedThrottle(float SignedThrottle) const
{
	const uint8 nbWheelsOnGround = NumWheelsOnGround();
	const float groundRatio = static_cast<float>(nbWheelsOnGround) / 4.0f;
	const float airRatio = 1.0f - groundRatio;
	const float forwardSpeed = GetPhysForwardSpeed();
	const float absForwardSpeed = FMath::Abs(forwardSpeed);
	const float absThrottle = FMath::Abs(SignedThrottle);

	float engineThrottle = SignedThrottle;
	float realBrake = 0.0f;

	// The raw handbrake request selects drive behavior independently of its
	// smoothed tire-friction state. In particular, chassis rotation can make
	// forward speed oppose the throttle without requesting the service brake.
	const bool bRetainHandbrakeThrottle = bUseWheelFrameLateralFriction
		&& !bUseLegacySteeringVelocityState
		&& IsHandbrakingForWheelFriction()
		&& CVarIAmSpeedWheelFrameHandbrakeDriveModel.GetValueOnAnyThread() != 0;

	if (!bRetainHandbrakeThrottle && absThrottle >= ThrottleDeadzone)
	{
		if (absForwardSpeed > StoppingForwardSpeed && FMath::Sign(SignedThrottle) != FMath::Sign(forwardSpeed))
		{
			realBrake = 1.0f;
			if (absForwardSpeed > BrakingNoThrottleSpeedThreshold)
			{
				engineThrottle = 0.0f;
			}
		}
	}
	else if (!bRetainHandbrakeThrottle)
	{
		engineThrottle = 0.0f;
		realBrake = CoastingBrakeFactor;
	}

	float driveSpeedScale = EvaluateLinearFloatCurve(
		DriveSpeedAccelScaleCurve,
		absForwardSpeed,
		FMath::Clamp(1.0f - absForwardSpeed / FMath::Max(MaxThrottleSpeed, 1.0f), 0.0f, 1.0f));

	if (nbWheelsOnGround < 3)
	{
		driveSpeedScale *= 0.25f;
	}

	float groundEngineAccel = engineThrottle * ThrottleAccel * driveSpeedScale * groundRatio;
	const float HandbrakeDriveScaleCVar = CVarIAmSpeedWheelFrameHandbrakeDriveForceScale.GetValueOnAnyThread();
	const float HandbrakeDriveScale = FMath::IsFinite(HandbrakeDriveScaleCVar) && HandbrakeDriveScaleCVar < 0.0f
		? WheelFrameHandbrakeDriveForceScale : HandbrakeDriveScaleCVar;
	if (bRetainHandbrakeThrottle && FMath::IsFinite(HandbrakeDriveScale) && HandbrakeDriveScale >= 0.0f)
	{
		const float EffectiveScale = CVarIAmSpeedWheelFrameHandbrakeDriveForceBlendModel.GetValueOnAnyThread() != 0
			? HandbrakeDriveScale
			: FMath::Lerp(1.0f, HandbrakeDriveScale, WheelFrameHandbrakeValue);
		groundEngineAccel *= EffectiveScale;
	}
	float groundBrakeAccel = 0.0f;
	if (realBrake > 0.0f && absForwardSpeed > KINDA_SMALL_NUMBER)
	{
		groundBrakeAccel = -FMath::Sign(forwardSpeed) * realBrake * BrakeAccel * groundRatio;
	}

	const float airAccel = engineThrottle >= 0.0f ?
		engineThrottle * AirForwardThrottle * airRatio :
		engineThrottle * AirBackwardThrottle * airRatio;

	return groundEngineAccel + groundBrakeAccel + airAccel;
}
void USpeedWheeledComponent::HandleTimers()
{
	HandleWheelTimers();
}

void USpeedWheeledComponent::HandleCountdownTimer()
{
	if (!CanMove() && CountdownHasStarted())
	{
		WheeledPhysicsState.nbFramesbeforeCanMove--;
		if (CanMove())
		{
			WheeledPhysicsState.bStartCountdown = false;
			SinceCanMoveFrame = NumFrame();
			bSimTimelineWasCanMove = true;
			bSimTimelineHasGroundState = true;
			bSimTimelineWasGrounded = IsOnTheGround();
			// Preserve the historical air-side spring reset for every countdown
			// release. A proven stationary support may replace it with contact
			// geometry in UpdateFrameState before forces are evaluated.
			ResetWheelTransientStateForCurrentPose(false);
			UnFreezeMovement();
			UE_LOG(SpeedPhysicsLog, Log, TEXT("[%s(%s)][CAN MOVE] At Frame = %d, Kinematics: %s"),
				*GetOwner()->GetName(), *GetRole(), NumFrame(), *BasePhysicsState.Kinematic.ToString());
		}
	}
}

void USpeedWheeledComponent::HandleWheelTimers()
{
	for (auto& wheel : WheelSubBodies)
	{
		wheel->HandleTimers();
	}
}

void USpeedWheeledComponent::HandleSteering(const float& delta)
{
	const float steeringInput = GetPhysSteeringInput(); // [-1,1]
	const float forwardVelocity = GetPhysForwardSpeed();

	// Wheel-frame friction owns steering in the RocketSim-like model. Do not let the legacy velocity controller inject a second yaw response.
	if (bUseWheelFrameLateralFriction && !bUseLegacySteeringVelocityState)
	{
		WheeledPhysicsState.AllowedSideVelocity = FVector::ZeroVector;
		WheeledPhysicsState.AllowedAngularVelocity = FVector::ZeroVector;
		return;
	}

	if (NoWheelOnGround())
	{
		WheeledPhysicsState.AllowedSideVelocity = FVector::ZeroVector;
		WheeledPhysicsState.AllowedAngularVelocity = FVector::ZeroVector;
		return;
	}

	// Reset accumulators when going straight or very slow
	if (MustReduceAllowedVelocityForSteering())
	{
		const float ReleaseInterpSpeed = FMath::Max(0.01f, CVarSkyLeagueSteeringReleaseInterpSpeed.GetValueOnAnyThread());
		WheeledPhysicsState.AllowedSideVelocity = FMath::VInterpTo(
			WheeledPhysicsState.AllowedSideVelocity, FVector::ZeroVector, delta, ReleaseInterpSpeed
		);
		WheeledPhysicsState.AllowedAngularVelocity = FMath::VInterpTo(
			WheeledPhysicsState.AllowedAngularVelocity, FVector::ZeroVector, delta, ReleaseInterpSpeed
		);
		return;
	}
	if (NoSteeringAllowed())
	{
		return;
	}
	/*UE_LOG(SpeedPhysicsLog, Log,
		TEXT("[%s(%s)][Steering] NumFrame=%d SteeringInput=%.2f"), *GetOwner()->GetName(), *GetRole(),
		NumFrame(), steeringInput);*/

	// Ground normal coming from wheels
	const FVector UpVector = GetNormalFromWheels();
	const float upDot = UpVector.Z;               // =1 ground, =0 wall
	const float incline = 1.f - upDot;            // =0 ground, =1 wall (good smooth parameter)

	// -------------------------------------
	// Build ground tangent basis (fallback)
	// -------------------------------------
	FVector FwdGround = GetPhysForwardVector()
		- FVector::DotProduct(GetPhysForwardVector(), UpVector) * UpVector;
	FwdGround.Normalize();

	FVector RightGround = FVector::CrossProduct(UpVector, FwdGround);
	RightGround.Normalize();

	// -------------------------------------
	// Desired turning radius
	// -------------------------------------
	const float speed = FMath::Abs(forwardVelocity);
	const float desiredRadius = ComputeSteeringRadius(forwardVelocity, FMath::Abs(steeringInput));

	// Wall radius boost (+20% on full wall)
	const float wallRadiusBoost = 0.20f;
	const float radiusBoost = 1.f; // +wallRadiusBoost * incline;
	const float desiredRadiusWall = desiredRadius * radiusBoost;

	// Target yaw-rate (physics)
	const float SteeringYawScale = FMath::Clamp(CVarSkyLeagueSteeringYawScale.GetValueOnAnyThread(), 0.1f, 2.0f);
	const float absTargetYawRate = SteeringYawScale * speed / desiredRadiusWall; // rad/s
	const float targetYaw = ComputeSteeringTargetYawRate(steeringInput, forwardVelocity, absTargetYawRate);
	FVector TargetAngularVelocity = targetYaw * UpVector;

	// -------------------------------------
	// Side slip target
	// -------------------------------------
	const float steeringAbs = FMath::Abs(steeringInput);
	float speedNorm = FMath::Clamp(FMath::Abs(forwardVelocity) / 2300.f, 0.f, 1.f);

	float minSlipRatio = 0.05f;        // low-speed drift
	float maxSlipHighSpeed = 0.10f;    // high-speed drift

	float slipRatio = FMath::Lerp(minSlipRatio, maxSlipHighSpeed, speedNorm * steeringAbs);
	const float sideSpeedTarget = slipRatio * FMath::Abs(forwardVelocity);

	const float steerGain = 1.0f;

	// Wheel force distribution
	const float frontRatio = 0.40f;
	const float rearRatio = 0.10f;

	const float vehicleMass = Mass;
	const float gravity = GravityZ;

	// -------------------------------------
	// Save current accelerations
	// -------------------------------------
	FVector oldAccel = GetPhysAcceleration();
	FVector oldAngAccel = GetPhysAngularAcceleration();

	// -------------------------------------
	// Wheel-by-wheel steering force
	// -------------------------------------
	if (bUseExplicitSteeringForce)
	{
	for (int i = 0; i < 4; i++)
	{
		auto& W = WheelSubBodies[i];
		if (!W->IsOnGround())
			continue;

		const FVector SurfaceNormal = W->GetHitContactNormal();

		// Compute forward projected onto the surface plane (required for walls)
		FVector ForwardProjected =
			GetPhysForwardVector() -
			FVector::DotProduct(GetPhysForwardVector(), SurfaceNormal) * SurfaceNormal;
		ForwardProjected.Normalize();

		// True lateral axis tangent to the surface (ground or wall)
		FVector Right = FVector::CrossProduct(SurfaceNormal, ForwardProjected).GetSafeNormal();

		// Grip scaling: ground -> wall
		float inclineSmooth = FMath::Clamp(incline * 1.5f, 0.f, 1.f);
		float gripSpeedBoost = 1.0f + 1.0f * speedNorm;

		float gripGround = 1.0f * gripSpeedBoost;
		float gripWall = 0.8 * gripGround;       // slightly reduced grip on wall

		// float gripScale = FMath::Lerp(gripGround, gripWall, inclineSmooth);
		float gripScale = gripGround;

		// Normal force proportional to UpVector alignment
		float NormalForce = vehicleMass * FMath::Abs(gravity); // *upDot;
		if (NormalForce < 1.f)
			NormalForce = 1.f;

		const float ratio = (i < 2) ? frontRatio : rearRatio;

		// Ideal turning force
		FVector idealForce = ComputeTurningForce(steeringInput, upDot, forwardVelocity, desiredRadiusWall, Right);
		idealForce *= ratio;

		// Clamp against surface grip
		float maxLat = gripScale * NormalForce;
		float latMag = idealForce.Size();
		if (latMag > maxLat)
		{
			idealForce *= (maxLat / latMag);
			latMag = maxLat;
		}

		// Apply force
		AddPhysForceAtPoint(idealForce, W->SteeringPos());

#if !(UE_BUILD_SHIPPING)
		/*UE_LOG(SpeedPhysicsLog, Log,
			TEXT("Wheel[%d] idealForce=%s"), // Right.idealForce=%.2f"),
			W->Idx(),
			*idealForce.ToString());*/
			// FVector::DotProduct(Right, idealForce));
#endif
	}
	}
	if (!bUseLegacySteeringVelocityState)
	{
#if !(UE_BUILD_SHIPPING)
		if (CVarIAmSpeedDebugSteering.GetValueOnAnyThread() != 0)
		{
			FVector up = GetPhysUpVector();
			float yawRate = FVector::DotProduct(GetPhysAngularVelocity(), up);
			if (FMath::Abs(yawRate) > KINDA_SMALL_NUMBER)
			{
				float radius = speed / FMath::Abs(yawRate);
				UE_LOG(SpeedPhysicsLog, Log,
					TEXT("[%s(%s)][Steering] NumFrame=%d, ForwardSpeed=%.1f cm/s, upDot=%.2f, SteeringInput=%.2f, YawRate=%.3f rad/s, AllowedSideSpeed=%f, AllowedYaw=%f, Actual Radius=%.1f cm, Desired Radius=%.1f cm"),
					*GetOwner()->GetName(), *GetRole(), NumFrame(), forwardVelocity, upDot, steeringInput, yawRate,
					0.0f, 0.0f, radius, desiredRadiusWall);
			}
		}
#endif
		return;
	}
	// -------------------------------------
	// Update AllowedSideVelocity / Angular
	// -------------------------------------
	FVector newAccel = GetPhysAcceleration();
	FVector deltaAccel = newAccel - oldAccel;
	WheeledPhysicsState.AllowedSideVelocity += deltaAccel * delta * steerGain;

	const float SteeringTimeConstant = FMath::Clamp(CVarSkyLeagueSteeringTimeConstant.GetValueOnAnyThread(), 0.005f, 0.25f);
	const float alpha = 1.f - FMath::Exp(-delta / SteeringTimeConstant);
	WheeledPhysicsState.AllowedAngularVelocity = FMath::Lerp(WheeledPhysicsState.AllowedAngularVelocity, TargetAngularVelocity, alpha);

	// -------------------------------------
	// Clamp AllowedSideVelocity (surface tangent, not ground frame)
	// -------------------------------------
	FVector RightSurface = RightGround; // fallback for ground

	// On walls, rebuild a correct tangent axis
	if (incline > 0.05f)
	{
		FVector FwdProj = GetPhysForwardVector()
			- FVector::DotProduct(GetPhysForwardVector(), UpVector) * UpVector;
		FwdProj.Normalize();
		RightSurface = FVector::CrossProduct(UpVector, FwdProj).GetSafeNormal();
	}

	float allowedSideScalar = FVector::DotProduct(WheeledPhysicsState.AllowedSideVelocity, RightSurface);
	float sideSign = FMath::Sign(allowedSideScalar);
	float allowedSideAbs = FMath::Min(FMath::Abs(allowedSideScalar), sideSpeedTarget);
	float clampedSide = sideSign * allowedSideAbs;

	WheeledPhysicsState.AllowedSideVelocity += (clampedSide - allowedSideScalar) * RightSurface;

	// -------------------------------------
	// Clamp AllowedAngularVelocity (yaw)
	// -------------------------------------
	float allowedYaw = FVector::DotProduct(WheeledPhysicsState.AllowedAngularVelocity, UpVector);
	float yawSign = FMath::Sign(allowedYaw);
	float allowedYawAbs = FMath::Min(FMath::Abs(allowedYaw), GetSteeringAllowedYawClamp(absTargetYawRate));
	float clampedYaw = yawSign * allowedYawAbs;

	WheeledPhysicsState.AllowedAngularVelocity += (clampedYaw - allowedYaw) * UpVector;

	// Override yaw angular velocity along Up
	{
		FVector currentAngVel = GetPhysAngularVelocity();
		FVector correctedAngVel = WheeledPhysicsState.AllowedAngularVelocity - FVector::DotProduct(currentAngVel, UpVector) * UpVector;
		const float YawCorrectionTimeConstant = GetSteeringYawCorrectionTimeConstant();
		if (YawCorrectionTimeConstant > KINDA_SMALL_NUMBER)
		{
			const float Alpha = 1.0f - FMath::Exp(-delta / YawCorrectionTimeConstant);
			correctedAngVel *= Alpha;
		}
		FVector torqueToAdd = correctedAngVel / delta;
		AddPhysAngularAcceleration(torqueToAdd);
	}


#if !(UE_BUILD_SHIPPING)
	if (CVarIAmSpeedDebugSteering.GetValueOnAnyThread() != 0)
	{
		FVector up = GetPhysUpVector();
		float yawRate = FVector::DotProduct(GetPhysAngularVelocity(), up); // rad/s
		if (FMath::Abs(yawRate) > KINDA_SMALL_NUMBER)
		{
			float radius = speed / FMath::Abs(yawRate);
			// UE_LOG(SpeedPhysicsLog, Log, TEXT("AllowedYaw=%.3f | RealYaw=%.3f | TargetYaw=%.3f"), allowedYaw, yawRate, targetYaw);
			UE_LOG(SpeedPhysicsLog, Log,
				TEXT("[%s(%s)][Steering] NumFrame=%d, ForwardSpeed=%.1f cm/s, upDot=%.2f, SteeringInput=%.2f, YawRate=%.3f rad/s, AllowedSideSpeed=%f, AllowedYaw=%f, Actual Radius=%.1f cm, Desired Radius=%.1f cm"),
				*GetOwner()->GetName(), *GetRole(), NumFrame(), forwardVelocity, upDot, steeringInput, yawRate,
				FVector::DotProduct(WheeledPhysicsState.AllowedSideVelocity, RightSurface),
				allowedYaw, radius, desiredRadiusWall);
		}
	}
#endif
}

bool USpeedWheeledComponent::DisableSuspensionThisFrame() const
{
	return false;
}

float USpeedWheeledComponent::GetWheelContactNormalVelocityTimeConstant() const
{
	const float DiagnosticOverride = GetWheelContactNormalVelocityTimeConstantOverride();
	return DiagnosticOverride >= 0.0f
		? DiagnosticOverride
		: FMath::Max(WheelContactNormalVelocityTimeConstant, 1e-6f);
}

bool USpeedWheeledComponent::NoSteeringAllowed() const
{
	const float MinForwardSpeed = FMath::Max(0.0f, CVarSkyLeagueSteeringMinForwardSpeed.GetValueOnAnyThread());
	return FMath::Abs(GetPhysForwardSpeed()) < MinForwardSpeed || FMath::IsNearlyZero(GetPhysSteeringInput());
}

bool USpeedWheeledComponent::MustReduceAllowedVelocityForSteering() const
{
	const float MinForwardSpeed = FMath::Max(0.0f, CVarSkyLeagueSteeringMinForwardSpeed.GetValueOnAnyThread());
	return FMath::Abs(GetPhysForwardSpeed()) < MinForwardSpeed || FMath::IsNearlyZero(GetPhysSteeringInput());
}

float USpeedWheeledComponent::GetSteeringYawCorrectionTimeConstant() const
{
	return 0.0f;
}

float USpeedWheeledComponent::ComputeSteeringTargetYawRate(float InSteeringInput, float InForwardVelocity, float InAbsTargetYawRate) const
{
	return FMath::Sign(InSteeringInput) * FMath::Sign(InForwardVelocity) * InAbsTargetYawRate;
}

float USpeedWheeledComponent::GetSteeringAllowedYawClamp(float InAbsTargetYawRate) const
{
	return InAbsTargetYawRate;
}

float USpeedWheeledComponent::ComputeSteeringRadius(const float& ForwardVelocity, const float& AbsSteeringInput) const
{
	const float MinRadius = 2100.f; // cm, at low speed
	const float MaxRadius = 6000.f; // cm, at high speed
	const float SpeedForMinRadius = 500.f; // cm/s
	const float SpeedForMaxRadius = 2000.f; // cm/s
	const float absForwardSpeed = FMath::Abs(ForwardVelocity);
	const float speedFactor = FMath::Clamp((absForwardSpeed - SpeedForMinRadius) / (SpeedForMaxRadius - SpeedForMinRadius), 0.f, 1.f);
	const float baseRadius = FMath::Lerp(MinRadius, MaxRadius, speedFactor);

	const float fullSteerRadius = baseRadius / 3.f;
	const float input = FMath::Clamp(AbsSteeringInput, 0.f, 1.f);
	if (input <= KINDA_SMALL_NUMBER)
	{
		return BIG_NUMBER;
	}

	const float maxSteerAngle = EvaluateLinearFloatCurve(SteerAngleFromSpeedCurve, absForwardSpeed, 0.1f);
	const float fullSteerTan = FMath::Tan(maxSteerAngle);
	if (FMath::Abs(fullSteerTan) <= KINDA_SMALL_NUMBER)
	{
		return fullSteerRadius / input;
	}

	const float steerRatio = FMath::Clamp(FMath::Tan(maxSteerAngle * input) / fullSteerTan, KINDA_SMALL_NUMBER, 1.f);
	return fullSteerRadius / steerRatio;
}
FVector USpeedWheeledComponent::ComputeTurningForce(const float& SteeringInput_, const float& UpDot, const float& ForwardVelocity, const float& DesiredRadius, const FVector& WheelRight) const
{
	// 1) If no speed -> no steering force
	const float MinForwardSpeed = FMath::Max(0.0f, CVarSkyLeagueSteeringMinForwardSpeed.GetValueOnAnyThread());
	if (FMath::Abs(ForwardVelocity) < MinForwardSpeed)
		return FVector::ZeroVector;

	// 2) Determine turn direction
	float turnSign = FMath::Sign(SteeringInput_) * FMath::Sign(ForwardVelocity);
	// 3) Required centripetal force magnitude
	float v = ForwardVelocity;
	float F = (Mass * v * v) / FMath::Max(DesiredRadius, 10.f);

	// 4) Ensure purely lateral direction
	FVector force = WheelRight * (turnSign * F);

	return force;
}


// ================== NETWORK CORRECTION ==================

void USpeedWheeledComponent::TagStateHistoryProxyRole()
{
	if (HasAuthority() || !SNetworkPhysicsComponent || !WheeledNetworkPhysicsComponent)
		return;

	const TSharedPtr<Chaos::FBaseRewindHistory>& History = SNetworkPhysicsComponent->GetStateHistory_Internal();
	const TSharedPtr<Chaos::FBaseRewindHistory>& WheeledHistory = WheeledNetworkPhysicsComponent->GetStateHistory_Internal();
	if (!History.IsValid() || !WheeledHistory.IsValid())
		return;

	auto* SpeedHistory = static_cast<Chaos::TDataRewindHistory<FNetworkBaseSpeedState>*>(History.Get());
	auto* WheeledSpeedHistory = static_cast<Chaos::TDataRewindHistory<FNetworkWheeledSpeedState>*>(WheeledHistory.Get());
	if (!SpeedHistory || !WheeledSpeedHistory)
		return;

	const bool bAuto = IsOwningClient();
	const int32 Latest = FMath::Min(SpeedHistory->GetLatestFrame(), WheeledSpeedHistory->GetLatestFrame());
	const int32 Start = FMath::Max(0, Latest - 500);

	for (int32 f = Start; f <= Latest; ++f)
	{
		if (!SpeedHistory->EvalData(f))
			continue;
		SpeedHistory->GetCurrentData().bIsAutonomousProxy = bAuto;
		if (!WheeledSpeedHistory->EvalData(f))
			continue;
		WheeledSpeedHistory->GetCurrentData().bIsAutonomousProxy = bAuto;
	}
}


void USpeedWheeledComponent::ApplyNetworkCorrection(const float& DeltaSeconds)
{
	if (HasAuthority() || !SNetworkPhysicsComponent || !WheeledNetworkPhysicsComponent)
	{
		return;
	}

	const TSharedPtr<Chaos::FBaseRewindHistory>& History = SNetworkPhysicsComponent->GetStateHistory_Internal();
	const TSharedPtr<Chaos::FBaseRewindHistory>& WheeledHistory = WheeledNetworkPhysicsComponent->GetStateHistory_Internal();
	if (!History.IsValid() || !WheeledHistory.IsValid())
		return;

	auto* SpeedHistory = static_cast<Chaos::TDataRewindHistory<FNetworkBaseSpeedState>*>(History.Get());
	auto* WheeledSpeedHistory = static_cast<Chaos::TDataRewindHistory<FNetworkWheeledSpeedState>*>(WheeledHistory.Get());
	if (!SpeedHistory || !WheeledSpeedHistory)
		return;

	const int32 CurrentFrame = GetCurrentFrame();
	// ----------------------------
	// Find last server state
	// ----------------------------
	const FNetworkBaseSpeedState* LastServerState = nullptr;
	for (int32 f = CurrentFrame; f >= 0; --f)
	{
		if (!SpeedHistory->EvalData(f))
			continue;

		const FNetworkBaseSpeedState& S = SpeedHistory->GetCurrentData();
		if (S.bReceivedData)
		{
			LastServerState = &S;
			break;
		}
	}

	if (!LastServerState)
		return;

	const FNetworkBaseSpeedState& Target = *LastServerState;
	const auto ResolveSourceFrame = [this](const int32 OffsetSourceLocalFrame, const int32 SourceFramesSinceCanMove)
	{
		if (SourceFramesSinceCanMove != INDEX_NONE)
		{
			if (SinceCanMoveFrame != INDEX_NONE)
			{
				return SinceCanMoveFrame + SourceFramesSinceCanMove;
			}
		}

		return OffsetSourceLocalFrame;
	};
	const int32 TargetSourceLocalFrame = ResolveSourceFrame(Target.GetSourceLocalFrame(), Target.SourceFramesSinceCanMove);
	if (TargetSourceLocalFrame < 0 || TargetSourceLocalFrame > CurrentFrame)
	{
		return;
	}

	const bool bNewTarget = (Target.ServerFrame != NetCorr_LastServerFrame)
		|| (TargetSourceLocalFrame != NetCorr_LastLocalFrame);

	if (bNewTarget)
	{
		NetCorr_LastServerFrame = Target.ServerFrame;
		NetCorr_LastLocalFrame = TargetSourceLocalFrame;
		NetCorrTickCount = 0;
		NetCorr_BaseNumPredictedFrames = FMath::Max(1, CurrentFrame - TargetSourceLocalFrame);
	}
	else
	{
		NetCorrTickCount++;
	}
	const int32 FramesToCorrect = FMath::Clamp(NetCorr_BaseNumPredictedFrames, 1, 64);

	const int32 CurrentWheeledFrame = WheeledSpeedHistory->GetLatestFrame();
	// ----------------------------
	// Find last server state
	// ----------------------------
	const FNetworkWheeledSpeedState* LastWheeledServerState = nullptr;
	for (int32 f = CurrentFrame; f >= 0; --f)
	{
		if (!WheeledSpeedHistory->EvalData(f))
			continue;

		const FNetworkWheeledSpeedState& S = WheeledSpeedHistory->GetCurrentData();
		if (S.bReceivedData)
		{
			LastWheeledServerState = &S;
			break;
		}
	}

	if (!LastWheeledServerState)
		return;

	const FNetworkWheeledSpeedState& WheeledTarget = *LastWheeledServerState;
	const int32 WheeledSourceLocalFrame = ResolveSourceFrame(WheeledTarget.GetSourceLocalFrame(), WheeledTarget.SourceFramesSinceCanMove);
	if (WheeledSourceLocalFrame < 0 || WheeledSourceLocalFrame > CurrentFrame)
	{
		return;
	}

	// ----------------------------
	// Find corresponding predicted state
	// ----------------------------

	// Last Client Frame received from Server
	const int32 LocalFrame = TargetSourceLocalFrame;
	FBasePhysicsState PastPredictedState;
	if (!GetBaseState(LocalFrame, PastPredictedState))
		return;

	FWheeledPhysicsState PastPredictedWheeledState;
	if (!GetWheeledState(WheeledSourceLocalFrame, PastPredictedWheeledState))
		return;

	const int32 NumPredictedFrames = CurrentFrame - LocalFrame - NetCorrTickCount;
	const int32 WheeledNumPredictedFrames = CurrentFrame - WheeledSourceLocalFrame - NetCorrTickCount;
	if (NetCorrTickCount >= FramesToCorrect || NumPredictedFrames <= 0)
		return;

	// Correct isFrozen state immediately if mismatch, to avoid diverging too much (e.g. if we are frozen but server says we should be moving, or vice versa)
	if (Target.BaseState.bIsFrozen != PastPredictedState.bIsFrozen)
	{
		SetIsFrozen(Target.BaseState.bIsFrozen);
	}

	// check coutdown mismatch
	if (bNewTarget && (WheeledTarget.WheeledState.bStartCountdown != PastPredictedWheeledState.bStartCountdown))
	{
		UE_LOG(WheelNetcodeLog, Verbose, TEXT("[%s(%s)][COUNTDOWN MISMATCH] Countdown mismatch: Target=%d, PastPred=%d, NbFramesBeforeCanMove=%d, NumPredictedFrames=%d"), *GetOwner()->GetName(), *GetRole(),
			WheeledTarget.WheeledState.bStartCountdown, PastPredictedWheeledState.bStartCountdown, WheeledPhysicsState.nbFramesbeforeCanMove, NumPredictedFrames);
		WheeledPhysicsState.bStartCountdown = WheeledTarget.WheeledState.bStartCountdown;
	}
	/*else
	{
		UE_LOG(WheelNetcodeLog, Log, TEXT("[CAN MOVE] No Countdown mismatch?: Target=%d, PastPred=%d"), WheeledTarget.WheeledState.bStartCountdown, PastPredictedWheeledState.bStartCountdown);
	}*/

	// check nbFramesbeforeCanMove alignment
	if (bNewTarget && (WheeledTarget.WheeledState.nbFramesbeforeCanMove != PastPredictedWheeledState.nbFramesbeforeCanMove)
		// && (WheeledPhysicsState.nbFramesbeforeCanMove > WheeledNumPredictedFrames - 1)
		// && (WheeledTarget.WheeledState.nbFramesbeforeCanMove != WheeledPhysicsState.nbFramesbeforeCanMove - NumPredictedFrames - 1)
		&& (WheeledPhysicsState.nbFramesbeforeCanMove != FMath::Max(0, int32(WheeledTarget.WheeledState.nbFramesbeforeCanMove) - WheeledNumPredictedFrames)))
	{
		if (WheeledTarget.WheeledState.nbFramesbeforeCanMove == 0 && WheeledPhysicsState.nbFramesbeforeCanMove != 0)
		{
			WheeledPhysicsState.nbFramesbeforeCanMove = 0;
			WheeledPhysicsState.bStartCountdown = false;
			ResetWheelTransientStateForCurrentPose();
			UnFreezeMovement();
#if !(UE_BUILD_SHIPPING)
			UE_LOG(WheelNetcodeLog, Warning, TEXT("[%s(%s)][LATE CAN MOVE MISMATCH] nbFramesbeforeCanMove mismatch: Target=%d, PastPred=%d"), *GetOwner()->GetName(), *GetRole(), WheeledTarget.WheeledState.nbFramesbeforeCanMove, PastPredictedWheeledState.nbFramesbeforeCanMove);
			UE_LOG(SpeedPhysicsLog, Warning, TEXT("[%s(%s)][LATE CAN MOVE] At CurrentFrame = %d, NumFrame = %d, Kinematics: %s"),
				*GetOwner()->GetName(), *GetRole(), CurrentFrame, NumFrame(), *BasePhysicsState.Kinematic.ToString());
#endif
		}
		else
		{
#if !(UE_BUILD_SHIPPING)
			UE_LOG(WheelNetcodeLog, Verbose, TEXT("[%s(%s)][CAN MOVE MISMATCH] nbFramesbeforeCanMove mismatch: Target=%d, PastPred=%d"), *GetOwner()->GetName(), *GetRole(), WheeledTarget.WheeledState.nbFramesbeforeCanMove, PastPredictedWheeledState.nbFramesbeforeCanMove);
#endif
			const bool bStartupCountdownCatchup =
				WheeledTarget.WheeledState.bStartCountdown
				&& PastPredictedWheeledState.nbFramesbeforeCanMove <= 1
				&& WheeledTarget.WheeledState.nbFramesbeforeCanMove > MinNbFramesBeforeCanMove;
			const int32 CorrectedFramesBeforeCanMove = bStartupCountdownCatchup
				? int32(WheeledTarget.WheeledState.nbFramesbeforeCanMove)
				: FMath::Max(0, int32(WheeledTarget.WheeledState.nbFramesbeforeCanMove) - WheeledNumPredictedFrames);
			WheeledPhysicsState.nbFramesbeforeCanMove = static_cast<uint16>(CorrectedFramesBeforeCanMove);
			if (!WheeledPhysicsState.bStartCountdown && WheeledPhysicsState.nbFramesbeforeCanMove == 0)
			{
				// If countdown has not started, we cannot start to move immediately
				WheeledPhysicsState.nbFramesbeforeCanMove = 1;
			}

			if (CanMove())
			{
				WheeledPhysicsState.bStartCountdown = false;
				ResetWheelTransientStateForCurrentPose();
				UnFreezeMovement();
			}
		}
	}
	else if (bNewTarget
		&& CanMove()
		&& WheeledTarget.WheeledState.nbFramesbeforeCanMove > 0
		&& WheeledTarget.WheeledState.bStartCountdown)
	{
		const int32 CorrectedFramesBeforeCanMove = FMath::Max(0, int32(WheeledTarget.WheeledState.nbFramesbeforeCanMove) - WheeledNumPredictedFrames);
		if (CorrectedFramesBeforeCanMove > 0)
		{
			WheeledPhysicsState.nbFramesbeforeCanMove = static_cast<uint16>(CorrectedFramesBeforeCanMove);
			WheeledPhysicsState.bStartCountdown = true;
			SinceCanMoveFrame = INDEX_NONE;
			FreezeMovement();
#if !(UE_BUILD_SHIPPING)
			UE_LOG(WheelNetcodeLog, Warning, TEXT("[%s(%s)][EARLY CAN MOVE MISMATCH] nbFramesbeforeCanMove mismatch: Target=%d, PastPred=%d, Corrected=%d"), *GetOwner()->GetName(), *GetRole(),
				WheeledTarget.WheeledState.nbFramesbeforeCanMove, PastPredictedWheeledState.nbFramesbeforeCanMove, WheeledPhysicsState.nbFramesbeforeCanMove);
#endif
		}
	}

	/*else
	{
		UE_LOG(WheelNetcodeLog, Log, TEXT("[CAN MOVE] No nbFramesbeforeCanMove mismatch?: Target=%d, PastPred=%d"), WheeledTarget.WheeledState.nbFramesbeforeCanMove, PastPredictedWheeledState.nbFramesbeforeCanMove);
	}*/


	// ------------------------------------------------------------
	// Build / refresh correction budget ONCE per received server target
	// ------------------------------------------------------------
	const FVector GroundN = GetNormalFromWheels();
	FVector ErrPos = Target.BaseState.Kinematic.Location - PastPredictedState.Kinematic.Location;
	FVector ErrVel = Target.BaseState.Kinematic.Velocity - PastPredictedState.Kinematic.Velocity;
	FVector ErrAngVel = Target.BaseState.Kinematic.AngularVelocity - PastPredictedState.Kinematic.AngularVelocity;
	FQuat ErrRot = PastPredictedState.Kinematic.Rotation.Inverse() * Target.BaseState.Kinematic.Rotation;
	ErrRot.Normalize();
	const float ErrRotDeg = FMath::RadiansToDegrees(ErrRot.AngularDistance(FQuat::Identity));
	if (bNewTarget)
	{
		NetCorrAccum.SourceServerFrame = Target.ServerFrame;
		NetCorrAccum.SourceLocalFrame = TargetSourceLocalFrame;

		NetCorrAccum.RemPos = (ErrPos.Size() > PosCorrDeadzone) ? ErrPos : FVector::ZeroVector;

		// delta rot : Past^-1 * Target
		NetCorrAccum.RemRot = (ErrRotDeg > RotCorrDeadzone) ? ErrRot : FQuat::Identity;
		NetCorrAccum.RemRot.Normalize();

		// vel budgets : Target - PastPred - "impulse mismatch"
		NetCorrAccum.RemVel = (ErrVel.Size() > VelCorrDeadzone) ? ErrVel : FVector::ZeroVector;
		NetCorrAccum.RemAngVel = (ErrAngVel.Size() > AngVelCorrDeadzone) ? ErrAngVel : FVector::ZeroVector;

		NetCorrAccum.bActive =
			!NetCorrAccum.RemPos.IsNearlyZero() ||
			!NetCorrAccum.RemVel.IsNearlyZero() ||
			!NetCorrAccum.RemAngVel.IsNearlyZero() ||
			NetCorrAccum.RemRot.AngularDistance(FQuat::Identity) > FMath::DegreesToRadians(RotCorrDeadzone);
	}

	if (!NetCorrAccum.bActive)
		return;

	// ------------------------------------------------------------
	// Contact mode (persistent ground) -> projection on contact plane
	// ------------------------------------------------------------
	const bool bAllWheelsContact = IsOnTheGround();
	FVector WheelN = bAllWheelsContact ? GroundN : FVector::ZeroVector;
	if (bAllWheelsContact && !WheelN.IsNearlyZero())
	{
		const float d = FVector::DotProduct(WheelN, NetCorr_LastContactN);
		if (d > 0.995f) // ~5.7 deg max
		{
			if (NetCorr_StableNFrames < 255) NetCorr_StableNFrames++;
		}
		else
		{
			NetCorr_StableNFrames = 0;
		}
		NetCorr_LastContactN = WheelN;
	}
	else
	{
		NetCorr_StableNFrames = 0;
	}

	const bool bStableContact = (NetCorr_StableNFrames > 6); // ~6 frames = 20ms @300Hz
	const bool bPersistentContact = bStableContact || (IsOnTheGround() && (WheeledPhysicsState.FramesSinceLastImpact > NumPredictedFrames));
	const FVector ContactN = bPersistentContact ? NetCorr_LastContactN : FVector::ZeroVector;
	const bool bHasN = bPersistentContact && !ContactN.IsNearlyZero(1e-3f);

	// ------------------------------------------------------------
	// Exponential drain at 300 Hz
	// ------------------------------------------------------------
	// tune this
	const float TauPos = IsOwningClient() ? 0.18f : 0.10f;  // s
	const float TauVel = IsOwningClient() ? 0.12f : 0.09f;  // s
	const float TauW = IsOwningClient() ? 0.14f : 0.10f;  // s
	const float TauRot = IsOwningClient() ? 0.18f : 0.12f;  // s

	const float aX = FNetCorrAccum::AlphaFromTau(DeltaSeconds, TauPos);
	const float aV = FNetCorrAccum::AlphaFromTau(DeltaSeconds, TauVel);
	const float aW = FNetCorrAccum::AlphaFromTau(DeltaSeconds, TauW);
	const float aR = FNetCorrAccum::AlphaFromTau(DeltaSeconds, TauRot);

	// ----------------------------
	// Position drain (+ clamp)
	// ----------------------------
	FVector dX = NetCorrAccum.RemPos * aX;
	constexpr float MaxPosCorrPerSec = 600.f; // cm/s
	dX = dX.GetClampedToMaxSize(MaxPosCorrPerSec * DeltaSeconds);
	dX = FNetCorrAccum::RejectNormal(dX, GroundN);

	// ----------------------------
	// Velocity drain (+ clamp)
	// ----------------------------
	FVector dV = NetCorrAccum.RemVel * aV;
	constexpr float MaxVelCorrPerSec = 3600.f; // cm/s^2
	dV = dV.GetClampedToMaxSize(MaxVelCorrPerSec * DeltaSeconds);
	// all wheel on ground -> reject correction along the ground normal
	if (bStableContact)
	{
		dV = FNetCorrAccum::RejectNormal(dV, GroundN);
	}
	else if (OneWheelOnGround())
	{
		const FVector vN = FVector::DotProduct(dV, GroundN) * GroundN;
		const FVector vT = dV - vN;

		// keep a fraction of the normal correction
		const float KeepNormal = 0.10f; // 10% of normal allowed
		dV = vT + KeepNormal * vN;

		// Optional : clamp the normal to avoid "pops"
		const float MaxDVNormalPerTick = 15.f * DeltaSeconds; // cm/s per tick
		const float s = FVector::DotProduct(dV, GroundN);
		dV -= (s - FMath::Clamp(s, -MaxDVNormalPerTick, +MaxDVNormalPerTick)) * GroundN;
	}

	// ----------------------------
	// Angular velocity drain (+ clamp)
	// ----------------------------
	FVector dW = NetCorrAccum.RemAngVel * aW;
	constexpr float MaxAngVelCorrPerSec = 9.f; // rad/s per sec -> rad/s per tick
	dW = dW.GetClampedToMaxSize(MaxAngVelCorrPerSec * DeltaSeconds);
	if (bStableContact)
	{
		dW = FNetCorrAccum::RejectNormal(dW, ContactN);
	}
	if (NetCorrAccum.RemAngVel.Size() <= AngVelCorrDeadzone)
	{
		dW = FVector::ZeroVector;
		NetCorrAccum.RemAngVel = FVector::ZeroVector;
	}

	// ----------------------------
	// Rotation drain (delta quat restant)
	// ----------------------------
	FQuat dR = FQuat::Identity;
	if (NetCorrAccum.RemRot.AngularDistance(FQuat::Identity) > FMath::DegreesToRadians(RotCorrDeadzone))
	{
		FVector Axis; float Angle;
		NetCorrAccum.RemRot.ToAxisAndAngle(Axis, Angle);
		if (!Axis.Normalize())
		{
			Axis = FVector::UpVector;
		}

		// if persistent contact, yaw-only around the contact normal
		if (bHasN)
		{
			const float s = FVector::DotProduct(Axis, ContactN);
			Axis = (s >= 0.f) ? ContactN : -ContactN;
		}

		const float StepAngle = Angle * aR;
		const float MaxStepAngle = FMath::DegreesToRadians(MaxRotCorrectionPerSecond) * DeltaSeconds;
		const float ClampedStepAngle = FMath::Clamp(StepAngle, -MaxStepAngle, +MaxStepAngle);

		dR = FQuat(Axis, ClampedStepAngle);
		dR.Normalize();
	}

	// ------------------------------------------------------------
	// Apply to current state
	// ------------------------------------------------------------
	// Deadzones (on the quantity applied) -> avoids micro jitter at convergence
	constexpr float PosApplyDeadzone = 0.01f;  // cm
	constexpr float VelApplyDeadzone = 0.01f;   // cm/s
	constexpr float AngVelApplyDeadzone = 0.00005f; // rad/s
	constexpr float RotApplyDeadzoneDeg = 0.001f;
	const int32 kickoff = 0;
	const bool canLog = bNewTarget && Target.ServerFrame > kickoff && CanMove();

	if (dV.Size() > VelApplyDeadzone)
	{
		AddPhysVelocity(dV);
		if (canLog)
		{
#if !(UE_BUILD_SHIPPING)
			UE_LOG(WheelNetcodeLog, Log, TEXT("[%s(%s)][CORR] ServerFrame=%d NumPredictedFrames=%d ErrVel=%.2f AppliedVelCorr=%.4fcm/s TargetVel=%fcm/s GroundN.Z=%.2f StableNFrames=%d "
				"NbWheelOnGround=%d"), *GetOwner()->GetName(), *GetRole(), Target.ServerFrame, NumPredictedFrames, NetCorrAccum.RemVel.Size(), dV.Size(),
				Target.BaseState.Kinematic.Velocity.Size(), GroundN.Z, NetCorr_StableNFrames, WheeledGameState.NbWheelsOnGround);
#endif
		}
	}
	if (dW.Size() > AngVelApplyDeadzone)
	{
		AddPhysAngularVelocity(dW);
		if (canLog)
		{
#if !(UE_BUILD_SHIPPING)
			UE_LOG(WheelNetcodeLog, Log, TEXT("[%s(%s)][CORR] ServerFrame=%d NumPredictedFrames=%d ErrAngVel=%.4frad/s AppliedAngVelCorr=%.4frad/s TargetAngVel=%.4frad/s"),
				*GetOwner()->GetName(), *GetRole(), Target.ServerFrame, NumPredictedFrames, NetCorrAccum.RemAngVel.Size(), dW.Size(),
				Target.BaseState.Kinematic.AngularVelocity.Size());
#endif
		}
	}
	if (dX.Size() > PosApplyDeadzone)
	{
		dX = AddPhysLocation(dX);
		if (canLog)
		{
#if !(UE_BUILD_SHIPPING)
			UE_LOG(WheelNetcodeLog, Log, TEXT("[%s(%s)][CORR] ServerFrame=%d NumPredictedFrames=%d ErrPos=%.2f AppliedPosCorr=%.2fcm"),
				*GetOwner()->GetName(), *GetRole(), Target.ServerFrame, NumPredictedFrames, NetCorrAccum.RemPos.Size(), dX.Size());
#endif
		}
	}

	// rotation deadzone
	{
		FVector AxisTmp; float AngleTmp;
		dR.ToAxisAndAngle(AxisTmp, AngleTmp);
		const float AngleDeg = FMath::RadiansToDegrees(FMath::Abs(AngleTmp));
		if (AngleDeg > RotApplyDeadzoneDeg)
		{
			dR = AddPhysRotation(dR);
			if (canLog)
			{
#if !(UE_BUILD_SHIPPING)
				UE_LOG(WheelNetcodeLog, Log, TEXT("[%s(%s)][CORR] ServerFrame=%d NumPredictedFrames=%d ErrRot=%.2fdeg AppliedRotCorr=%.2fdeg"),
					*GetOwner()->GetName(), *GetRole(), Target.ServerFrame, NumPredictedFrames,
					FMath::RadiansToDegrees(NetCorrAccum.RemRot.GetAngle()), FMath::RadiansToDegrees(FMath::Abs(dR.GetAngle())));
#endif
			}
		}
	}

	// ------------------------------------------------------------
	// Consume budgets
	// ------------------------------------------------------------
	NetCorrAccum.RemPos -= dX;
	NetCorrAccum.RemVel -= dV;
	NetCorrAccum.RemAngVel -= dW;

	// Remove rotation applied from the remaining delta:
	// RemRot := dR^-1 * RemRot
	NetCorrAccum.RemRot = dR.Inverse() * NetCorrAccum.RemRot;
	NetCorrAccum.RemRot.Normalize();

	// ...but when bHasN you already removed normal part via Forgive
	// => ensure RemPos doesn't reintroduce normal via float drift
	if (bHasN)
	{
		NetCorrAccum.RemPos = FNetCorrAccum::RejectNormal(NetCorrAccum.RemPos, ContactN);
	}

	// Stop condition
	const bool bDone =
		NetCorrAccum.RemPos.Size() <= PosCorrDeadzone &&
		NetCorrAccum.RemVel.Size() <= VelCorrDeadzone &&
		NetCorrAccum.RemAngVel.Size() <= AngVelCorrDeadzone &&
		NetCorrAccum.RemRot.AngularDistance(FQuat::Identity) <= FMath::DegreesToRadians(RotCorrDeadzone);

	if (bDone)
	{
		NetCorrAccum.Reset();
	}
}

void USpeedWheeledComponent::QuantizePhysicalState()
{
	// do not quantize at start
	if (!CanMove())
		return;

	// Quantize kinematic state to reduce precision errors on client and server
	QuantizeKinematicState(BasePhysicsState.Kinematic, GetKinematicStateForFrame(NumFrame() - 1).Rotation);

	// round trip on last suspension length to avoid precision drift on client and server
	for (const auto& W : WheelSubBodies)
	{
		const int32 WheelIdx = W->Idx();
		const float QuantizedDisplacement = WheeledPhysicsState.DequantizeLastSuspensionDisplacement(WheeledPhysicsState.QuantizeLastSuspensionDisplacement(WheelIdx));
		WheeledPhysicsState.SuspensionLastDisplacement[WheelIdx] = QuantizedDisplacement;
		W->SetLastDisplacement(QuantizedDisplacement);
	}
}

// ================== Initialization Methods ==================

void USpeedWheeledComponent::InitChaosVehicle()
{
	bThrottleAsBrake = true;
	bSuspensionEnabled = false;
	bWheelFrictionEnabled = false;

	// Note: for faster iteration times, the vehicle setup can be tweaked in the Blueprint instead
	// Set up the chassis
	ChassisHeight = 122.0f;
	DragCoefficient = 0.31f;

	// Setup the wheels
	bLegacyWheelFrictionPosition = true;
	bUseDriveModelLongitudinalFriction = true;

	DriveSpeedAccelScaleCurve = {
		FVector2D(0.0f, 1.0f),
		FVector2D(1400.0f, 0.1f),
		FVector2D(1410.0f, 0.0f)
	};

	SteerAngleFromSpeedCurve = {
		FVector2D(0.0f, 0.53356f),
		FVector2D(500.0f, 0.31930f),
		FVector2D(1000.0f, 0.18203f),
		FVector2D(1500.0f, 0.10570f),
		FVector2D(1750.0f, 0.08507f),
		FVector2D(3000.0f, 0.03454f)
	};
	HandbrakeSteerAngleFromSpeedCurve = {
		FVector2D(0.0f, 0.39235f),
		FVector2D(2500.0f, 0.12610f)
	};

	bUseWheelFrameLateralFriction = true;
	bUseExplicitSteeringForce = false;
	bUseLegacySteeringVelocityState = false;
	WheelFrameLateralFrictionScale = 1.0f;
	WheelFrameLateralImpulseTimeConstant = 0.037345f;
	WheelFrameSteeringRearLateralFrictionScale = 1.0f;
	WheelFrameLongitudinalScrubScale = 0.0f;
	WheelFrameSteeringCurvatureScale = 1.0f;
	WheelFrameLateralForwardLossScale = 1.0f;
	LateralForwardLossScaleCurve = {
	};
	LateralForwardLossSlipScaleCurve = {
	};
	SteeringForwardLossSpeedScaleCurve = {
	};
	LateralFrictionScaleCurve = {
		FVector2D(0.0f, 1.0f),
		FVector2D(1.0f, 0.2f)
	};
	LongitudinalFrictionScaleCurve = {
	};
	NonAcceleratingFrictionScaleCurve = {
		FVector2D(0.0f, 0.1f),
		FVector2D(0.7075f, 0.5f),
		FVector2D(1.0f, 1.0f)
	};
	HandbrakeFrontLateralFrictionFactorCurve = {
		FVector2D(0.0f, 0.1f)
	};
	HandbrakeRearLateralFrictionFactorCurve = {
		FVector2D(0.0f, 0.1f)
	};
	HandbrakeSteeringRearLateralFrictionScaleCurve = {
		FVector2D(0.0f, 1.0f)
	};
	HandbrakeSteeringRearLateralFrictionSlipScaleCurve = {
		FVector2D(0.0f, 1.0f)
	};
HandbrakeLowSlipYawCorrectionScaleCurve = {
		FVector2D(0.0f, 1.0f)
	};
	HandbrakeLongitudinalFrictionFactorCurve = {
		FVector2D(0.0f, 0.5f),
		FVector2D(1.0f, 0.9f)
	};
	WheelFrameHandbrakeEntryDuration = 0.0f;
	WheelFrameHandbrakeEntryMinSpeed = 0.0f;
	WheelFrameHandbrakeEntryFullSpeed = 1400.0f;
	WheelFrameHandbrakeEntryMinSteering = 0.8f;
	WheelFrameHandbrakeEntryRearReleaseScale = 1.0f;
	WheelFrameHandbrakeRiseRate = 5.0f;
	WheelFrameHandbrakeFallRate = 2.0f;
	HandbrakeLateralImpulseScaleCurve.Empty();
	LateralFrictionSlipThreshold = 5.0f;

	WheelSetups.SetNum(4);

	WheelSetups[0].WheelClass = UChaosVehicleWheel::StaticClass();
	WheelSetups[0].BoneName = FName("Phys_Wheel_FL");
	WheelSetups[0].AdditionalOffset = FVector(0.0f, 0.0f, 0.0f);

	WheelSetups[1].WheelClass = UChaosVehicleWheel::StaticClass();
	WheelSetups[1].BoneName = FName("Phys_Wheel_FR");
	WheelSetups[1].AdditionalOffset = FVector(0.0f, 0.0f, 0.0f);

	WheelSetups[2].WheelClass = UChaosVehicleWheel::StaticClass();
	WheelSetups[2].BoneName = FName("Phys_Wheel_BL");
	WheelSetups[2].AdditionalOffset = FVector(0.0f, 0.0f, 0.0f);

	WheelSetups[3].WheelClass = UChaosVehicleWheel::StaticClass();
	WheelSetups[3].BoneName = FName("Phys_Wheel_BR");
	WheelSetups[3].AdditionalOffset = FVector(0.0f, 0.0f, 0.0f);

	// Setup the engine
	EngineSetup.MaxTorque = 400.0f;
	EngineSetup.MaxRPM = 3875.0f;
	EngineSetup.EngineIdleRPM = 900.0f;
	EngineSetup.EngineBrakeEffect = 0.337f;
	EngineSetup.EngineRevUpMOI = 5.0f;
	EngineSetup.EngineRevDownRate = 600.0f;

	ThrottleInputRate.RiseRate = 6.0f;
	ThrottleInputRate.FallRate = 5.0f;
	ThrottleInputRate.InputCurveFunction = EInputFunctionType::LinearFunction;

	TransmissionSetup.ForwardGearRatios.SetNum(1);
	TransmissionSetup.ForwardGearRatios[0] = 1.0f;

	TransmissionSetup.ReverseGearRatios.SetNum(1);
	TransmissionSetup.ReverseGearRatios[0] = 1.0f;
	DifferentialSetup.DifferentialType = EVehicleDifferential::FrontWheelDrive;
	bMechanicalSimEnabled = false;

	// Steering parameters
	SteeringInputRate.RiseRate = 60.0f;
	SteeringInputRate.FallRate = 40.0f;
	SteeringInputRate.InputCurveFunction = EInputFunctionType::LinearFunction;
	bEnableCenterOfMassOverride = true;
	SteeringSetup.SteeringType = ESteeringType::Ackermann;
}

void USpeedWheeledComponent::InitNetwork()
{
	static const FName SpeedNetSettingsName(TEXT("PC_SpeedNetSettingsName"));
	SNetworkSettings = CreateDefaultSubobject<UNetworkPhysicsSettingsComponent, UNetworkPhysicsSettingsComponent>(SpeedNetSettingsName);
	NetDataAsset = CreateDefaultSubobject<UNetworkPhysicsSettingsDataAsset, UNetworkPhysicsSettingsDataAsset>(TEXT("SpeedSettingsDataAsset"));
	ConfigureWheeledSpeedNetworkPhysicsSettings(NetDataAsset);
	SNetworkSettings->SettingsDataAsset = NetDataAsset;
	SNetworkSettings->bAutoRegister = false;

	static const FName SpeedNetPCName(TEXT("PC_SpeedNetPCName"));
	SNetworkPhysicsComponent = CreateDefaultSubobject<USafeNetworkPhysicsComponent, USafeNetworkPhysicsComponent>(SpeedNetPCName);
	SNetworkPhysicsComponent->SetNetAddressable(); // Make DSO components net addressable
	SNetworkPhysicsComponent->SetIsReplicated(true);
	SNetworkPhysicsComponent->bAutoRegister = false;

	static const FName WheeledNetPCName(TEXT("PC_WheeledNetPCName"));
	WheeledNetworkPhysicsComponent = CreateDefaultSubobject<USafeNetworkPhysicsComponent, USafeNetworkPhysicsComponent>(WheeledNetPCName);
	WheeledNetworkPhysicsComponent->SetNetAddressable(); // Make DSO components net addressable
	WheeledNetworkPhysicsComponent->SetIsReplicated(true);
	WheeledNetworkPhysicsComponent->bAutoRegister = false;

	RecordedBaseFrames.Init(INDEX_NONE, SpeedConstants::RecordedHistorySize);
	RecordedBaseFrames.SetNum(SpeedConstants::RecordedHistorySize);
	RecordedBaseStates.SetNum(SpeedConstants::RecordedHistorySize);
	RecordedWheeledStates.SetNum(SpeedConstants::RecordedHistorySize);
}

bool USpeedWheeledComponent::TryComputeWheelFrameNormalSteeringInputFraction(float& OutFraction) const
{
	const float FullFractionCVar = CVarIAmSpeedWheelFrameNormalInputFullFraction.GetValueOnAnyThread();
	const float FullFractionOverride = FMath::IsFinite(FullFractionCVar) && FullFractionCVar < 0.0f
		? WheelFrameNormalInputFullFraction : FullFractionCVar;
	const float HalfFractionCVar = CVarIAmSpeedWheelFrameNormalHalfInputFraction.GetValueOnAnyThread();
	const float HalfFractionOverride = FMath::IsFinite(HalfFractionCVar) && HalfFractionCVar < 0.0f
		? WheelFrameNormalHalfInputFraction : HalfFractionCVar;
	const bool bUseFullFraction = FMath::IsFinite(FullFractionOverride) && FullFractionOverride >= 0.0f;
	const bool bUseHalfFraction = FMath::IsFinite(HalfFractionOverride) && HalfFractionOverride >= 0.0f;
	if (!bUseFullFraction && !bUseHalfFraction)
		return false;

	// Use the same handbrake phase as the wheel-angle law. The raw request also
	// bypasses the option before its first smoothed handbrake update.
	if (IsHandbrakingForWheelFriction() || WheelFrameHandbrakeValue > KINDA_SMALL_NUMBER)
		return false;

	const float Input = GetPhysSteeringInput();
	if (!FMath::IsFinite(Input))
		return false;
	const float A = FMath::Abs(FMath::Clamp(Input, -1.0f, 1.0f));
	if (bUseHalfFraction && A > 0.25f && A < 0.75f)
	{
		const float ReferenceHalfFraction = 0.5f * SteeringInputCalibrationScale(0.5f);
		const float HalfFraction = FMath::Clamp(HalfFractionOverride, 0.50f, 0.60f);
		const float Delta = HalfFraction - ReferenceHalfFraction;
		// The reference value falls through to the unchanged inherited expression.
		if (Delta != 0.0f)
		{
			const float Weight = 1.0f - FMath::Abs((A - 0.5f) * 4.0f);
			const float ReferenceFraction = A * SteeringInputCalibrationScale(Input);
			const float Fraction = ReferenceFraction + Delta * Weight;
			OutFraction = Input < 0.0f ? -Fraction : Fraction;
			return true;
		}
	}
	if (!bUseFullFraction || A <= 0.75f)
		return false; // Keep the inherited expression outside an admitted override.

	const float ThreeQuarterFraction = 0.75f * SteeringInputCalibrationScale(0.75f);
	const float FullFraction = FMath::Clamp(FullFractionOverride, ThreeQuarterFraction, 1.0f);
	// Interpolate commanded fraction, not scale: every admitted endpoint is
	// monotone without dividing by input and multiplying it back in each caller.
	const float Fraction = FMath::Lerp(ThreeQuarterFraction, FullFraction, (A - 0.75f) * 4.0f);
	OutFraction = Input < 0.0f ? -Fraction : Fraction;
	return true;
}

bool USpeedWheeledComponent::TryProjectCanonicalWheelSupportPose()
{
	if (CVarIAmSpeedWheelFrameHandbrakeSupportProjectionGuard.GetValueOnAnyThread() != 0
		&& bUseWheelFrameLateralFriction && !bUseLegacySteeringVelocityState
		&& (IsHandbrakingForWheelFriction() || WheelFrameHandbrakeValue > KINDA_SMALL_NUMBER)
		&& !CanPreserveCanonicalSupportNormalRotation())
	{
		const FVector SupportNormal = GetNormalFromWheels().GetSafeNormal();
		const double NormalSpin = FVector::DotProduct(GetPhysAngularVelocity(), SupportNormal);
		if (!SupportNormal.IsNearlyZero() && NormalSpin != 0.0)
		{
			// The support point-fix must not repeatedly erase the small yaw that
			// ordinary wheel forces just integrated. Veto this projection; do not
			// grant startup confirmation or widen any contact/pose/speed gate.
			return false;
		}
	}
	return ISpeedWheeledComponent::TryProjectCanonicalWheelSupportPose();
}

bool USpeedWheeledComponent::UsesRetainedHandbrakeDriveModel() const
{
	return bUseWheelFrameLateralFriction && !bUseLegacySteeringVelocityState
		&& IsHandbrakingForWheelFriction()
		&& CVarIAmSpeedWheelFrameHandbrakeDriveModel.GetValueOnAnyThread() != 0;
}

float USpeedWheeledComponent::ComputeFullHandbrakeGroundEngineAccel() const
{
	// The caller admits only four grounded wheels and raw retained-throttle HB.
	// Keep the accepted virtual ComputeAccel paths byte-for-byte unchanged.
	if (NumWheelsOnGround() != 4 || !UsesRetainedHandbrakeDriveModel()) return 0.0f;
	const float AbsSpeed = FMath::Abs(GetPhysForwardSpeed());
	const float DriveScale = EvaluateLinearFloatCurve(DriveSpeedAccelScaleCurve,
		AbsSpeed, FMath::Clamp(1.0f - AbsSpeed / FMath::Max(MaxThrottleSpeed, 1.0f), 0.0f, 1.0f));
	return ThrottleAccel * DriveScale;
}

void USpeedWheeledComponent::AppendReplayWheeledFields(Speed::Replay::FFieldWriter& W) const
{
    // Wheeled derives from Chaos movement, independently of USpeedMovementComponent.
    Speed::Replay::Fields::BasePhysics(W, BasePhysicsState);
    Speed::Replay::Fields::BaseGame(W, BaseGameState);
    W.Scalar(MinNbFramesBeforeCanMove);
    W.Scalar(SinceCanMoveFrame);
    Speed::Replay::Fields::WheeledGame(W, WheeledGameState);
    Speed::Replay::Fields::WheeledPhysics(W, WheeledPhysicsState);
    Speed::Replay::Fields::WheeledInput(W, WheeledPhysicalInput);
}
