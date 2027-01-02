#if WITH_DEV_AUTOMATION_TESTS
#include "BoxRestingSupport.h"
#include "Algo/Reverse.h"
#include "IAmSpeed/World/Analytic/InheritedMotionReachBounds91.h"
#include "IAmSpeed/World/Collision/PreparedNativeOwnerBindings.h"
#include "IAmSpeed/World/Simulation/FrameFloatingPointContext.h"
#include <cfenv>
#include "IAmSpeed/Components/ISpeedComponent.h"
#include "IAmSpeed/SubBodies/Configs/SubBodyConfig.h"
#include "IAmSpeed/SubBodies/Solid/BoxSubBody.h"
#include "IAmSpeed/SubBodies/Sensor/SphereSensor.h"
#include "IAmSpeed/SubBodies/Solid/SphereSubBody.h"
#include "IAmSpeed/World/Subsystem/SpeedWorldSubsystem.h"
#include "IAmSpeed/World/Simulation/CanonicalFrameContext.h"
#include "IAmSpeed/World/Simulation/CcdPoseAudit.h"
#include "IAmSpeed/World/Analytic/StaticWorldQueryAudit.h"
#include "IAmSpeed/World/Analytic/SpeedAnalyticCollisionAsset.h"
#include "IAmSpeed/World/Analytic/SpeedAnalyticSourceComponent.h"
#include "Components/BoxComponent.h"
#include "Engine/World.h"
#include "Engine/Engine.h"
#include "GameFramework/Actor.h"
#include "HAL/IConsoleManager.h"
#include "Misc/AutomationTest.h"
#include "Misc/ScopeExit.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "UObject/StrongObjectPtr.h"
#include "Math/QuatRotationTranslationMatrix.h"

namespace
{
struct FBoxLawGeometry
{
	FVector Extent = FVector(60, 40, 20);
	FVector Offset = FVector::ZeroVector;
	FVector COM = FVector::ZeroVector;
	FQuat LocalRotation = FQuat::Identity;
	float Restitution = 0;
	float Mass = 10, Friction = .5f, ImpactThreshold = 5;
	float MaxAngularSpeed = 100;
};
// The adapter owns only rigid-body state and material/geometry. Integration,
// CCD, contact impulses and frame ordering remain the production engine's.
class FBoxLawBody final : public ISpeedComponent
{
public:
	SKinematic State;
	SubBodyConfig Config;
	FVector LocalCOM = FVector::ZeroVector;
	float MaxAngularSpeed = 100;
	UBoxSubBody* Box = nullptr;
	float MaxLinearSpeed = 10000;
	TArray<USSubBody*> Bodies;
	uint32 Frame = 0;
	bool bFrozen = false;
	bool bPrescribed = false;
	bool bLateFeasibilityPass = false;
	double FloorZ = 0;
	double MinimumClearance = DBL_MAX;
	uint32 IntegrationSamples = 0;
	uint32 PassiveProjectionFailures = 0;
	FQuat PreviousRotation = FQuat::Identity;

	// Keep only the first contact interval; observers never modify body state.
	void Trace(const TCHAR* Phase)
	{
		if (Frame >= 2999)
		{
			UE_LOG(LogTemp, Display, TEXT("[BoxLawLate] phase=%s frame=%u gap=%.17g z=%.17g q=%s v=%s w=%s hit_toi=%.17g index=%d"),
				Phase, Frame, Clearance(), double(State.Location.Z), *State.Rotation.ToString(), *State.Velocity.ToString(),
				*State.AngularVelocity.ToString(), double(Box->GetHit().TOI), int32(Box->GetHit().ContactFeatureIndexThis));
		}
		if (Clearance() < 3 && TraceSamples < 32)
		{
			++TraceSamples;
			UE_LOG(LogTemp, Display, TEXT("[BoxLawTrace] phase=%s frame=%u gap=%.17g pose=%s v=%s w=%s"),
				Phase, Frame, Clearance(), *State.Location.ToString(), *State.Velocity.ToString(), *State.AngularVelocity.ToString());
		}
	}
	int32 TraceSamples = 0;
	bool bReportedNegative = false, bReportedNegativeBeyondRoundoff = false;
	void ObserveClearance(const TCHAR* Phase)
	{
		const double Gap = Clearance();
		MinimumClearance = FMath::Min(MinimumClearance, Gap);
		const double Roundoff = 64 * DBL_EPSILON * FMath::Max(1.0, State.Location.GetAbsMax() + Config.BoxExtent.GetMax());
		const bool bFirstSign = Gap < 0 && !bReportedNegative;
		const bool bFirstBeyondRoundoff = Gap < -Roundoff && !bReportedNegativeBeyondRoundoff;
		if (bFirstSign || bFirstBeyondRoundoff)
		{
			const SHitResult& Hit = Box->GetHit();
			UE_LOG(LogTemp, Display, TEXT("[BoxLawFirstNegative] phase=%s frame=%u gap=%.17g beyond_roundoff=%d z=%.17g q=%s v=%s w=%s hit_toi=%.17g feature=%d index=%d"),
				Phase, Frame, Gap, bFirstBeyondRoundoff ? 1 : 0, double(State.Location.Z), *State.Rotation.ToString(),
				*State.Velocity.ToString(), *State.AngularVelocity.ToString(), double(Hit.TOI), int32(Hit.ContactFeatureThis), int32(Hit.ContactFeatureIndexThis));
			UE_LOG(LogTemp, Display, TEXT("[BoxLawContactIdentity] other_feature=%d normal=(%.17g,%.17g,%.17g) point=(%.17g,%.17g,%.17g) source=%llu primitive=%llu variable=%d error=%.17g contact_precision=%d"),
				int32(Hit.ContactFeatureOther), double(Hit.ImpactNormal.X), double(Hit.ImpactNormal.Y), double(Hit.ImpactNormal.Z),
				double(Hit.ImpactPoint.X), double(Hit.ImpactPoint.Y), double(Hit.ImpactPoint.Z), Hit.SourceId, Hit.PrimitiveId,
				Hit.bSurfaceNormalMayVary ? 1 : 0, double(Hit.GeometricErrorBoundCm), Box->RequiresUnquantizedContactPose() ? 1 : 0);
		}
		bReportedNegative |= Gap < 0;
		bReportedNegativeBeyondRoundoff |= Gap < -Roundoff;
	}

	explicit FBoxLawBody(AActor& Actor, float Friction = 0.5f, const FBoxLawGeometry& Geometry = {})
	{
		Config.bValid = true;
		Config.bIsMainSubBody = true;
		Config.Mass = Geometry.Mass;
		Config.BoxExtent = Geometry.Extent;
		Config.LocalOffset = Geometry.Offset;
		Config.LocalRotation = Geometry.LocalRotation;
		LocalCOM = Geometry.COM;
		MaxAngularSpeed = Geometry.MaxAngularSpeed;
		Config.StaticFriction = Friction;
		Config.DynamicFriction = Friction;
		Config.Restitution = Geometry.Restitution;
		Config.ImpactThreshold = Geometry.ImpactThreshold;
		Box = NewObject<UBoxSubBody>(&Actor);
		Bodies.Add(Box);
		Box->Initialize(this);
		Actor.AddInstanceComponent(Box);
	}
	void PrepareCanonicalFrame(const FCanonicalFrameContext& Context) override
	{
		Frame = static_cast<uint32>(Context.NumFrame) + 1;
		State.Acceleration = GetNominalGravityAcceleration();
		State.AngularAcceleration = FVector::ZeroVector;
	}
	unsigned int NumFrame() const override { return Frame; }
	float GetPhysMass() const override { return Config.Mass; }
	const FVector& GetPhysCOM() const override { return State.Location; }
	const FVector& GetPhysCenterOfMassLocal() const override { return LocalCOM; }
	const TArray<USSubBody*>& GetSubBodies() const override { return Bodies; }
	TArray<USSubBody*> CreateSubBodies() override { return Bodies; }
	SubBodyConfig GetSubBodyConfig(const USSubBody&) const override { return Config; }
	bool IsFrozen() const override { return bFrozen; }
	void SetIsFrozen(bool Value) override { bFrozen = Value; }
	bool IsPrescribedMotion() const override { return bPrescribed; }
	SKinematic GetKinematicsOfSubBody(const USSubBody&, const unsigned int& AtFrame) const override
	{
		return Box->GetKinematicsFromOwnerKS(GetOriginKinematicStateForFrame(AtFrame));
	}
	const SKinematic& GetKinematicState() const override { return State; }
	const SKinematic& GetKinematicStateForFrame(const unsigned int&) const override { return State; }
	void SetKinematicState(const SKinematic& Value) override { State = Value; }
	float GetPhysMaxSpeed() const override { return MaxLinearSpeed; }
	float GetPhysMaxAngularSpeed() const override { return MaxAngularSpeed; }
	FVector GetNominalGravityAcceleration() const override { return FVector(0, 0, -650); }
	void SetIsUpsideDown(bool) override {}
	bool IsUpsideDown() const override { return false; }
	bool IsInAutoRecover() const override { return false; }
	bool IsSubBodyInAutoRecoverMode() const override { return false; }
	void RcvImpactOnSubBody(const USSubBody&, const FVector&) override { Trace(TEXT("resolved")); }
	FMatrix ComputeWorldInvInertiaTensor() const override
	{
		if (!LocalCOM.IsZero() || !Config.LocalOffset.IsZero() || Config.LocalRotation != FQuat::Identity)
			return Box->ComputeWorldInvInertiaTensor();
		// Uniform box about its central COM; no game-specific inertia or helper torque.
		const FVector E = Config.BoxExtent;
		FMatrix Inverse = FMatrix::Identity;
		Inverse.M[0][0] = 3.0 / (Config.Mass * (E.Y * E.Y + E.Z * E.Z));
		Inverse.M[1][1] = 3.0 / (Config.Mass * (E.X * E.X + E.Z * E.Z));
		Inverse.M[2][2] = 3.0 / (Config.Mass * (E.X * E.X + E.Y * E.Y));
		const FMatrix R = FQuatRotationMatrix(State.Rotation);
		return R.GetTransposed() * Inverse * R;
	}
	FMatrix ComputeWorldInvInertiaTensorOfSubBody(const USSubBody&) const override { return ComputeWorldInvInertiaTensor(); }
	double Clearance() const
	{
		double Gap = DBL_MAX;
		// Reconstruct the actual origin -> local-box transform in the same order
		// as the component scene geometry; independent corner tests then compare
		// it to the plane, not to the provider's dot-radius overlap result.
		const FVector Origin = State.Location - State.Rotation.RotateVector(LocalCOM);
		const FVector Center = Origin + State.Rotation.RotateVector(Config.LocalOffset);
		const FQuat Rotation = State.Rotation * Config.LocalRotation;
		for (int32 Corner = 0; Corner < 8; ++Corner)
		{
			const FVector E = Config.BoxExtent;
			const FVector P((Corner & 1) ? E.X : -E.X, (Corner & 2) ? E.Y : -E.Y, (Corner & 4) ? E.Z : -E.Z);
			Gap = FMath::Min(Gap, (Center + Rotation.RotateVector(P)).Z - FloorZ);
		}
		return Gap;
	}
	void PostIntegrateKinematics(const float&) override
	{
		++IntegrationSamples;
		ObserveClearance(TEXT("integrated"));
		Trace(TEXT("integrated"));
	}
	void PostPhysicsUpdatePrv(const float& Delta) override
	{
		if (HasExactStaticFaceSupport())
		{
			// Mirrors an owner's later feasibility pass. A nonpenetrating pose
			// must keep its independently published passive contact, unchanged.
			const SKinematic Before = State;
			const bool bWasPublished = Box->HasPhysicsTickGroundContact();
			Box->ProjectEstablishedStaticContact(0);
			if (!bWasPublished || !Box->HasPhysicsTickGroundContact() ||
				State.Location != Before.Location || State.Rotation != Before.Rotation ||
				State.Velocity != Before.Velocity || State.AngularVelocity != Before.AngularVelocity)
				++PassiveProjectionFailures;
		}
		else if (bLateFeasibilityPass)
		{
			// Same late feasibility boundary as a composed/wheeled owner, also
			// during partial support. It must not destroy acquisition history.
			Box->ProjectEstablishedStaticContact(Delta);
		}
		QuantizeKinematicState(State, PreviousRotation);
		PreviousRotation = State.Rotation;
		ObserveClearance(TEXT("quantized"));
		Trace(TEXT("quantized"));
	}
};
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FIAmSpeedDestroyedBodyStepTest,
	"IAmSpeed.World.DestroyedBodyStep",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FIAmSpeedDestroyedBodyStepTest::RunTest(const FString&)
{
	IConsoleVariable* Backend = IConsoleManager::Get().FindConsoleVariable(TEXT("p.IAmSpeed.StaticCollision.Backend"));
	if (!TestNotNull(TEXT("static collision backend exists"), Backend)) return false;
	const int32 OldBackend = Backend->GetInt();
	Backend->Set(2, ECVF_SetByCode);
	ON_SCOPE_EXIT { Backend->Set(OldBackend, ECVF_SetByCode); };
	const UWorld::InitializationValues WorldOptions = UWorld::InitializationValues().AllowAudioPlayback(false)
		.CreatePhysicsScene(true).RequiresHitProxies(false).CreateNavigation(false)
		.CreateAISystem(false).ShouldSimulatePhysics(false).SetTransactional(false);
	UWorld* World = UWorld::CreateWorld(EWorldType::Game, false, NAME_None, nullptr,
		true, ERHIFeatureLevel::Num, &WorldOptions);
	if (!TestNotNull(TEXT("canonical test world can be created"), World)) return false;
	GEngine->CreateNewWorldContext(EWorldType::Game).SetCurrentWorld(World);
	ON_SCOPE_EXIT { World->DestroyWorld(false); GEngine->DestroyWorldContext(World); };
	USpeedWorldSubsystem* Bridge = World->GetSubsystem<USpeedWorldSubsystem>();
	if (!TestNotNull(TEXT("canonical test world owns its runtime bridge"), Bridge)) return false;

	auto Data = MakeShared<Speed::Analytic::FAnalyticWorldData>();
	Speed::Analytic::FBoundedPlane Plane;
	Plane.SourceId = 1; Plane.SurfaceId = 2; Plane.FeatureId = 3; Plane.PrimitiveId = 4;
	Plane.HalfExtents = FVector2d(10000, 10000);
	Plane.BlockingChannels = MAX_uint64;
	Plane.bAuthorityEligible = true;
	Data->Planes.Add(Plane);
	if (!TestTrue(TEXT("finite test plane validates"), Data->FinalizeAndValidate())) return false;
	Bridge->AnalyticWorldData = Data;
	Bridge->SimulationWorld.SetStaticCollisionWorld(MakeUnique<Speed::FAnalyticStaticCollisionWorld>(*Data));
	AActor* FloorActor = World->SpawnActor<AActor>();
	UBoxComponent* Floor = NewObject<UBoxComponent>(FloorActor);
	FloorActor->AddInstanceComponent(Floor);
	Floor->SetMobility(EComponentMobility::Static);
	Floor->SetCollisionObjectType(ECC_WorldStatic);
	Floor->SetCollisionResponseToAllChannels(ECR_Block);
	Bridge->AnalyticSourceComponents.Add(1, Floor);
    // Two bodies destroyed by the game while the step runs. The sensor overlaps the box
    // at time zero and can no longer answer. The sphere is reached 1 cm later: the box is
    // the one that answers, and finds nobody. The box reaches the floor in this step.
    {
        IConsoleVariable* Skip = IConsoleManager::Get().FindConsoleVariable(TEXT("p.IAmSpeed.Collision.SkipContactsOfDestroyedBodies"));
        if (!TestNotNull(TEXT("destroyed body switch exists"), Skip)) return false;
        const int32 OldSkip = Skip->GetInt();
        ON_SCOPE_EXIT { Skip->Set(OldSkip, ECVF_SetByCode); };
        // The former selection is measured with the former iteration limit: the other rule stops the box at the floor too.
        IConsoleVariable* StopSetting = IConsoleManager::Get().FindConsoleVariable(TEXT("p.IAmSpeed.Collision.StopAtIterationLimit"));
        if (!TestNotNull(TEXT("iteration limit switch exists"), StopSetting)) return false;
        const int32 OldStop = StopSetting->GetInt();
        StopSetting->Set(0, ECVF_SetByCode);
        ON_SCOPE_EXIT { StopSetting->Set(OldStop, ECVF_SetByCode); };
        TestEqual(TEXT("destroyed bodies are skipped by default"), OldSkip, 1);
        AddExpectedError(TEXT("SpeedSolverIteration"), EAutomationExpectedErrorFlags::Contains, 0);
        for (const bool bSphere : { false, true })
        for (const int32 Value : { 0, 1 })
        {
            Skip->Set(Value, ECVF_SetByCode);
            AActor* MovingActor = World->SpawnActor<AActor>();
            AActor* GoneActor = World->SpawnActor<AActor>();
            FBoxLawBody Moving(*MovingActor), Gone(*GoneActor);
            Moving.State.Location = FVector(0, 0, Moving.Config.BoxExtent.Z + 10);
            Moving.State.Velocity = FVector(1200, 0, -4000);
            Gone.State.Location = Moving.State.Location;
            USSubBody* Destroyed = nullptr;
            if (bSphere)
            {
                Gone.Config.Radius = 30;
                Gone.State.Location = FVector(Moving.Config.BoxExtent.X + Gone.Config.Radius + 1, 0, Moving.State.Location.Z);
                USphereSubBody* Sphere = NewObject<USphereSubBody>(GoneActor);
                Sphere->SetRadiusForConfiguration(Gone.Config.Radius); Destroyed = Sphere;
            }
            else
            {
                USphereSensor* Sensor = NewObject<USphereSensor>(GoneActor);
                Sensor->SetRadius(50); Destroyed = Sensor;
            }
            Gone.Bodies = { Destroyed };
            Destroyed->Initialize(&Gone); GoneActor->AddInstanceComponent(Destroyed);
            for (FBoxLawBody* Body : { &Moving, &Gone })
            {
                Body->PreviousRotation = Body->State.Rotation; Body->UpdateSubBodiesKinematics(); Bridge->AddComponent(*Body);
            }
            ON_SCOPE_EXIT { Bridge->RemoveComponent(Moving); Bridge->RemoveComponent(Gone); MovingActor->Destroy(); GoneActor->Destroy(); };
            const FCanonicalFrameContext Context(0); Bridge->PrepareCanonicalFrame(Context);
            Destroyed->MarkAsGarbage();
            Bridge->Step(Context.PhysicalDeltaTime, Context.SimTime, 0);
            const auto& Diagnostics = Bridge->GetLastStepDiagnostics();
            AddInfo(FString::Printf(TEXT("[DestroyedBodyStep] Sphere=%d Skip=%d Limit=%d Iterations=%d Resolved=%d LowestClearance=%.17g"), bSphere ? 1 : 0, Value,
                Diagnostics.bIterationLimitReached ? 1 : 0, Diagnostics.IterationCount, Diagnostics.ResolvedEventCount, Moving.MinimumClearance));
            if (Value == 0)
            {
                TestTrue(TEXT("the old selection uses the whole iteration budget"), Diagnostics.bIterationLimitReached);
                if (!bSphere) TestEqual(TEXT("the old selection answers no contact"), Diagnostics.ResolvedEventCount, 0);
                TestTrue(TEXT("the old selection lets the box enter the floor"), Moving.MinimumClearance < -1);
            }
            else
            {
                TestFalse(TEXT("a destroyed body no longer uses the iteration budget"), Diagnostics.bIterationLimitReached);
                TestTrue(TEXT("the floor impact of the same step is still answered"), Diagnostics.ResolvedEventCount > 0);
                TestTrue(TEXT("the box does not enter the floor"), Moving.MinimumClearance > -0.01);
            }
        }
    }
    return !HasAnyErrors();
}

// A step that has used all its iterations. The former rule moves every body to the end of the step without looking
// for contacts. With the other one, each body answers one contact as before the limit, then stands still from the next one on.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FIAmSpeedIterationLimitTest,
	"IAmSpeed.World.IterationLimit",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FIAmSpeedIterationLimitTest::RunTest(const FString&)
{
	IConsoleVariable* Backend = IConsoleManager::Get().FindConsoleVariable(TEXT("p.IAmSpeed.StaticCollision.Backend"));
	IConsoleVariable* StopSetting = IConsoleManager::Get().FindConsoleVariable(TEXT("p.IAmSpeed.Collision.StopAtIterationLimit"));
	if (!TestNotNull(TEXT("static collision backend exists"), Backend) || !TestNotNull(TEXT("iteration limit switch exists"), StopSetting)) return false;
	const int32 OldBackend = Backend->GetInt(), OldStop = StopSetting->GetInt();
	TestEqual(TEXT("the former rule stays the default"), FCString::Atoi(*StopSetting->GetDefaultValue()), 0);
	Backend->Set(2, ECVF_SetByCode);
	ON_SCOPE_EXIT { Backend->Set(OldBackend, ECVF_SetByCode); StopSetting->Set(OldStop, ECVF_SetByCode); };
	const UWorld::InitializationValues WorldOptions = UWorld::InitializationValues().AllowAudioPlayback(false)
		.CreatePhysicsScene(true).RequiresHitProxies(false).CreateNavigation(false)
		.CreateAISystem(false).ShouldSimulatePhysics(false).SetTransactional(false);
	UWorld* World = UWorld::CreateWorld(EWorldType::Game, false, NAME_None, nullptr,
		true, ERHIFeatureLevel::Num, &WorldOptions);
	if (!TestNotNull(TEXT("canonical test world can be created"), World)) return false;
	GEngine->CreateNewWorldContext(EWorldType::Game).SetCurrentWorld(World);
	ON_SCOPE_EXIT { World->DestroyWorld(false); GEngine->DestroyWorldContext(World); };
	USpeedWorldSubsystem* Bridge = World->GetSubsystem<USpeedWorldSubsystem>();
	if (!TestNotNull(TEXT("canonical test world owns its runtime bridge"), Bridge)) return false;
	ON_SCOPE_EXIT { Bridge->IterationLimitForTesting = -1; };
	auto Data = MakeShared<Speed::Analytic::FAnalyticWorldData>();
	Speed::Analytic::FBoundedPlane Plane;
	Plane.SourceId = 1; Plane.SurfaceId = 2; Plane.FeatureId = 3; Plane.PrimitiveId = 4;
	Plane.HalfExtents = FVector2d(10000, 10000);
	Plane.BlockingChannels = MAX_uint64;
	Plane.bAuthorityEligible = true;
	Data->Planes.Add(Plane);
	if (!TestTrue(TEXT("finite test plane validates"), Data->FinalizeAndValidate())) return false;
	Bridge->AnalyticWorldData = Data;
	Bridge->SimulationWorld.SetStaticCollisionWorld(MakeUnique<Speed::FAnalyticStaticCollisionWorld>(*Data));
	AActor* FloorActor = World->SpawnActor<AActor>();
	UBoxComponent* Floor = NewObject<UBoxComponent>(FloorActor);
	FloorActor->AddInstanceComponent(Floor);
	Floor->SetMobility(EComponentMobility::Static);
	Floor->SetCollisionObjectType(ECC_WorldStatic);
	Floor->SetCollisionResponseToAllChannels(ECR_Block);
	Bridge->AnalyticSourceComponents.Add(1, Floor);
	AddExpectedError(TEXT("SpeedSolver"), EAutomationExpectedErrorFlags::Contains, 0);

	constexpr double Radius = 90;
	struct FPlan { bool bSphere; FVector Location, Velocity; bool bMover = false; float Restitution = 0, Mass = 10; };
	struct FScene { const TCHAR* Name; int32 Limit; TArray<FPlan> Plans; bool bStops = true, bFinalLimit = false; };
	TArray<FScene> Scenes = {
		{ TEXT("box on the floor"), 0, { { false, FVector(0, 0, 25), FVector(0, 0, -2300) } }, false },
		// It bounces: without restitution, the exit from the floor at the end of the step gives the same speed as the contact.
		{ TEXT("sphere on the floor"), 0, { { true, FVector(0, 0, 95), FVector(0, 0, -6000), false, .6f } }, false },
		{ TEXT("two boxes head on"), 0, { { false, FVector(-66, 0, 200), FVector(2300, 0, 0) }, { false, FVector(66, 0, 200), FVector(-2300, 0, 0) } }, false },
		// The contacts of one instant count together: none of the three stops, whatever the order of the answers.
		{ TEXT("two boxes meet a heavy one at once"), 0, { { false, FVector(-125, 0, 200), FVector(2300, 0, 0), false, .6f }, { false, FVector(0, 0, 200), FVector::ZeroVector, false, 0, 10000000 },
			{ false, FVector(125, 0, 200), FVector(-2300, 0, 0), false, .6f } }, false },
		{ TEXT("box on a sphere that stands still"), 0, { { true, FVector(0, 0, 91), FVector(0, 0, -2000) }, { false, FVector(-160, 0, 91), FVector(2300, 0, 0) } } },
		{ TEXT("sphere on a box that stands still"), 0, { { false, FVector(0, 0, 21), FVector(0, 0, -2000) }, { true, FVector(-151, 0, 95), FVector(6000, 0, 0) } } },
		{ TEXT("third box behind two that met"), 0, { { false, FVector(-66, 0, 200), FVector(2300, 0, 0) }, { false, FVector(66, 0, 200), FVector(-2300, 0, 0) },
			{ false, FVector(-191, 0, 200), FVector(2300, 0, 0) } } },
		{ TEXT("box meets again the one it pushed"), 0, { { false, FVector(-125, 0, 200), FVector(2300, 0, 0) }, { false, FVector(0, 0, 200), FVector::ZeroVector },
			{ false, FVector(126, 0, 200), FVector(-2300, 0, 0) } } } };
	FScene& Crowd = Scenes.Add_GetRef({ TEXT("more bodies than iterations"), 0, {}, true, true });
	for (int32 Index = 0; Index < 11; ++Index) Crowd.Plans.Add({ false, FVector(0, 200 * Index, 21 + 0.5 * Index), FVector(0, 0, -2300) });

	struct FRun { TArray<SKinematic> States; double Deepest = DBL_MAX; FSpeedStepDiagnostics Step; };
	const auto Play = [&](const FScene& Scene, const int32 Limit, const int32 Value)
	{
		Bridge->IterationLimitForTesting = Limit;
		StopSetting->Set(Value, ECVF_SetByCode);
		TArray<AActor*> Actors;
		TArray<TUniquePtr<FBoxLawBody>> Bodies;
		for (const FPlan& Plan : Scene.Plans)
		{
			AActor* Actor = Actors.Add_GetRef(World->SpawnActor<AActor>());
			FBoxLawGeometry Made;
			Made.Mass = Plan.Mass;
			Made.Restitution = Plan.Restitution;
			FBoxLawBody& Body = *Bodies.Add_GetRef(MakeUnique<FBoxLawBody>(*Actor, 0.5f, Made));
			if (Plan.bSphere)
			{
				Body.Config.Radius = Radius;
				USphereSubBody* Sphere = NewObject<USphereSubBody>(Actor);
				Sphere->SetRadiusForConfiguration(Radius);
				Body.Bodies = { Sphere };
				Sphere->Initialize(&Body);
				Actor->AddInstanceComponent(Sphere);
			}
			Body.bPrescribed = Plan.bMover;
			Body.State.Location = Plan.Location;
			Body.State.Velocity = Plan.Velocity;
			Body.PreviousRotation = Body.State.Rotation;
			Body.UpdateSubBodiesKinematics();
			Bridge->AddComponent(Body);
		}
		const FCanonicalFrameContext Context(0);
		Bridge->PrepareCanonicalFrame(Context);
		Bridge->Step(Context.PhysicalDeltaTime, Context.SimTime, 0);
		FRun Run;
		Run.Step = Bridge->GetLastStepDiagnostics();
		for (const auto& Body : Bodies) Run.States.Add(Body->State);
		for (int32 A = 0; A < Bodies.Num(); ++A)
		{
			const FVector Extent = Bodies[A]->Config.BoxExtent;
			const FVector Place = Run.States[A].Location;
			Run.Deepest = FMath::Min(Run.Deepest, Place.Z - (Scene.Plans[A].bSphere ? Radius : Extent.Z));
			for (int32 B = A + 1; B < Bodies.Num(); ++B)
			{
				// The boxes do not turn before their first contact, and they stand still after it.
				const FVector Between = (Run.States[B].Location - Place).GetAbs();
				const bool bSphereA = Scene.Plans[A].bSphere, bSphereB = Scene.Plans[B].bSphere;
				const FVector Outside = Between - (bSphereA || bSphereB ? Extent : 2.0 * Extent);
				Run.Deepest = FMath::Min(Run.Deepest, bSphereA || bSphereB
					? FVector::Max(Outside, FVector::ZeroVector).Size() - Radius : Outside.GetMax());
			}
		}
		for (const auto& Body : Bodies) Bridge->RemoveComponent(*Body);
		for (AActor* Actor : Actors) Actor->Destroy();
		return Run;
	};
	const auto Same = [](const FRun& A, const FRun& B)
	{
		bool bSame = A.States.Num() == B.States.Num();
		for (int32 Index = 0; bSame && Index < A.States.Num(); ++Index)
		{
			const SKinematic& X = A.States[Index];
			const SKinematic& Y = B.States[Index];
			bSame = X.Location == Y.Location && X.Rotation == Y.Rotation && X.Velocity == Y.Velocity && X.AngularVelocity == Y.AngularVelocity;
		}
		return bSame;
	};
	for (const FScene& Scene : Scenes)
	{
		const FRun Whole = Play(Scene, -1, 0), WholeOn = Play(Scene, -1, 1), Off = Play(Scene, Scene.Limit, 0), On = Play(Scene, Scene.Limit, 1);
		// Largest difference of speed, for one body, with the same step under the limit of the game.
		const auto SpeedGapOf = [&Whole](const FRun& Run)
		{
			double Gap = 0.0;
			for (int32 Index = 0; Index < Run.States.Num(); ++Index)
				Gap = FMath::Max(Gap, (Run.States[Index].Velocity - Whole.States[Index].Velocity).Size());
			return Gap;
		};
		const double SpeedGap = SpeedGapOf(On), FormerSpeedGap = SpeedGapOf(Off);
		AddInfo(FString::Printf(TEXT("[IterationLimit] scene=%s whole_rounds=%d whole_depth=%.6g off_depth=%.6g on_depth=%.6g on_rounds=%d stopped=%d final=%d unswept_off=%.6g unswept_on=%.6g former_speed_gap=%.6g speed_gap=%.6g"),
			Scene.Name, Whole.Step.IterationCount, Whole.Deepest, Off.Deepest, On.Deepest, On.Step.IterationCount, On.Step.StoppedBodyCount,
			On.Step.bFinalIterationLimitReached ? 1 : 0, Off.Step.UnsweptMilliseconds, On.Step.UnsweptMilliseconds, FormerSpeedGap, SpeedGap));
		const auto What = [&Scene](const TCHAR* Text) { return FString::Printf(TEXT("%s: %s"), Scene.Name, Text); };
		TestFalse(What(TEXT("the scene needs fewer iterations than the limit of the game")), Whole.Step.bIterationLimitReached);
		TestTrue(What(TEXT("the setting changes no bit of a step within the limit")), Same(Whole, WholeOn));
		// A sphere is moved out of what it entered at the end of the step, but goes on with the speed that entered it.
		TestTrue(What(TEXT("the former rule enters a solid, or leaves a contact without an answer")),
			(Off.Deepest < -1.0 || FormerSpeedGap > 100.0) && Off.Step.UnsweptMilliseconds > 0.0);
		TestTrue(What(TEXT("nothing enters a solid")), On.Deepest > -0.05);
		TestTrue(What(TEXT("no part of the step is crossed without a search")), On.Step.bIterationLimitReached && On.Step.UnsweptMilliseconds == 0.0);
		// A body that meets one thing only does all that it does before the limit.
		TestEqual(What(TEXT("a body stood still")), On.Step.StoppedBodyCount > 0, Scene.bStops);
		if (!Scene.bStops) TestTrue(What(TEXT("the same step as under the limit, to the bit")), Same(Whole, On));
		TestEqual(What(TEXT("the final limit")), On.Step.bFinalIterationLimitReached, Scene.bFinalLimit);
		// Gravity of the rest of the step is the only part that a body standing still does not receive.
		// At the final limit some bodies stop before their contact: it is still to be answered.
		if (!Scene.bFinalLimit) TestTrue(What(TEXT("the speed after the contact is kept")), SpeedGap < 6.0);
	}
	// The same three boxes, created in the other order: the contacts of one instant are answered in the order of the object numbers.
	FScene OtherOrder = *Scenes.FindByPredicate([](const FScene& Scene) { return FCString::Strstr(Scene.Name, TEXT("at once")) != nullptr; });
	const FRun Created = Play(OtherOrder, 0, 1);
	Algo::Reverse(OtherOrder.Plans);
	const FRun CreatedLast = Play(OtherOrder, 0, 1);
	double OrderWay = 0.0, OrderSpeed = 0.0;
	for (int32 Index = 0, Last = Created.States.Num() - 1; Index <= Last; ++Index)
	{
		OrderWay = FMath::Max(OrderWay, FVector::Dist(Created.States[Index].Location, CreatedLast.States[Last - Index].Location));
		OrderSpeed = FMath::Max(OrderSpeed, FVector::Dist(Created.States[Index].Velocity, CreatedLast.States[Last - Index].Velocity));
	}
	AddInfo(FString::Printf(TEXT("[IterationLimitOrder] way=%.6g speed=%.6g stopped=%d/%d"), OrderWay, OrderSpeed, Created.Step.StoppedBodyCount, CreatedLast.Step.StoppedBodyCount));
	TestTrue(TEXT("the order of creation does not decide which body stops"), Created.States.Num() == 3 && CreatedLast.States.Num() == 3 &&
		OrderWay < 0.001 && OrderSpeed < 0.01 && Created.Step.StoppedBodyCount == CreatedLast.Step.StoppedBodyCount);

	FScene WithMover = Scenes[0];
	WithMover.Name = TEXT("box on the floor, with a mover far away");
	WithMover.Plans.Add({ false, FVector(5000, 0, 500), FVector::ZeroVector, true });
	TestTrue(TEXT("a step with a prescribed mover keeps the former rule"), Same(Play(WithMover, 0, 0), Play(WithMover, 0, 1)));

	// A sensor counts a body once: the one that stands still while it is inside, and the one that stops just before it.
	// Each body meets the floor, then another body, which stops it.
	struct FSensorScene { const TCHAR* Name; FPlan Body, Other; FVector Sensor; int32 LimitStep; };
	for (const FSensorScene& Scene : {
		FSensorScene{ TEXT("box that lands inside a sensor"), { false, FVector(0, 0, 32), FVector(0, 0, -1000) },
			{ false, FVector(-151, 0, 32), FVector(2300, 0, 0) }, FVector(30, 0, 32), 1 },
		FSensorScene{ TEXT("sphere that stops before a goal"), { true, FVector(0, 0, 91), FVector(5000, 0, -2000) },
			{ false, FVector(0, 0, 206), FVector(5000, 0, -3000), false, 0, .1f }, FVector(160, 0, 91), 0 } })
	for (const bool bAtLimit : { false, true })
	{
		StopSetting->Set(1, ECVF_SetByCode);
		AActor* MovingActor = World->SpawnActor<AActor>();
		AActor* SensorActor = World->SpawnActor<AActor>();
		AActor* OtherActor = World->SpawnActor<AActor>();
		FBoxLawGeometry OtherMade;
		OtherMade.Mass = Scene.Other.Mass;
		FBoxLawBody Moving(*MovingActor), Watching(*SensorActor), Other(*OtherActor, 0.5f, OtherMade);
		Other.State.Location = Scene.Other.Location;
		Other.State.Velocity = Scene.Other.Velocity;
		if (Scene.Body.bSphere)
		{
			Moving.Config.Radius = Radius;
			USphereSubBody* Sphere = NewObject<USphereSubBody>(MovingActor);
			Sphere->SetRadiusForConfiguration(Radius);
			Moving.Bodies = { Sphere };
			Sphere->Initialize(&Moving);
			MovingActor->AddInstanceComponent(Sphere);
		}
		Moving.State.Location = Scene.Body.Location;
		Moving.State.Velocity = Scene.Body.Velocity;
		USphereSensor* Sensor = NewObject<USphereSensor>(SensorActor);
		Sensor->SetRadius(50);
		Watching.Bodies = { Sensor };
		Watching.State.Location = Scene.Sensor;
		Watching.bFrozen = true;
		Sensor->Initialize(&Watching);
		SensorActor->AddInstanceComponent(Sensor);
		int32 Begun = 0, Ended = 0, Stopped = 0, FirstStep = INDEX_NONE;
		Sensor->OnBeginOverlap.AddLambda([&Begun](USensorSubBody*, UPrimitiveComponent*) { ++Begun; });
		Sensor->OnEndOverlap.AddLambda([&Ended](USensorSubBody*, UPrimitiveComponent*) { ++Ended; });
		for (FBoxLawBody* Body : { &Moving, &Watching, &Other })
		{
			Body->PreviousRotation = Body->State.Rotation; Body->UpdateSubBodiesKinematics(); Bridge->AddComponent(*Body);
		}
		ON_SCOPE_EXIT { Bridge->RemoveComponent(Moving); Bridge->RemoveComponent(Watching); Bridge->RemoveComponent(Other); MovingActor->Destroy(); SensorActor->Destroy(); OtherActor->Destroy(); };
		for (int32 Step = 0; Step < 3; ++Step)
		{
			Bridge->IterationLimitForTesting = bAtLimit && Step == Scene.LimitStep ? 0 : -1;
			const FCanonicalFrameContext Context(Step);
			Bridge->PrepareCanonicalFrame(Context);
			Bridge->Step(Context.PhysicalDeltaTime, Context.SimTime, Step);
			Stopped += Bridge->GetLastStepDiagnostics().StoppedBodyCount;
			if (Begun > 0 && FirstStep == INDEX_NONE) FirstStep = Step;
		}
		AddInfo(FString::Printf(TEXT("[IterationLimitSensor] scene=%s at_limit=%d begun=%d ended=%d first_step=%d stopped=%d end=%s"),
			Scene.Name, bAtLimit ? 1 : 0, Begun, Ended, FirstStep, Stopped, *Moving.State.Location.ToString()));
		const auto What = [&Scene](const TCHAR* Text) { return FString::Printf(TEXT("%s: %s"), Scene.Name, Text); };
		TestEqual(What(TEXT("the sensor counts the body once")), Begun, 1);
		TestEqual(What(TEXT("the body stays in the sensor")), Ended, 0);
		TestEqual(What(TEXT("the body stands still at the limit only")), Stopped > 0, bAtLimit);
		if (Scene.Body.bSphere) TestEqual(What(TEXT("the step where the sensor sees the body")), FirstStep, bAtLimit ? 1 : 0);
	}
	return !HasAnyErrors();
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FIAmSpeedSphereOwnChannelTest,
	"IAmSpeed.World.SphereOwnChannel",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FIAmSpeedSphereOwnChannelTest::RunTest(const FString&)
{
	IConsoleVariable* Backend = IConsoleManager::Get().FindConsoleVariable(TEXT("p.IAmSpeed.StaticCollision.Backend"));
	if (!TestNotNull(TEXT("static collision backend exists"), Backend)) return false;
	const int32 OldBackend = Backend->GetInt();
	Backend->Set(2, ECVF_SetByCode);
	ON_SCOPE_EXIT { Backend->Set(OldBackend, ECVF_SetByCode); };
	const UWorld::InitializationValues WorldOptions = UWorld::InitializationValues().AllowAudioPlayback(false)
		.CreatePhysicsScene(true).RequiresHitProxies(false).CreateNavigation(false)
		.CreateAISystem(false).ShouldSimulatePhysics(false).SetTransactional(false);
	UWorld* World = UWorld::CreateWorld(EWorldType::Game, false, NAME_None, nullptr,
		true, ERHIFeatureLevel::Num, &WorldOptions);
	if (!TestNotNull(TEXT("canonical test world can be created"), World)) return false;
	GEngine->CreateNewWorldContext(EWorldType::Game).SetCurrentWorld(World);
	ON_SCOPE_EXIT { World->DestroyWorld(false); GEngine->DestroyWorldContext(World); };
	USpeedWorldSubsystem* Bridge = World->GetSubsystem<USpeedWorldSubsystem>();
	if (!TestNotNull(TEXT("canonical test world owns its runtime bridge"), Bridge)) return false;
	AActor* FloorActor = World->SpawnActor<AActor>();
	UBoxComponent* Floor = NewObject<UBoxComponent>(FloorActor);
	FloorActor->AddInstanceComponent(Floor);
	Floor->SetMobility(EComponentMobility::Static);
	Floor->SetCollisionObjectType(ECC_WorldStatic);
	Floor->SetCollisionResponseToAllChannels(ECR_Block);
	Bridge->AnalyticSourceComponents.Add(1, Floor);

	constexpr ECollisionChannel OwnChannel = ECC_PhysicsBody;
	constexpr double Radius = 30;
	struct FCase { const TCHAR* Name; bool bOpenFloor; bool bOwnChannel; bool bPasses; };
	for (const FCase& Case : {
		FCase{ TEXT("ordinary sphere, ordinary floor"), false, false, false },
		FCase{ TEXT("ordinary sphere, open floor"), true, false, false },
		FCase{ TEXT("own channel, ordinary floor"), false, true, false },
		FCase{ TEXT("own channel, open floor"), true, true, true } })
	for (const bool bStartsInside : { false, true })
	{
		auto Data = MakeShared<Speed::Analytic::FAnalyticWorldData>();
		Speed::Analytic::FBoundedPlane Plane;
		Plane.SourceId = 1; Plane.SurfaceId = 2; Plane.FeatureId = 3; Plane.PrimitiveId = 4;
		Plane.HalfExtents = FVector2d(10000, 10000);
		Plane.BlockingChannels = Case.bOpenFloor ? MAX_uint64 & ~(uint64(1) << uint32(OwnChannel)) : MAX_uint64;
		Plane.bAuthorityEligible = true;
		Data->Planes.Add(Plane);
		if (!TestTrue(TEXT("finite test plane validates"), Data->FinalizeAndValidate())) return false;
		Bridge->AnalyticWorldData = Data;
		Bridge->SimulationWorld.SetStaticCollisionWorld(MakeUnique<Speed::FAnalyticStaticCollisionWorld>(*Data));

		AActor* Actor = World->SpawnActor<AActor>();
		FBoxLawBody Body(*Actor);
		Body.Config.Radius = Radius;
		USphereSubBody* Sphere = NewObject<USphereSubBody>(Actor);
		Sphere->SetRadiusForConfiguration(Radius);
		Body.Bodies = { Sphere };
		Sphere->Initialize(&Body);
		if (Case.bOwnChannel) Sphere->SetCollisionChannelForConfiguration(OwnChannel);
		Actor->AddInstanceComponent(Sphere);
		Body.State.Location = FVector(0, 0, bStartsInside ? 10 : Radius + 10);
		Body.State.Velocity = FVector(300, 0, bStartsInside ? 0 : -500);
		Body.PreviousRotation = Body.State.Rotation;
		Body.UpdateSubBodiesKinematics();
		Bridge->AddComponent(Body);
		ON_SCOPE_EXIT { Bridge->RemoveComponent(Body); Actor->Destroy(); };
		double Lowest = DBL_MAX;
		for (int32 Frame = 0; Frame < 120; ++Frame)
		{
			const FCanonicalFrameContext Context(Frame);
			Bridge->PrepareCanonicalFrame(Context);
			Bridge->Step(Context.PhysicalDeltaTime, Context.SimTime, Frame);
			Lowest = FMath::Min(Lowest, double(Body.State.Location.Z));
		}
		AddInfo(FString::Printf(TEXT("[SphereOwnChannel] case=%s inside=%d lowest=%.9g velocity=%s"),
			Case.Name, bStartsInside ? 1 : 0, Lowest, *Body.State.Velocity.ToString()));
		if (Case.bPasses)
		{
			TestTrue(TEXT("the sphere falls through a floor that ignores its channel"), Lowest < -Radius);
			TestEqual(TEXT("the floor does not brake a sphere that passes through"), double(Body.State.Velocity.X), 300.0, .01);
		}
		else TestTrue(FString::Printf(TEXT("%s stays blocked"), Case.Name), Lowest > Radius - .1);
	}
	return !HasAnyErrors();
}

// A road imported from a mesh is a floor cut into many triangles. The cuts are
// not physical: a box must fall, settle and slide as it does on one large face.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FIAmSpeedBoxCutFloorTest,
	"IAmSpeed.PhysicalLaws.BoxEquilibrium.CutFloor",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FIAmSpeedBoxCutFloorTest::RunTest(const FString&)
{
	IConsoleVariable* Backend = IConsoleManager::Get().FindConsoleVariable(TEXT("p.IAmSpeed.StaticCollision.Backend"));
	IConsoleVariable* Rest = IConsoleManager::Get().FindConsoleVariable(TEXT("p.IAmSpeed.Collision.ExactBoxRestingSupport"));
	if (!TestNotNull(TEXT("static collision backend exists"), Backend) || !TestNotNull(TEXT("exact support switch exists"), Rest)) return false;
	IConsoleVariable* Neighbours = IConsoleManager::Get().FindConsoleVariable(TEXT("p.IAmSpeed.Collision.CoplanarFaceSupport"));
	if (!TestNotNull(TEXT("neighbouring face switch exists"), Neighbours)) return false;
	const int32 OldBackend = Backend->GetInt(), OldRest = Rest->GetInt(), OldNeighbours = Neighbours->GetInt();
	TestEqual(TEXT("the engine keeps the former rule by default"), FCString::Atoi(*Neighbours->GetDefaultValue()), 0);
	Backend->Set(2, ECVF_SetByCode);
	Rest->Set(1, ECVF_SetByCode);
	Neighbours->Set(1, ECVF_SetByCode);
	ON_SCOPE_EXIT { Backend->Set(OldBackend, ECVF_SetByCode); Rest->Set(OldRest, ECVF_SetByCode); Neighbours->Set(OldNeighbours, ECVF_SetByCode); };
	const UWorld::InitializationValues WorldOptions = UWorld::InitializationValues().AllowAudioPlayback(false)
		.CreatePhysicsScene(true).RequiresHitProxies(false).CreateNavigation(false)
		.CreateAISystem(false).ShouldSimulatePhysics(false).SetTransactional(false);
	UWorld* World = UWorld::CreateWorld(EWorldType::Game, false, NAME_None, nullptr,
		true, ERHIFeatureLevel::Num, &WorldOptions);
	if (!TestNotNull(TEXT("canonical test world can be created"), World)) return false;
	GEngine->CreateNewWorldContext(EWorldType::Game).SetCurrentWorld(World);
	ON_SCOPE_EXIT { World->DestroyWorld(false); GEngine->DestroyWorldContext(World); };
	USpeedWorldSubsystem* Bridge = World->GetSubsystem<USpeedWorldSubsystem>();
	if (!TestNotNull(TEXT("canonical test world owns its runtime bridge"), Bridge)) return false;
	for (const uint64 Source : { uint64(1), uint64(2) })
	{
		AActor* FloorActor = World->SpawnActor<AActor>();
		UBoxComponent* Floor = NewObject<UBoxComponent>(FloorActor);
		FloorActor->AddInstanceComponent(Floor);
		Floor->SetMobility(EComponentMobility::Static);
		Floor->SetCollisionObjectType(ECC_WorldStatic);
		Floor->SetCollisionResponseToAllChannels(ECR_Block);
		Bridge->AnalyticSourceComponents.Add(Source, Floor);
	}

	// Step: one large face on each side of X = 0, the second one 30 cm lower.
	enum class EFloor { Whole, Cut, CutInTwoSources, Step };
	const auto MakeFloor = [&](const EFloor Kind)
	{
		auto Data = MakeShared<Speed::Analytic::FAnalyticWorldData>();
		uint64 Id = 100;
		const auto Add = [&](const uint64 Source, const double Z, const FVector2d& Half, const TArray<FVector2d>& Corners)
		{
			Speed::Analytic::FBoundedPlane Plane;
			Plane.SourceId = Source;
			Plane.SurfaceId = Plane.FeatureId = Plane.PrimitiveId = ++Id;
			Plane.Origin = FVector3d(0, 0, Z);
			Plane.HalfExtents = Half;
			Plane.DomainVertices = Corners;
			Plane.BlockingChannels = MAX_uint64;
			Plane.bAuthorityEligible = true;
			Data->Planes.Add(Plane);
		};
		if (Kind == EFloor::Whole) Add(1, 0, FVector2d(1500, 1500), {});
		else if (Kind == EFloor::Step)
		{
			Add(1, 0, FVector2d(1500, 1500), { FVector2d(-1500, -1500), FVector2d(0, -1500), FVector2d(0, 1500), FVector2d(-1500, 1500) });
			Add(1, -30, FVector2d(1500, 1500), { FVector2d(0, -1500), FVector2d(1500, -1500), FVector2d(1500, 1500), FVector2d(0, 1500) });
		}
		else for (int32 X = -15; X < 15; ++X)
		for (int32 Y = -5; Y < 5; ++Y)
		{
			const FVector2d A(X * 100, Y * 100), B = A + FVector2d(100, 0), C = A + FVector2d(100, 100), D = A + FVector2d(0, 100);
			const FVector2d Half(1500, 500);
			Add(1, 0, Half, { A, B, C });
			Add(Kind == EFloor::CutInTwoSources ? 2 : 1, 0, Half, { A, C, D });
		}
		if (!TestTrue(TEXT("test floor validates"), Data->FinalizeAndValidate())) return false;
		Bridge->AnalyticWorldData = Data;
		Bridge->SimulationWorld.SetStaticCollisionWorld(MakeUnique<Speed::FAnalyticStaticCollisionWorld>(*Data));
		return true;
	};
	struct FRun { SKinematic End; int32 StableFrames = 0; double Clearance = 0; };
	const auto Run = [&](const FVector2D& XY, const FRotator& Tilt, const FVector& Velocity, const FVector& Spin)
	{
		AActor* Actor = World->SpawnActor<AActor>();
		FBoxLawBody Body(*Actor);
		Body.State.Rotation = Tilt.Quaternion() * FRotator(0, 0, 180).Quaternion();
		const FVector E = Body.Config.BoxExtent;
		const FQuat Q = Body.State.Rotation;
		Body.State.Location = FVector(XY.X, XY.Y, 30 + FMath::Abs(Q.GetAxisX().Z) * E.X +
			FMath::Abs(Q.GetAxisY().Z) * E.Y + FMath::Abs(Q.GetAxisZ().Z) * E.Z);
		Body.State.Velocity = Velocity;
		Body.State.AngularVelocity = Spin;
		Body.PreviousRotation = Body.State.Rotation;
		Body.UpdateSubBodiesKinematics();
		Bridge->AddComponent(Body);
		ON_SCOPE_EXIT { Bridge->RemoveComponent(Body); Actor->Destroy(); };
		FRun Result;
		for (int32 Frame = 0; Frame < 1200; ++Frame)
		{
			const FCanonicalFrameContext Context(Frame);
			Bridge->PrepareCanonicalFrame(Context);
			Bridge->Step(Context.PhysicalDeltaTime, Context.SimTime, Frame);
			Speed::FBoxRestingSupport Support;
			const bool bRests = Body.Box->EvaluateStaticRestingSupport(*Bridge->GetStaticCollisionWorld(), Body.GetNominalGravityAcceleration(), Support) &&
				Body.State.Velocity.IsZero() && Body.State.AngularVelocity.IsZero();
			Result.StableFrames = bRests ? Result.StableFrames + 1 : 0;
		}
		Result.End = Body.State;
		Result.Clearance = Body.MinimumClearance;
		return Result;
	};
	struct FDrop { const TCHAR* Name; FVector2D XY; FRotator Tilt; FVector Velocity; FVector Spin; };
	const FDrop Drops[] = {
		{ TEXT("flat fall on the roof"), FVector2D(7, 11), FRotator(0, 25, 0), FVector::ZeroVector, FVector::ZeroVector },
		{ TEXT("roof rolled by 20 degrees"), FVector2D(7, 11), FRotator(0, 25, 20), FVector::ZeroVector, FVector::ZeroVector },
		{ TEXT("roof pitched by 15 degrees with spin"), FVector2D(-31, 48), FRotator(15, 70, 0), FVector::ZeroVector, FVector(0, 1, 0) },
		{ TEXT("sliding roof"), FVector2D(-600, 11), FRotator(0, 10, 8), FVector(500, 0, 0), FVector::ZeroVector } };
	TArray<FRun> Whole;
	if (!MakeFloor(EFloor::Whole)) return false;
	for (const FDrop& Drop : Drops)
	{
		Whole.Add(Run(Drop.XY, Drop.Tilt, Drop.Velocity, Drop.Spin));
		TestTrue(FString::Printf(TEXT("%s: rests on one large face"), Drop.Name), Whole.Last().StableFrames >= 120);
	}
	// The switch changes nothing on one large face, and the former rule does
	// lose the rest on the cut one: this is the defect being corrected.
	Neighbours->Set(0, ECVF_SetByCode);
	for (int32 Index = 0; Index < UE_ARRAY_COUNT(Drops); ++Index)
	{
		const FDrop& Drop = Drops[Index];
		const FRun Old = Run(Drop.XY, Drop.Tilt, Drop.Velocity, Drop.Spin);
		TestTrue(FString::Printf(TEXT("%s: one large face gives the same bits with both rules"), Drop.Name),
			Old.End.Location == Whole[Index].End.Location && Old.End.Rotation == Whole[Index].End.Rotation &&
			Old.StableFrames == Whole[Index].StableFrames && Old.Clearance == Whole[Index].Clearance);
	}
	if (!MakeFloor(EFloor::Cut)) return false;
	// The former rule can touch the same corner until the iteration budget ends.
	AddExpectedError(TEXT("SpeedSolverIteration"), EAutomationExpectedErrorFlags::Contains, -1);
	int32 Lost = 0;
	for (const FDrop& Drop : Drops)
	{
		const FRun Old = Run(Drop.XY, Drop.Tilt, Drop.Velocity, Drop.Spin);
		AddInfo(FString::Printf(TEXT("[CutFloor] former rule, %s stable=%d clearance=%.9g"), Drop.Name, Old.StableFrames, Old.Clearance));
		Lost += Old.StableFrames < 120;
	}
	TestTrue(TEXT("the former rule loses the rest on a cut floor"), Lost > 0);
	AddInfo(TEXT("[CutFloor] end of the runs with the former rule"));
	Neighbours->Set(1, ECVF_SetByCode);
	for (const EFloor Kind : { EFloor::Cut, EFloor::CutInTwoSources })
	{
		if (!MakeFloor(Kind)) return false;
		for (int32 Index = 0; Index < UE_ARRAY_COUNT(Drops); ++Index)
		{
			const FDrop& Drop = Drops[Index];
			const FString Label = FString::Printf(TEXT("%s, floor %d"), Drop.Name, int32(Kind));
			const FRun Cut = Run(Drop.XY, Drop.Tilt, Drop.Velocity, Drop.Spin);
			const double Distance = FVector::Distance(Cut.End.Location, Whole[Index].End.Location);
			const double Angle = FMath::RadiansToDegrees(Cut.End.Rotation.AngularDistance(Whole[Index].End.Rotation));
			AddInfo(FString::Printf(TEXT("[CutFloor] %s stable=%d whole=%d clearance=%.9g distance=%.9g angle=%.9g"),
				*Label, Cut.StableFrames, Whole[Index].StableFrames, Cut.Clearance, Distance, Angle));
			TestTrue(Label + TEXT(": rests for at least one second"), Cut.StableFrames >= 120);
			// A sliding box needs one face under its whole path for the exact
			// answer. Across the cuts it keeps the general one: a known limit.
			const bool bSlides = !Drop.Velocity.IsZero();
			TestTrue(Label + TEXT(": does not enter the floor"), Cut.Clearance > (bSlides ? -.1 : -.01));
			TestTrue(Label + TEXT(": ends where it does on one large face"),
				Distance <= (bSlides ? 3. : .01) && Angle <= (bSlides ? .5 : .01));
		}
	}
	// Faces at another height are another floor: they must not hold the box.
	if (!MakeFloor(EFloor::Step)) return false;
	const auto DropOnStep = [&] { return Run(FVector2D(20, 11), FRotator::ZeroRotator, FVector::ZeroVector, FVector::ZeroVector); };
	const FRun Step = DropOnStep();
	Neighbours->Set(0, ECVF_SetByCode);
	const FRun OldStep = DropOnStep();
	AddInfo(FString::Printf(TEXT("[CutFloor] step stable=%d end=%s former=%s"), Step.StableFrames,
		*Step.End.Location.ToString(), *OldStep.End.Location.ToString()));
	TestTrue(TEXT("a step gives the same bits with both rules"),
		Step.End.Location == OldStep.End.Location && Step.End.Rotation == OldStep.End.Rotation &&
		Step.StableFrames == OldStep.StableFrames && Step.Clearance == OldStep.Clearance);
	return !HasAnyErrors();
}

// Surfaces built at run time can declare a source id without any component. A
// box must still answer them as it answers a floor that has one.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FIAmSpeedBoxUnownedSourceTest,
	"IAmSpeed.PhysicalLaws.BoxEquilibrium.UnownedSource",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FIAmSpeedBoxUnownedSourceTest::RunTest(const FString&)
{
	IConsoleVariable* Backend = IConsoleManager::Get().FindConsoleVariable(TEXT("p.IAmSpeed.StaticCollision.Backend"));
	IConsoleVariable* Rest = IConsoleManager::Get().FindConsoleVariable(TEXT("p.IAmSpeed.Collision.ExactBoxRestingSupport"));
	IConsoleVariable* Bind = IConsoleManager::Get().FindConsoleVariable(TEXT("p.IAmSpeed.AnalyticWorld.BindUnownedSources"));
	if (!TestNotNull(TEXT("static collision backend exists"), Backend) || !TestNotNull(TEXT("exact support switch exists"), Rest) ||
		!TestNotNull(TEXT("source binding switch exists"), Bind)) return false;
	const int32 OldBackend = Backend->GetInt(), OldRest = Rest->GetInt(), OldBind = Bind->GetInt();
	TestEqual(TEXT("the engine leaves these sources unbound by default"), FCString::Atoi(*Bind->GetDefaultValue()), 0);
	Backend->Set(2, ECVF_SetByCode);
	Rest->Set(1, ECVF_SetByCode);
	ON_SCOPE_EXIT { Backend->Set(OldBackend, ECVF_SetByCode); Rest->Set(OldRest, ECVF_SetByCode); Bind->Set(OldBind, ECVF_SetByCode); };
	AddExpectedError(TEXT("SpeedSolverIteration"), EAutomationExpectedErrorFlags::Contains, -1);

	constexpr uint64 SourceId = 71;
	enum class EContact { Unbound, Shared, Own };
	struct FRun { bool bRan = false; SKinematic End; int32 StableFrames = 0; double Clearance = 0; };
	const auto Run = [&](const EContact Kind)
	{
		FRun Result;
		Bind->Set(Kind == EContact::Shared ? 1 : 0, ECVF_SetByCode);
		const UWorld::InitializationValues WorldOptions = UWorld::InitializationValues().AllowAudioPlayback(false)
			.CreatePhysicsScene(true).RequiresHitProxies(false).CreateNavigation(false)
			.CreateAISystem(false).ShouldSimulatePhysics(false).SetTransactional(false);
		UWorld* World = UWorld::CreateWorld(EWorldType::Game, false, NAME_None, nullptr,
			true, ERHIFeatureLevel::Num, &WorldOptions);
		if (!TestNotNull(TEXT("canonical test world can be created"), World)) return Result;
		GEngine->CreateNewWorldContext(EWorldType::Game).SetCurrentWorld(World);
		ON_SCOPE_EXIT { World->DestroyWorld(false); GEngine->DestroyWorldContext(World); };
		USpeedWorldSubsystem* Bridge = World->GetSubsystem<USpeedWorldSubsystem>();
		if (!TestNotNull(TEXT("canonical test world owns its runtime bridge"), Bridge)) return Result;

		// The declaration of a floor built at run time: no mesh, no contact path.
		TStrongObjectPtr<USpeedAnalyticCollisionAsset> Asset(NewObject<USpeedAnalyticCollisionAsset>());
		Asset->SourceHash = 73;
		FSpeedAnalyticBoundedPlaneRecord Plane;
		Plane.SourceId = SourceId;
		Plane.SurfaceId = 79; Plane.FeatureId = 83; Plane.PrimitiveId = 89;
		Plane.HalfExtents = FVector2D(1500, 1500);
		Plane.BlockingChannels = MAX_uint64;
		Plane.bAuthorityEligible = true;
		Asset->BoundedPlanes = { Plane };
		AActor* FloorActor = World->SpawnActor<AActor>();
		auto* Source = NewObject<USpeedAnalyticSourceComponent>(FloorActor);
		Source->bIncludeOwnedStaticMeshes = false;
		Source->AnalyticCollisionAsset = Asset.Get();
		FloorActor->AddInstanceComponent(Source);
		Source->RegisterComponent();
		Bridge->OnWorldBeginPlay(*World);
		if (!TestNotNull(TEXT("the declared floor is published"), Bridge->GetAnalyticWorldData())) return Result;
		UPrimitiveComponent* Contact = Bridge->FindAnalyticSourceComponent(SourceId).Get();
		if (Kind == EContact::Shared)
		{
			if (!TestNotNull(TEXT("the source receives a contact"), Contact)) return Result;
			TestEqual(TEXT("the contact is a static world object"), int32(Contact->GetCollisionObjectType()), int32(ECC_WorldStatic));
			TestTrue(TEXT("the contact never moves"), Contact->GetMobility() == EComponentMobility::Static);
		}
		else TestNull(TEXT("the source has no contact"), Contact);
		if (Kind == EContact::Own)
		{
			UBoxComponent* Floor = NewObject<UBoxComponent>(FloorActor);
			FloorActor->AddInstanceComponent(Floor);
			Floor->SetMobility(EComponentMobility::Static);
			Floor->SetCollisionObjectType(ECC_WorldStatic);
			Floor->SetCollisionResponseToAllChannels(ECR_Block);
			Bridge->AnalyticSourceComponents.Add(SourceId, Floor);
		}

		AActor* Actor = World->SpawnActor<AActor>();
		FBoxLawBody Body(*Actor);
		Body.State.Rotation = FRotator(0, 25, 20).Quaternion() * FRotator(0, 0, 180).Quaternion();
		Body.State.Location = FVector(7, 11, 90);
		Body.PreviousRotation = Body.State.Rotation;
		Body.UpdateSubBodiesKinematics();
		Bridge->AddComponent(Body);
		ON_SCOPE_EXIT { Bridge->RemoveComponent(Body); Actor->Destroy(); };
		for (int32 Frame = 0; Frame < 1200; ++Frame)
		{
			const FCanonicalFrameContext Context(Frame);
			Bridge->PrepareCanonicalFrame(Context);
			Bridge->Step(Context.PhysicalDeltaTime, Context.SimTime, Frame);
			Speed::FBoxRestingSupport Support;
			const bool bRests = Body.Box->EvaluateStaticRestingSupport(*Bridge->GetStaticCollisionWorld(), Body.GetNominalGravityAcceleration(), Support) &&
				Body.State.Velocity.IsZero() && Body.State.AngularVelocity.IsZero();
			Result.StableFrames = bRests ? Result.StableFrames + 1 : 0;
		}
		Result.End = Body.State;
		Result.Clearance = Body.MinimumClearance;
		Result.bRan = true;
		return Result;
	};
	const FRun Unbound = Run(EContact::Unbound), Shared = Run(EContact::Shared), Own = Run(EContact::Own);
	if (!Unbound.bRan || !Shared.bRan || !Own.bRan) return false;
	for (const auto& [Name, Result] : { TPair<const TCHAR*, const FRun*>(TEXT("unbound"), &Unbound),
		TPair<const TCHAR*, const FRun*>(TEXT("shared"), &Shared), TPair<const TCHAR*, const FRun*>(TEXT("own"), &Own) })
		AddInfo(FString::Printf(TEXT("[UnownedSource] contact=%s stable=%d clearance=%.9g end=%s velocity=%s"), Name,
			Result->StableFrames, Result->Clearance, *Result->End.Location.ToString(), *Result->End.Velocity.ToString()));
	TestTrue(TEXT("without a contact the box never comes to rest"), Unbound.StableFrames == 0);
	TestTrue(TEXT("with the shared contact it rests for at least one second"), Shared.StableFrames >= 120);
	TestTrue(TEXT("the shared contact gives the same bits as a floor with its own component"),
		Shared.End.Location == Own.End.Location && Shared.End.Rotation == Own.End.Rotation &&
		Shared.End.Velocity == Own.End.Velocity && Shared.StableFrames == Own.StableFrames && Shared.Clearance == Own.Clearance);
	return !HasAnyErrors();
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FIAmSpeedBoxEquilibriumWorldTest,
	"IAmSpeed.PhysicalLaws.BoxEquilibrium.CanonicalDrops",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FIAmSpeedBoxEquilibriumWorldTest::RunTest(const FString& Parameters)
{
	FString SelectedCell;
	FParse::Value(FCommandLine::Get(), TEXT("BoxEquilibriumCell="), SelectedCell);
	if (!SelectedCell.IsEmpty()) AddInfo(TEXT("Focused diagnostic only; not the full canonical matrix: ") + SelectedCell);
	IConsoleVariable* Backend = IConsoleManager::Get().FindConsoleVariable(TEXT("p.IAmSpeed.StaticCollision.Backend"));
	IConsoleVariable* Rest = IConsoleManager::Get().FindConsoleVariable(TEXT("p.IAmSpeed.Collision.ExactBoxRestingSupport"));
	IConsoleVariable* ContactDebug = IConsoleManager::Get().FindConsoleVariable(TEXT("p.IAmSpeed.AutoRecoverContactDebug"));
	const int32 OldDebug = ContactDebug ? ContactDebug->GetInt() : 0;
	const int32 OldBackend = Backend->GetInt(), OldRest = Rest->GetInt();
	Backend->Set(2, ECVF_SetByCode);
	Rest->Set(1, ECVF_SetByCode);
	ON_SCOPE_EXIT { Backend->Set(OldBackend, ECVF_SetByCode); Rest->Set(OldRest, ECVF_SetByCode);
		if (ContactDebug) ContactDebug->Set(OldDebug, ECVF_SetByCode); };

	const UWorld::InitializationValues WorldOptions = UWorld::InitializationValues().AllowAudioPlayback(false)
		.CreatePhysicsScene(true).RequiresHitProxies(false).CreateNavigation(false)
		.CreateAISystem(false).ShouldSimulatePhysics(false).SetTransactional(false);
	UWorld* World = UWorld::CreateWorld(EWorldType::Game, false, NAME_None, nullptr,
		true, ERHIFeatureLevel::Num, &WorldOptions);
	if (!TestNotNull(TEXT("canonical test world can be created"), World)) return false;
	GEngine->CreateNewWorldContext(EWorldType::Game).SetCurrentWorld(World);
	ON_SCOPE_EXIT { World->DestroyWorld(false); GEngine->DestroyWorldContext(World); };
	USpeedWorldSubsystem* Bridge = World->GetSubsystem<USpeedWorldSubsystem>();
	if (!TestNotNull(TEXT("canonical test world owns its runtime bridge"), Bridge)) return false;

	auto Data = MakeShared<Speed::Analytic::FAnalyticWorldData>();
	Speed::Analytic::FBoundedPlane Plane;
	Plane.SourceId = 1; Plane.SurfaceId = 2; Plane.FeatureId = 3; Plane.PrimitiveId = 4;
	// The fastest slide covers 2300 cm/s * 900 frames / 120 Hz = 17250 cm.
	Plane.HalfExtents = FVector2d(20000, 20000);
	Plane.BlockingChannels = MAX_uint64;
	Plane.bAuthorityEligible = true;
	Data->Planes.Add(Plane);
	if (!TestTrue(TEXT("finite test plane validates"), Data->FinalizeAndValidate())) return false;
	Bridge->AnalyticWorldData = Data;
	Bridge->SimulationWorld.SetStaticCollisionWorld(MakeUnique<Speed::FAnalyticStaticCollisionWorld>(*Data));
	AActor* FloorActor = World->SpawnActor<AActor>();
	UBoxComponent* Floor = NewObject<UBoxComponent>(FloorActor);
	FloorActor->AddInstanceComponent(Floor);
	Floor->SetMobility(EComponentMobility::Static);
	Floor->SetCollisionObjectType(ECC_WorldStatic);
	Floor->SetCollisionResponseToAllChannels(ECR_Block);
	Bridge->AnalyticSourceComponents.Add(1, Floor);
    // A real late-drop state reproduces a resolved vertex at time zero,
    // another arriving vertex, then a positive-time return of the first one.
    // Observe actual World dispatch, not a duplicate call to the pair helper.
    if (SelectedCell.IsEmpty())
    {
        AActor* ReturnActor = World->SpawnActor<AActor>();
        FBoxLawBody Body(*ReturnActor);
        Body.State.Location = FVector(11.149403915201553,4.856227467809191,20.003513503819136);
        Body.State.Rotation = FQuat(-0.99999812033462188,-0.0019385609136272487,-5.5043970713212138e-6,-3.5756242132778936e-5);
        Body.State.Velocity = FVector(.69425621613199984,.11150737165457771,-1.8660927358541797);
        Body.State.AngularVelocity = FVector(.00063574231657515066,.030601447411696948,.002065092988575479);
        Body.State.Acceleration = Body.GetNominalGravityAcceleration();
        Body.PreviousRotation = Body.State.Rotation;Body.UpdateSubBodiesKinematics();
        Bridge->AddComponent(Body);
        ON_SCOPE_EXIT { Bridge->RemoveComponent(Body);ReturnActor->Destroy(); };
        struct FReturnDispatchTrace
        {
            const USpeedWorldSubsystem* ExpectedWorld=nullptr;const UBoxSubBody* Box=nullptr;
            struct FEvent { int32 Corner=-1;float TOI=0,TimePassed=0;bool bIgnored=true; };
            FEvent Events[24];int32 Count=0;bool Overflow=false;
            static void Observe(void* O,const Speed::Testing::FCcdPoseAuditSample& Sample) noexcept
            {
                auto& Trace=*static_cast<FReturnDispatchTrace*>(O);
                if(Sample.World!=Trace.ExpectedWorld||Sample.Stage!=Speed::Testing::ECcdPoseAuditStage::BeforeResolve)return;
                if(Trace.Count>=24){Trace.Overflow=true;return;}
                const auto& Hit=Trace.Box->GetHit();auto& E=Trace.Events[Trace.Count++];
                E.Corner=Hit.ContactFeatureIndexThis;E.TOI=Hit.TOI;E.TimePassed=Sample.TimePassed;
                E.bIgnored=!Hit.Component.IsValid()||static_cast<const USSubBody*>(Trace.Box)->ComponentHasBeenIgnored(*Hit.Component);
            }
        } Trace;
        Trace.ExpectedWorld=Bridge;Trace.Box=Body.Box;
        if(!TestTrue(TEXT("exact return dispatch observer installs without replacing a reader"),
            Speed::Testing::SetCcdPoseAuditObserverForCurrentThread(&FReturnDispatchTrace::Observe,&Trace)))return false;
        bool ObserverInstalled=true;
        ON_SCOPE_EXIT { if(ObserverInstalled)Speed::Testing::ClearCcdPoseAuditObserverForCurrentThread(&FReturnDispatchTrace::Observe,&Trace); };
        // This chain of corners belongs to a step of 1/300 s. The friction of a sliding corner is only kept when its slip
        // cannot turn back before the end of the whole step. At 1/120 s the box flies on without it and corner 7 comes third.
        FCanonicalFrameContext Context(0);Context.PhysicalDeltaTime=1.f/300.f;Bridge->PrepareCanonicalFrame(Context);
        Bridge->Step(Context.PhysicalDeltaTime,Context.SimTime,0);
        const bool ObserverCleared=Speed::Testing::ClearCcdPoseAuditObserverForCurrentThread(&FReturnDispatchTrace::Observe,&Trace);ObserverInstalled=false;
        if(!TestTrue(TEXT("exact return dispatch observer closes"),ObserverCleared))return false;
        for(int32 Index=0;Index<Trace.Count;++Index)AddInfo(FString::Printf(TEXT("[ExactInitialReturnDispatch] Index=%d Vertex=%d TOI=%.17g TimePassed=%.17g Ignored=%d"),Index,Trace.Events[Index].Corner,double(Trace.Events[Index].TOI),double(Trace.Events[Index].TimePassed),int32(Trace.Events[Index].bIgnored)));
        const bool bHasDispatch=TestTrue(TEXT("exact initial event followed by two real positive arrivals is dispatched"),!Trace.Overflow&&Trace.Count>=3);
        if(bHasDispatch)
        {
        TestTrue(TEXT("first actual resolution is initial vertex time zero"),Trace.Events[0].Corner>=0&&Trace.Events[0].TOI==0&&Trace.Events[0].TimePassed==0);
        TestTrue(TEXT("second actual resolution is another positive-time vertex"),Trace.Events[1].Corner!=Trace.Events[0].Corner&&Trace.Events[1].TOI>0);
        TestTrue(TEXT("initial vertex can genuinely return after the second event"),Trace.Events[2].Corner==Trace.Events[0].Corner&&Trace.Events[2].TOI>0&&Trace.Events[2].TimePassed>Trace.Events[1].TimePassed&&Trace.Events[2].TimePassed<Context.PhysicalDeltaTime);
        }
        const bool bHasFourth=TestTrue(TEXT("fourth distinct exact contact reaches actual World dispatch"),!Trace.Overflow&&Trace.Count>=4);
        if(bHasFourth)
        {
            const auto& Fourth=Trace.Events[3];
            TestTrue(TEXT("fourth exact vertex is distinct from both earlier vertices"),Fourth.Corner>=0&&Fourth.Corner!=Trace.Events[0].Corner&&Fourth.Corner!=Trace.Events[1].Corner);
            TestTrue(TEXT("fourth actual arrival advances positive physical time"),Fourth.TOI>0&&Fourth.TimePassed>Trace.Events[2].TimePassed&&Fourth.TimePassed<Context.PhysicalDeltaTime);
            TestFalse(TEXT("fourth exact static vertex is not component-ignored"),Fourth.bIgnored);
        }
    }
    // Stage02 frame2979 authors only pose/velocities at frame start.
    // Gravity/zero external angular acceleration are reset by the production fixture.
    // Observe actual World dispatch, not a duplicate call to the pair helper.
    // The step runs twice. RestTogetherAfterContacts=0 answers corner by corner: the same corners come back within
    // the step, and those returns must be answered. Above 0 the rest of the step gets one joint answer, so no corner
    // has to come back. Both answers must finish the same step physically and in the same state.
    if (SelectedCell.IsEmpty())
    {
        IConsoleVariable* Together = IConsoleManager::Get().FindConsoleVariable(TEXT("p.IAmSpeed.Box.RestTogetherAfterContacts"));
        if (!TestNotNull(TEXT("Stage02 seed: joint answer switch exists"), Together)) return false;
        const int32 OldTogether = Together->GetInt();
        ON_SCOPE_EXIT { Together->Set(OldTogether, ECVF_SetByCode); };
        SKinematic CornerByCorner;
        for (const int32 TogetherAfter : { 0, 4 })
        {
        Together->Set(TogetherAfter, ECVF_SetByCode);
        AActor* ReturnActor = World->SpawnActor<AActor>();
        FBoxLawBody Body(*ReturnActor);
        Body.State.Location = FVector(7.0528285513881812,4.9581409305892645,20.001249557755372);
        Body.State.Rotation = FQuat(-0.99999266029863321,-0.0038313537884594106,-6.458705169172705e-06,-5.9409647241519729e-06);
        Body.State.Velocity = FVector(0.060069147987176816,-0.050084677292159499,-0.72249402326139656);
        Body.State.AngularVelocity = FVector(0.009592993793980523,0.0056910903328626691,0.00070872950238149118);
        Body.State.Acceleration = Body.GetNominalGravityAcceleration();
        Body.PreviousRotation = Body.State.Rotation;Body.UpdateSubBodiesKinematics();
        Bridge->AddComponent(Body);
        const SKinematic Start = Body.State;
        ON_SCOPE_EXIT { Bridge->RemoveComponent(Body);ReturnActor->Destroy(); };
        struct FReturnDispatchTrace
        {
            const USpeedWorldSubsystem* ExpectedWorld=nullptr;const UBoxSubBody* Box=nullptr;
            struct FEvent { int32 Corner=-1;float TOI=0,TimePassed=0;bool bIgnored=true,bCompleted=false; };
            FEvent Events[24];int32 Count=0;bool Overflow=false;
            static void Observe(void* O,const Speed::Testing::FCcdPoseAuditSample& Sample) noexcept
            {
                auto& Trace=*static_cast<FReturnDispatchTrace*>(O);
                if(Sample.World!=Trace.ExpectedWorld)return;
                if(Sample.Stage==Speed::Testing::ECcdPoseAuditStage::AfterResolve)
                {
                    if(Trace.Count>0)Trace.Events[Trace.Count-1].bCompleted=true;
                    return;
                }
                if(Sample.Stage!=Speed::Testing::ECcdPoseAuditStage::BeforeResolve)return;
                if(Trace.Count>=24){Trace.Overflow=true;return;}
                const auto& Hit=Trace.Box->GetHit();auto& E=Trace.Events[Trace.Count++];
                E.Corner=Hit.ContactFeatureIndexThis;E.TOI=Hit.TOI;E.TimePassed=Sample.TimePassed;
                E.bIgnored=!Hit.Component.IsValid()||static_cast<const USSubBody*>(Trace.Box)->ComponentHasBeenIgnored(*Hit.Component);
            }
        } Trace;
        Trace.ExpectedWorld=Bridge;Trace.Box=Body.Box;
        if(!TestTrue(TEXT("Stage02 seed: exact return dispatch observer installs without replacing a reader"),
            Speed::Testing::SetCcdPoseAuditObserverForCurrentThread(&FReturnDispatchTrace::Observe,&Trace)))return false;
        bool ObserverInstalled=true;
        ON_SCOPE_EXIT { if(ObserverInstalled)Speed::Testing::ClearCcdPoseAuditObserverForCurrentThread(&FReturnDispatchTrace::Observe,&Trace); };
        const FCanonicalFrameContext Context(0);Bridge->PrepareCanonicalFrame(Context);
        Bridge->Step(Context.PhysicalDeltaTime,Context.SimTime,0);
        const bool ObserverCleared=Speed::Testing::ClearCcdPoseAuditObserverForCurrentThread(&FReturnDispatchTrace::Observe,&Trace);ObserverInstalled=false;
        if(!TestTrue(TEXT("Stage02 seed: exact return dispatch observer closes"),ObserverCleared))return false;
        for(int32 Index=0;Index<Trace.Count;++Index)AddInfo(FString::Printf(TEXT("Stage02 seed: [ExactFourthStage02Dispatch] Index=%d Vertex=%d TOI=%.17g TimePassed=%.17g Ignored=%d"),Index,Trace.Events[Index].Corner,double(Trace.Events[Index].TOI),double(Trace.Events[Index].TimePassed),int32(Trace.Events[Index].bIgnored)));
        const bool bHasDispatch=TestTrue(TEXT("Stage02 seed: exact initial event followed by two real positive arrivals is dispatched"),!Trace.Overflow&&Trace.Count>=3);
        if(bHasDispatch)
        {
        TestTrue(TEXT("Stage02 seed: first actual resolution is initial vertex time zero"),Trace.Events[0].Corner>=0&&Trace.Events[0].TOI==0&&Trace.Events[0].TimePassed==0);
        TestTrue(TEXT("Stage02 seed: second actual resolution is another positive-time vertex"),Trace.Events[1].Corner!=Trace.Events[0].Corner&&Trace.Events[1].TOI>0);
        TestTrue(TEXT("Stage02 seed: third arrival is a new positive-time vertex"),Trace.Events[2].Corner!=Trace.Events[0].Corner&&Trace.Events[2].Corner!=Trace.Events[1].Corner&&Trace.Events[2].TOI>0&&Trace.Events[2].TimePassed>Trace.Events[1].TimePassed&&Trace.Events[2].TimePassed<Context.PhysicalDeltaTime);
        }
        const bool bHasFourth=TestTrue(TEXT("Stage02 seed: fourth distinct exact contact reaches actual World dispatch"),!Trace.Overflow&&Trace.Count>=4);
        if(bHasFourth)
        {
            const auto& Fourth=Trace.Events[3];
            TestTrue(TEXT("Stage02 seed: fourth exact vertex is distinct from both earlier vertices"),Fourth.Corner>=0&&Fourth.Corner!=Trace.Events[0].Corner&&Fourth.Corner!=Trace.Events[1].Corner&&Fourth.Corner!=Trace.Events[2].Corner);
            TestTrue(TEXT("Stage02 seed: fourth actual arrival advances positive physical time"),Fourth.TOI>0&&Fourth.TimePassed>Trace.Events[2].TimePassed&&Fourth.TimePassed<Context.PhysicalDeltaTime);
            TestFalse(TEXT("Stage02 seed: fourth exact static vertex is not component-ignored"),Fourth.bIgnored);
            if(TogetherAfter==0)
            {
            bool bInterveningOtherVertex=false,bFourthReturned=false;
            for(int32 Index=4;Index<Trace.Count;++Index)
            {
                const auto& Event=Trace.Events[Index];
                if(Event.Corner!=Fourth.Corner)bInterveningOtherVertex=true;
                if(bInterveningOtherVertex&&Event.Corner==Fourth.Corner&&Event.TOI>0&&Event.TimePassed>Fourth.TimePassed&&Event.TimePassed<Context.PhysicalDeltaTime&&!Event.bIgnored)
                {bFourthReturned=true;break;}
            }
            TestTrue(TEXT("Stage02 seed: fourth vertex returns nonignored after another real vertex and positive physical time"),bFourthReturned);
            bool bThirdProgressResolution=false;
            for(int32 Index=0;Index<Trace.Count;++Index)
            {
                const auto& Event=Trace.Events[Index];
                if(!Event.bCompleted||Event.bIgnored||Event.Corner<0||Event.TOI<=0||!(Event.TimePassed<Context.PhysicalDeltaTime))continue;
                int32 PriorCount=0,LastIndex=-1;float LastTime=-1;bool bAdvancing=true;
                for(int32 Prior=0;Prior<Index;++Prior)
                    if(Trace.Events[Prior].bCompleted&&!Trace.Events[Prior].bIgnored&&Trace.Events[Prior].Corner==Event.Corner)
                    {
                        bAdvancing=bAdvancing&&Trace.Events[Prior].TimePassed>LastTime;
                        LastTime=Trace.Events[Prior].TimePassed;LastIndex=Prior;++PriorCount;
                    }
                bool bOtherBetween=false;
                for(int32 Between=LastIndex+1;LastIndex>=0&&Between<Index;++Between)
                    bOtherBetween=bOtherBetween||(Trace.Events[Between].bCompleted&&!Trace.Events[Between].bIgnored&&Trace.Events[Between].Corner!=Event.Corner);
                if(PriorCount>=2&&bAdvancing&&bOtherBetween&&Event.TimePassed>LastTime)bThirdProgressResolution=true;
            }
            TestTrue(TEXT("Stage02 seed: exact identity resolves a third time nonignored after another vertex at strictly advancing actual time"),!Trace.Overflow&&bThirdProgressResolution);
            }
        }
        const SKinematic End = Body.State;
        const double Dt = Context.PhysicalDeltaTime, Gravity = Body.GetNominalGravityAcceleration().Size();
        const auto Energy = [&Body, Gravity](const SKinematic& K)
        {
            // Uniform box: spin energy on its own axes, height energy from the floor.
            const FVector E = Body.Config.BoxExtent, W = K.Rotation.UnrotateVector(K.AngularVelocity);
            return Body.Config.Mass * (.5 * K.Velocity.SizeSquared() + Gravity * K.Location.Z +
                ((E.Y * E.Y + E.Z * E.Z) * W.X * W.X + (E.X * E.X + E.Z * E.Z) * W.Y * W.Y + (E.X * E.X + E.Y * E.Y) * W.Z * W.Z) / 6);
        };
        const double Before = Energy(Start), After = Energy(End), Reach = Body.Config.BoxExtent.Size();
        const double SideChange = FVector2D(End.Velocity - Start.Velocity).Size();
        AddInfo(FString::Printf(TEXT("[Stage02End] Together=%d Events=%d Limit=%d LowestClearance=%.17g EnergyChange=%.17g SideChange=%.17g Z=%.17g V=(%.17g,%.17g,%.17g) W=(%.17g,%.17g,%.17g)"),
            TogetherAfter, Trace.Count, Bridge->GetLastStepDiagnostics().bIterationLimitReached ? 1 : 0, Body.MinimumClearance, After - Before, SideChange, double(End.Location.Z),
            double(End.Velocity.X), double(End.Velocity.Y), double(End.Velocity.Z), double(End.AngularVelocity.X), double(End.AngularVelocity.Y), double(End.AngularVelocity.Z)));
        for (int32 Index = 0; Index < Trace.Count; ++Index) TestFalse(TEXT("Stage02 seed: no corner is ignored"), Trace.Events[Index].bIgnored);
        TestFalse(TEXT("Stage02 seed: the step ends within its iteration budget"), Bridge->GetLastStepDiagnostics().bIterationLimitReached);
        TestTrue(TEXT("Stage02 seed: no corner enters the floor at any moment of the step"), Body.MinimumClearance >= -.001);
        TestTrue(TEXT("Stage02 seed: contacts without bounce add no energy"), After <= Before + 1e-6 * FMath::Abs(Before));
        TestTrue(TEXT("Stage02 seed: sideways speed changes by no more than friction allows"),
            SideChange <= Body.Config.DynamicFriction * (Gravity * Dt + FMath::Abs(double(Start.Velocity.Z))));
        if (TogetherAfter == 0) CornerByCorner = End;
        else
        {
            TestTrue(TEXT("Stage02 seed: the joint answer needs no more contacts"), Trace.Count <= 6);
            TestTrue(TEXT("Stage02 seed: the joint answer ends at the same place"), FVector::Distance(End.Location, CornerByCorner.Location) <= .01);
            TestTrue(TEXT("Stage02 seed: the joint answer ends with every corner at the same speed within 1 cm/s"),
                (End.Velocity - CornerByCorner.Velocity).Size() + Reach * (End.AngularVelocity - CornerByCorner.AngularVelocity).Size() <= 1);
        }
        }
    }
    // Complement the real dispatch oracle with the existing four-hit fallback:
    // exact native vertex/face arrivals are the sole exemption; every other
    // component policy still ignores after its fourth accepted contact.
    if(SelectedCell.IsEmpty())
    for(int32 PolicyCase=0;PolicyCase<11;++PolicyCase)
    {
        AActor* PolicyActor=World->SpawnActor<AActor>();
        FBoxLawBody Body(*PolicyActor);
        ON_SCOPE_EXIT { PolicyActor->Destroy(); };
        UBoxComponent* PolicySurface=NewObject<UBoxComponent>(PolicyActor);
        PolicyActor->AddInstanceComponent(PolicySurface);
        PolicySurface->SetMobility(EComponentMobility::Static);
        PolicySurface->SetCollisionObjectType(PolicyCase==7?ECC_WorldDynamic:ECC_WorldStatic);
        Body.SetStaticCollisionWorldForFrame(PolicyCase==8?nullptr:Bridge->GetStaticCollisionWorld(),FCanonicalFrameContext(0).PhysicalDeltaTime);
        SHitResult Hit;Hit.bBlockingHit=true;Hit.Component=PolicySurface;Hit.TOI=PolicyCase==1?0.f:.001f;
        Hit.SourceId=1;Hit.SurfaceId=2;Hit.ContactFeatureThis=Speed::EContactFeatureKind::Vertex;
        Hit.ContactFeatureIndexThis=0;Hit.ContactFeatureOther=Speed::EContactFeatureKind::Face;
        if(PolicyCase==2)Hit.bSurfaceNormalMayVary=true;
        if(PolicyCase==3)Hit.GeometricErrorBoundCm=.001f;
        if(PolicyCase==4)Hit.SourceId=0;
        if(PolicyCase==5){Hit.bStartPenetrating=true;Hit.PenetrationDepth=.001f;}
        if(PolicyCase==6)Hit.ContactFeatureOther=Speed::EContactFeatureKind::Edge;
        if(PolicyCase==9)Hit.SurfaceId=0;
        if(PolicyCase==10)Hit.ContactFeatureThis=Speed::EContactFeatureKind::Face;
        for(int32 Contact=0;Contact<3;++Contact){Body.Box->SetFutureHit(Hit);Body.Box->AcceptHit();}
        TestFalse(TEXT("legacy component policy does not ignore before fourth acceptance"),static_cast<const USSubBody*>(Body.Box)->ComponentHasBeenIgnored(*PolicySurface));
        Body.Box->SetFutureHit(Hit);Body.Box->AcceptHit();
        const bool bExactNative=PolicyCase<2;
        TestEqual(TEXT("fourth acceptance preserves exact-only exemption and every legacy fallback"),static_cast<const USSubBody*>(Body.Box)->ComponentHasBeenIgnored(*PolicySurface),!bExactNative);
        if(bExactNative)
        {
            SHitResult Ordinary=Hit;Ordinary.bSurfaceNormalMayVary=true;
            Body.Box->SetFutureHit(Ordinary);Body.Box->AcceptHit();
            TestTrue(TEXT("exact exemption keeps contact count so a later ordinary contact still ignores"),static_cast<const USSubBody*>(Body.Box)->ComponentHasBeenIgnored(*PolicySurface));
        }
        else
        {
            SHitResult Later=Hit;Later.bSurfaceNormalMayVary=false;Later.GeometricErrorBoundCm=0;
            Later.SourceId=1;Later.SurfaceId=2;Later.bStartPenetrating=false;Later.PenetrationDepth=0;
            Later.ContactFeatureOther=Speed::EContactFeatureKind::Face;
            Body.Box->SetFutureHit(Later);Body.Box->AcceptHit();
            TestTrue(TEXT("later exact-looking acceptance never removes prior ignored membership"),static_cast<const USSubBody*>(Body.Box)->ComponentHasBeenIgnored(*PolicySurface));
        }
    }
	// Regression at the actual Box -> owner integration boundary, rather than
	// another call to the stand-alone reaction helper. Only INITIAL geometry is
	// authored here. All measured reactions use a fresh finite provider witness.
	if (SelectedCell.IsEmpty())
	for (int32 ExpectedPoints : { 1, 2 })
	for (double Sign : { -1.0, 1.0 })
	for (float Friction : { 0.0f, 0.3f })
	{
		AActor* SlidingActor = World->SpawnActor<AActor>();
		ON_SCOPE_EXIT { SlidingActor->Destroy(); };
		FBoxLawBody Body(*SlidingActor, Friction);
		const float Dt = FCanonicalFrameContext(0).PhysicalDeltaTime;
		Body.SetStaticCollisionWorldForFrame(Bridge->GetStaticCollisionWorld(), Dt);
		Body.State.Rotation = FQuat(FVector::ForwardVector, 0.2);
		if (ExpectedPoints == 1)
			Body.State.Rotation = FQuat(FVector::RightVector, 0.13) * Body.State.Rotation;
		// Configure a legal initial exterior pose; no correction is applied in
		// response to a measured force or after integration begins.
		Body.State.Location.Z -= Body.Clearance();
		Body.State.Location.Z += 8 * DBL_EPSILON * 120;
		Body.State.Velocity = FVector(Sign * 450, 0, 0);
		Body.State.Acceleration = Body.GetNominalGravityAcceleration();
		Body.UpdateSubBodiesKinematics();
		const SKinematic Initial = Body.State;
		FVector Corners[8];double Lowest = DBL_MAX;
		for (int32 Corner = 0; Corner < 8; ++Corner)
		{
			const FVector E = Body.Config.BoxExtent;
			const FVector Local((Corner & 1) ? E.X : -E.X,
				(Corner & 2) ? E.Y : -E.Y, (Corner & 4) ? E.Z : -E.Z);
			Corners[Corner] = Initial.Location + Initial.Rotation.RotateVector(Local);
			Lowest = FMath::Min(Lowest, Corners[Corner].Z);
		}
		TArray<FVector> Points;
		for (const FVector& Point : Corners) if (Point.Z == Lowest) Points.Add(Point);
		if (!TestEqual(TEXT("partial sliding fixture has the authored vertex/edge"), Points.Num(), ExpectedPoints)) return false;
		Speed::Analytic::FWorldQuery Ray;
		Ray.Shape = Speed::Analytic::EQueryShape::Ray;
		Ray.Start = Points[0] + FVector(0, 0, .01);
		Ray.End = Points[0] - FVector(0, 0, .01);
		Ray.RequiredSourceId = 1; Ray.RequiredSurfaceId = 2;
		Ray.bAuthorityOnly = true; Ray.bIncludeCompactPatches = true;
		Ray.DomainTolerance = 0; Ray.InitialOverlapTolerance = 0;
		const auto Witness = Bridge->GetStaticCollisionWorld()->SweepSingle(Ray);
		if (!TestTrue(TEXT("partial sliding support has a fresh exact finite face witness"),
			Witness.bHit && !Witness.bStartPenetrating && !Witness.bSurfaceNormalMayVary &&
			Witness.GeometricErrorBoundCm == 0 && Witness.SurfaceFeatureKind == Speed::EContactFeatureKind::Face &&
			Witness.Normal == FVector::UpVector)) return false;
		Body.Box->SetFutureHit(SHitResult::FromAnalyticHit(Witness, 0, Floor));
		Body.Box->AcceptHit(); // Genuine current provider contact, no response/pose mutation.
		FVector Linear, Angular;
		Body.GetStaticContactAcceleration(Linear, Angular);
		const FString Label = FString::Printf(TEXT("partial sliding points%d sign%.0f mu%.1f"), ExpectedPoints, Sign, double(Friction));
		TestTrue(Label + TEXT(": reaction query preserves pose and velocity"),
			Body.State.Location == Initial.Location && Body.State.Rotation == Initial.Rotation &&
			Body.State.Velocity == Initial.Velocity && Body.State.AngularVelocity == Initial.AngularVelocity);
		TestTrue(Label + TEXT(": normal pressure remains non-attractive"), Linear.Z > 0);
		for (const FVector& Point : Points)
		{
			// Initial spin is zero, so this independently checks the actual
			// acceleration-level reaction on every geometrically supplied row.
			const FVector AP = Initial.Acceleration + Linear + FVector::CrossProduct(Angular, Point - Initial.Location);
			TestTrue(Label + TEXT(": coupled contact normal acceleration balances"), FMath::Abs(AP.Z) < 1.e-7);
		}
		if (Friction == 0)
			TestTrue(Label + TEXT(": frictionless contact retains zero tangent reaction"), Linear.X == 0 && Linear.Y == 0);
		else
		{
			TestTrue(Label + TEXT(": established partial slip has dissipative continuous traction"),
				FVector::DotProduct(Linear, Initial.Velocity) < 0);
			TestTrue(Label + TEXT(": total traction stays in the Coulomb cone"),
				FVector(Linear.X, Linear.Y, 0).Size() <= double(Friction) * Linear.Z + 1.e-7);
			Body.IntegrateKinematics(Dt);
			TestTrue(Label + TEXT(": real owner integration reduces the signed slip"),
				Sign * Body.State.Velocity.X < 450 && Sign * Body.State.Velocity.X > 0);
		}
	}
	{
		AActor* GuardActor = World->SpawnActor<AActor>();
		ON_SCOPE_EXIT { GuardActor->Destroy(); };
		FBoxLawBody Body(*GuardActor, 0); // Frictionless speed at the cap is still admissible.
		TestFalse(TEXT("an isolated box has no foreign support constraint"),
			Body.HasActivePhysicalConstraintsOtherThan(Body.Box));
		FPhysicalContactConstraint Contact;
		Contact.Normal = FVector::UpVector;
		Contact.OtherComponent = Floor;
		Contact.SourceSubBody = Body.Box;
		Body.RegisterPhysicalConstraint(Contact);
		TestFalse(TEXT("its own contact does not exclude an isolated box solve"),
			Body.HasActivePhysicalConstraintsOtherThan(Body.Box));
		Body.ClearPhysicalConstraints();
		Contact.SourceSubBody = NewObject<UBoxSubBody>(GuardActor);
		Body.RegisterPhysicalConstraint(Contact);
		TestTrue(TEXT("another sub-body's live support requires a coupled solve"),
			Body.HasActivePhysicalConstraintsOtherThan(Body.Box));
		TestTrue(TEXT("a wheel on a surface that does not move holds the owner"),
			Body.HasFixedConstraintsOtherThan(Body.Box));
		USphereSubBody* Ball = NewObject<USphereSubBody>(GuardActor);
		Ball->SetMobility(EComponentMobility::Movable);
		Body.ClearPhysicalConstraints();
		Contact.OtherComponent = Ball;
		Body.RegisterPhysicalConstraint(Contact);
		TestTrue(TEXT("a ball on another sub-body is an active constraint"),
			Body.HasActivePhysicalConstraintsOtherThan(Body.Box));
		TestFalse(TEXT("a ball on another sub-body does not hold the owner"),
			Body.HasFixedConstraintsOtherThan(Body.Box));
		Contact.OtherComponent = Floor;
		Body.ClearPhysicalConstraints();
		TestFalse(TEXT("released support cannot keep the isolated solve disabled"),
			Body.HasActivePhysicalConstraintsOtherThan(Body.Box));
		Body.MaxLinearSpeed = 2300;
		const float Dt = FCanonicalFrameContext(0).PhysicalDeltaTime;
		Body.SetStaticCollisionWorldForFrame(Bridge->GetStaticCollisionWorld(), Dt);
		for (int32 Face = 0; Face < 6; ++Face)
		{
			FVector FaceNormal = FVector::ZeroVector;
			FaceNormal[Face / 2] = Face % 2 ? 1.0 : -1.0;
			Body.State.Rotation = FQuat::FindBetweenNormals(FaceNormal, FVector::DownVector);
			Body.State.Location = FVector(0, 0, Body.Config.BoxExtent[Face / 2] + 2 * DBL_EPSILON * 120);
			Body.State.Velocity = FVector(2300, 0, 0);
			Body.State.Acceleration = Body.GetNominalGravityAcceleration();
			TestTrue(TEXT("speed cap must not include gravity already opposed by exact face support"),
				Body.IsSpeedLimitPreservedByExactSupport(Dt));
		}
		const SKinematic Supported = Body.State;
		for (const double Yaw : { 0.0, 40.0, 80.0 })
		{
			const FQuat Local = FRotator(-.55, 0, 0).Quaternion();
			const FQuat Owner = FRotator(0, Yaw, 0).Quaternion() * Supported.Rotation * Local.Inverse();
			FVector Direction = (Owner * Local).RotateVector(FVector::ForwardVector);
			Direction.Z = 0; Direction.Normalize();
			Body.State.Velocity = Direction * 2300;
			TestTrue(FString::Printf(TEXT("supported speed cap heading=%.0f squared_speed=%.17g"), Yaw, Body.State.Velocity.SizeSquared()),
				Body.IsSpeedLimitPreservedByExactSupport(Dt));
		}
		Body.State = Supported;
		Body.State.Location.X = Plane.HalfExtents.X + 100;
		TestFalse(TEXT("support outside the finite provider cannot bypass the speed cap"), Body.IsSpeedLimitPreservedByExactSupport(Dt));
		Body.State = Supported; Body.State.Velocity.Z = 1;
		TestFalse(TEXT("a separating impulse releases supported speed admission"), Body.IsSpeedLimitPreservedByExactSupport(Dt));
		Body.State = Supported; Body.State.AngularVelocity.X = 1.e-8;
		TestFalse(TEXT("a finite spin cannot be snapped by supported speed admission"), Body.IsSpeedLimitPreservedByExactSupport(Dt));
		Body.State = Supported; Body.State.Acceleration.X = 1;
		TestFalse(TEXT("uncertified tangential load retains ordinary speed limiting"), Body.IsSpeedLimitPreservedByExactSupport(Dt));
		Body.State = Supported;
		Body.SetStaticCollisionWorldForFrame(Bridge->GetStaticCollisionWorld(), Dt * .5f);
		TestFalse(TEXT("a shorter certified horizon cannot authorize a full-frame speed bypass"), Body.IsSpeedLimitPreservedByExactSupport(Dt));
		Body.SetStaticCollisionWorldForFrame(Bridge->GetStaticCollisionWorld(), Dt);
		Body.MaxLinearSpeed = 2200;
		TestFalse(TEXT("an already excessive velocity still requires the speed cap"), Body.IsSpeedLimitPreservedByExactSupport(Dt));
	}
	// Independent covariance check: apply a world torque by unrotating it to
	// principal box axes, applying the diagonal tensor, and rotating it back.
	// This avoids assuming an FMatrix row/column convention in the oracle.
	{
		AActor* InertiaActor = World->SpawnActor<AActor>();
		ON_SCOPE_EXIT { InertiaActor->Destroy(); };
		for (const FQuat& LocalQ : { FQuat::Identity, FRotator(20, 30, 40).Quaternion() })
		{
			FBoxLawGeometry Geometry;
			Geometry.LocalRotation = LocalQ;
			FBoxLawBody Body(*InertiaActor, .5f, Geometry);
			const FVector E = Geometry.Extent;
			// Test the frame conversion independently of the existing float
			// material/inertia initialization, whose representable values are inputs.
			const FVector Principal = Speed::SBox::ComputeInertiaTensor(E, Geometry.Mass);
			const FVector Diagonal(1.0 / Principal.X, 1.0 / Principal.Y, 1.0 / Principal.Z);
			for (const FRotator& Angles : { FRotator(0, 45, 0), FRotator(40, 30, 20),
				FRotator(89.9999, 30, 40), FRotator(-89.9999, -30, -40) })
			{
				Body.State.Rotation = Angles.Quaternion();
				const FQuat Q = Body.State.Rotation * LocalQ;
				for (const FVector& Torque : { FVector(10000, 0, 0), FVector(0, 10000, 0), FVector(0, 0, 10000) })
				{
					const FVector Expected = Q.RotateVector(Diagonal * Q.UnrotateVector(Torque));
					const FVector Actual = Body.Box->ComputeWorldInvInertiaTensor().TransformVector(Torque);
					TestTrue(TEXT("world inverse inertia rotates torque through principal axes without Euler loss"),
						Actual.Equals(Expected, 256 * DBL_EPSILON * FMath::Max(1.0, Expected.Size())));
					const FVector LocalExpected = LocalQ.RotateVector(Diagonal * LocalQ.UnrotateVector(Torque));
					const FVector LocalActual = Body.Box->ComputeChassisLocalInvInertiaTensor().TransformVector(Torque);
					TestTrue(TEXT("chassis inverse inertia respects the local box rotation"),
						LocalActual.Equals(LocalExpected, 256 * DBL_EPSILON * FMath::Max(1.0, LocalExpected.Size())));
				}
			}
		}
	}

	struct FCell
	{
		FString Name;
		FQuat Rotation;
		FVector Velocity = FVector::ZeroVector;
		double CenterHeight = 100;
		bool bSlide = false;
		float Friction = 0;
		FVector Spin = FVector::ZeroVector;
		FBoxLawGeometry Geometry;
		FVector CenterXY = FVector::ZeroVector;
		double FloorZ = 0;
		bool bLateFeasibility = false;
		bool bDuplicateSupport = false;
		int32 ExpectedFaceAxis = INDEX_NONE;
	};
	TArray<FCell> Cells;
	Cells.Add({ TEXT("normal-drop-roof"), FRotator(0, 0, 180).Quaternion() });
	Cells.Add({ TEXT("tilted-drop"), FRotator(20, 0, 160).Quaternion() });
	Cells.Add({ TEXT("roll-drop"), FRotator(0, 0, 160).Quaternion() });
	Cells.Add({ TEXT("pitch-drop"), FRotator(20, 0, 180).Quaternion() });
	Cells.Add({ TEXT("rotation-only-first-contact"), FRotator(0, 0, 180).Quaternion(), FVector::ZeroVector,
		20.5, false, 0.5f, FVector(4, 0, 0) });
	const FRotator Faces[] = { FRotator(0, 0, 180), FRotator::ZeroRotator,
		FRotator(90, 0, 0), FRotator(-90, 0, 0), FRotator(0, 0, 90), FRotator(0, 0, -90) };
	const double FaceHeights[] = { 20, 20, 60, 60, 40, 40 };
	for (int32 Face = 0; Face < 6; ++Face)
	{
		// A central, face-parallel, non-spinning drop must acquire that very
		// face. Unlike a vehicle, no recovery policy can prefer another face.
		FCell Aligned;
		Aligned.Name = FString::Printf(TEXT("six-face-aligned-drop%d"), Face);
		Aligned.Rotation = Faces[Face].Quaternion();
		Aligned.CenterHeight = FaceHeights[Face] + 30;
		Aligned.ExpectedFaceAxis = Face < 2 ? 2 : Face < 4 ? 0 : 1;
		Cells.Add(Aligned);
		for (int32 TiltAxis = 0; TiltAxis < 2; ++TiltAxis)
		for (double Tilt : { 20.0, 40.0, 80.0 })
		for (double Spin : { 0.0, 2.0, 4.0 })
		{
			FCell Perturbed = Aligned;
			Perturbed.Name = FString::Printf(TEXT("six-face-acquisition%d-axis%d-tilt%.0f-spin%.0f"), Face, TiltAxis, Tilt, Spin);
			const FVector Axis = TiltAxis == 0 ? FVector::ForwardVector : FVector::RightVector;
			Perturbed.Rotation = FQuat(Axis, FMath::DegreesToRadians(Tilt)) * Aligned.Rotation;
			Perturbed.Spin = Axis * Spin;
			const FVector E = Perturbed.Geometry.Extent;
			const FQuat Q = Perturbed.Rotation;
			Perturbed.CenterHeight = 30 + FMath::Abs(Q.GetAxisX().Z) * E.X +
				FMath::Abs(Q.GetAxisY().Z) * E.Y + FMath::Abs(Q.GetAxisZ().Z) * E.Z;
			// A finite perturbation may physically tip onto another face. Its
			// terminal face must satisfy the same generic geometric certificate.
			Perturbed.ExpectedFaceAxis = INDEX_NONE;
			Cells.Add(Perturbed);
		}
	}
	for (int32 Face = 0; Face < 6; ++Face)
	for (double Heading : { 0.0, 40.0, 80.0 })
	for (double Speed : { -1400.0, 1400.0, 2300.0 })
	{
		const FQuat Yaw = FRotator(0, Heading, 0).Quaternion();
		Cells.Add({ FString::Printf(TEXT("slide-face%d-yaw%.0f-speed%.0f"), Face, Heading, Speed),
			(Yaw * Faces[Face].Quaternion()).GetNormalized(), Yaw.RotateVector(FVector(Speed, 0, 0)), FaceHeights[Face], true });
	}
	for (double Heading : { 0.0, 40.0, 80.0 })
	for (double Speed : { 1.0, 100.0, -1400.0, 1400.0, 2300.0 })
	{
		const FQuat Yaw = FRotator(0, Heading, 0).Quaternion();
		Cells.Add({ FString::Printf(TEXT("coulomb-slide-roof-yaw%.0f-speed%.0f"), Heading, Speed),
			(Yaw * Faces[0].Quaternion()).GetNormalized(), Yaw.RotateVector(FVector(Speed, 0, 0)), 20, true, 0.5f });
	}
	// Separate local geometry/COM from every vehicle mechanism. Unequal box,
	// non-grid local inclination and displaced mass are generic rigid-body inputs.
	for (int32 Face = 0; Face < 6; ++Face)
	{
		FCell Cell;
		Cell.Name = FString::Printf(TEXT("offset-com-drop-face%d"), Face);
		Cell.Geometry = { FVector(79, 52, 19), FVector(-5, 0, 37), FVector(-16, 0, 22),
			FRotator(-.55, 0, 0).Quaternion(), .3f };
		Cell.Rotation = Faces[Face].Quaternion() * Cell.Geometry.LocalRotation.Inverse();
		const int32 Axis = Face < 2 ? 2 : Face < 4 ? 0 : 1;
		Cell.CenterHeight = Cell.Geometry.Extent[Axis] + 30;
		Cells.Add(Cell);
	}
	for (double Height : { 0.0, -0.0035156249068749703 })
	for (int32 Heading = 0; Heading < 2; ++Heading)
	for (bool bLate : { false, true })
	{
		FCell Cell;
		Cell.Name = FString::Printf(TEXT("high-mass-material-local-roof%d-floor%.6f-late%d"), Heading, Height, bLate ? 1 : 0);
		Cell.Geometry = { FVector(78.79f, 52.30f, 19.14f), FVector(-5.19f, 0, 36.51f), FVector(-16, 0, 22),
			FRotator(-.55, 0, 0).Quaternion(), .3f, 1000, .3f, 10 };
		Cell.Rotation = FRotator(0, Heading * 180.0, 0).Quaternion() *
			FQuat::FindBetweenNormals(FVector::UpVector, FVector::DownVector) * Cell.Geometry.LocalRotation.Inverse();
		Cell.CenterHeight = Cell.Geometry.Extent.Z + 30;
		Cell.CenterXY = FVector(-3000, 1500, 0);
		Cell.FloorZ = Height;
		Cell.bLateFeasibility = bLate;
		Cells.Add(Cell);
	}
	// Arrival phase and an inactive angular ceiling cannot choose the final
	// geometric equilibrium. Cover both without any vehicle helper in the loop.
	const FCell PhaseBase = Cells.Last();
	FCell Duplicate = PhaseBase;
	Duplicate.Name = TEXT("duplicate-coplanar-provider");
	Duplicate.bDuplicateSupport = true;
	Cells.Add(Duplicate);
	for (float Cap : { 5.5f, 100.f })
	for (double PhaseGap : { 0.0, .1, .2, .3, .4, .5 })
	{
		FCell Cell = PhaseBase;
		Cell.Name = FString::Printf(TEXT("arrival-phase-gap%.1f-cap%.1f"), PhaseGap, Cap);
		Cell.Geometry.MaxAngularSpeed = Cap;
		Cell.CenterHeight += PhaseGap;
		Cells.Add(Cell);
	}
	TArray<SKinematic> SingleProviderTrace;
	int32 ExecutedCells = 0;
	for (int32 Cell = 0; Cell < Cells.Num(); ++Cell)
	{
		const FCell& Fixture = Cells[Cell];
		if (!SelectedCell.IsEmpty() && Fixture.Name != SelectedCell) continue;
		++ExecutedCells;
		if (Data->Planes[0].Origin.Z != Fixture.FloorZ || Data->Planes.Num() != (Fixture.bDuplicateSupport ? 2 : 1))
		{
			// Replace the immutable world between isolated cells, never during a
			// physical frame. This retains both grid-aligned and off-grid floors.
			auto NewData = MakeShared<Speed::Analytic::FAnalyticWorldData>();
			Plane.Origin.Z = Fixture.FloorZ;
			NewData->Planes.Add(Plane);
			if (Fixture.bDuplicateSupport)
			{
				auto DuplicatePlane = Plane;
				DuplicatePlane.FeatureId = 5;
				DuplicatePlane.PrimitiveId = 6;
				NewData->Planes.Add(DuplicatePlane);
			}
			if (!TestTrue(TEXT("translated finite plane validates"), NewData->FinalizeAndValidate())) return false;
			Data = NewData;
			Bridge->AnalyticWorldData = Data;
			Bridge->SimulationWorld.SetStaticCollisionWorld(MakeUnique<Speed::FAnalyticStaticCollisionWorld>(*Data));
		}
		AActor* Actor = World->SpawnActor<AActor>();
		FBoxLawBody Body(*Actor, Fixture.bSlide ? Fixture.Friction : Fixture.Geometry.Friction, Fixture.Geometry);
		Body.FloorZ = Fixture.FloorZ;
		Body.bLateFeasibilityPass = Fixture.bLateFeasibility;
		Body.State.Rotation = Fixture.Rotation;
		Body.State.Location = FVector(Fixture.CenterXY.X, Fixture.CenterXY.Y, Fixture.CenterHeight + Fixture.FloorZ) +
			Fixture.Rotation.RotateVector(Fixture.Geometry.COM - Fixture.Geometry.Offset);
		Body.State.Velocity = Fixture.Velocity;
		Body.State.AngularVelocity = Fixture.Spin;
		// Inputs enter the physical test on the existing canonical velocity grid.
		// Quantize once before observation, not after a measured force-free step.
		SKinematic CanonicalInput = Body.State;
		CanonicalInput.Quantize(Body.State.Rotation);
		Body.State.Velocity = CanonicalInput.Velocity;
		const FVector InitialVelocity = Body.State.Velocity;
		if (Fixture.bSlide)
		{
			// Initial representability only; observation never moves a sliding body.
			Body.State.Location.Z += 2.0 * DBL_EPSILON * 120.0;
			Body.TraceSamples = 32;
		}
		Body.PreviousRotation = Body.State.Rotation;
		Bridge->AddComponent(Body);
		ON_SCOPE_EXIT { Bridge->RemoveComponent(Body); Actor->Destroy(); };
		int32 StableFrames = 0;
		const int32 FrameCount = Fixture.bSlide ? 900 : 3000;
		double MaxHeightError = 0, MaxRotationError = 0, MaxVelocityError = 0;
		double MinimumForwardSpeed = InitialVelocity.Size();
		int32 BudgetExhaustions = 0;
		int32 DuplicateTrajectoryDifferences = 0;
		for (int32 Frame = 0; Frame < FrameCount; ++Frame)
		{
			if (ContactDebug) ContactDebug->Set(((Fixture.Name == TEXT("roll-drop") && Frame >= 159 && Frame <= 164) ||
				(Fixture.bLateFeasibility && Frame >= 89 && Frame <= 139) ||
				((!SelectedCell.IsEmpty() || Fixture.Name == TEXT("six-face-acquisition1-axis1-tilt80-spin0")) && Frame >= 2979)) ? 1 : 0, ECVF_SetByCode);
			const FCanonicalFrameContext Context(Frame);
			Speed::Analytic::FStaticWorldQueryAudit::BeginFrame(Frame, &Data.Get(), Bridge);
			Bridge->PrepareCanonicalFrame(Context);
			Bridge->Step(Context.PhysicalDeltaTime, Context.SimTime, Frame);
			BudgetExhaustions += Bridge->GetLastStepDiagnostics().bIterationLimitReached ? 1 : 0;
			Speed::Analytic::FStaticWorldQueryAudit::EndFrame();
			if (Fixture.Name == PhaseBase.Name) SingleProviderTrace.Add(Body.State);
			if (Fixture.bDuplicateSupport && SingleProviderTrace.IsValidIndex(Frame))
			{
				const SKinematic& Reference = SingleProviderTrace[Frame];
				DuplicateTrajectoryDifferences += Body.State.Location != Reference.Location ||
					Body.State.Rotation != Reference.Rotation || Body.State.Velocity != Reference.Velocity ||
					Body.State.AngularVelocity != Reference.AngularVelocity ? 1 : 0;
			}
			Speed::FBoxRestingSupport Support;
			const bool bSupported = Body.Box->EvaluateStaticRestingSupport(*Bridge->GetStaticCollisionWorld(), Body.GetNominalGravityAcceleration(), Support);
			StableFrames = bSupported && Body.State.Velocity.Z == 0 && Body.State.AngularVelocity.IsZero() ? StableFrames + 1 : 0;
			if (Fixture.bSlide)
			{
				MaxHeightError = FMath::Max(MaxHeightError, FMath::Abs(Body.State.Location.Z - Fixture.CenterHeight));
				const double Sign = (Body.State.Rotation | Fixture.Rotation) < 0 ? -1.0 : 1.0;
				MaxRotationError = FMath::Max(MaxRotationError, (Body.State.Rotation - Sign * Fixture.Rotation).SizeSquared());
				MaxVelocityError = FMath::Max(MaxVelocityError, (Body.State.Velocity - InitialVelocity).Size());
				MinimumForwardSpeed = FMath::Min(MinimumForwardSpeed, FVector::DotProduct(Body.State.Velocity, InitialVelocity.GetSafeNormal()));
			}
		}
		AddInfo(FString::Printf(TEXT("box-law cell=%s stable_frames=%d min_gap=%.17g final_gap=%.17g speed=%.17g spin=%.17g samples=%u height_error=%.17g rotation_error=%.17g velocity_error=%.17g"),
			*Fixture.Name, StableFrames, Body.MinimumClearance, Body.Clearance(), Body.State.Velocity.Size(), Body.State.AngularVelocity.Size(), Body.IntegrationSamples,
			MaxHeightError, MaxRotationError, MaxVelocityError));
		if (!Fixture.bSlide) AddInfo(FString::Printf(TEXT("box-law final_orientation cell=%s z=%.17g q=%s"),
			*Fixture.Name, double(Body.State.Location.Z), *Body.State.Rotation.ToString()));
		TestTrue(Fixture.Name + TEXT(": converges to exact face support and holds for at least one second"), StableFrames >= 300);
		TestEqual(TEXT("later feasibility projection preserves passive support without a new impulse"), Body.PassiveProjectionFailures, 0u);
		TestTrue(Fixture.Name + TEXT(": no observed integration or canonical state penetrates the plane"), Body.MinimumClearance >= 0);
		TestEqual(Fixture.Name + TEXT(": support events never exhaust the canonical solver budget"), BudgetExhaustions, 0);
		if (Fixture.ExpectedFaceAxis != INDEX_NONE)
		{
			const FVector TargetNormal = Fixture.Rotation.UnrotateVector(FVector::UpVector);
			const FVector FinalNormal = Body.State.Rotation.RotateVector(TargetNormal);
			TestTrue(Fixture.Name + TEXT(": acquires the selected face without a preferred-face policy"),
				FinalNormal.Equals(FVector::UpVector, 64 * DBL_EPSILON));
			TestTrue(Fixture.Name + TEXT(": final height is that face's geometric half-extent"),
				FMath::Abs(Body.State.Location.Z - Fixture.Geometry.Extent[Fixture.ExpectedFaceAxis]) <= 64 * DBL_EPSILON * 120);
		}
		if (Fixture.bDuplicateSupport)
		{
			TestEqual(TEXT("single-provider trajectory reference is complete"), SingleProviderTrace.Num(), FrameCount);
			TestEqual(TEXT("a coincident provider cannot mask a later vertex arrival or change the trajectory"), DuplicateTrajectoryDifferences, 0);
		}
		if (Fixture.bSlide)
		{
			TestEqual(TEXT("face support holds throughout flat-floor sliding"), StableFrames, FrameCount);
			TestTrue(TEXT("height is the selected face half-extent within transform roundoff"), MaxHeightError < 64 * DBL_EPSILON * 120);
			TestTrue(TEXT("zero-spin sliding preserves inclination and heading exactly"), MaxRotationError == 0);
			if (Fixture.Friction == 0)
				TestTrue(TEXT("frictionless sliding preserves canonical tangential velocity exactly"), MaxVelocityError == 0);
			else
			{
				TestTrue(TEXT("friction dissipates translation"), Body.State.Velocity.Size() < InitialVelocity.Size());
				TestTrue(TEXT("friction never reverses the slide"), MinimumForwardSpeed >= 0);
				if (InitialVelocity.Size() <= 100)
					TestTrue(TEXT("Coulomb sliding reaches exact rest without sign reversal"), Body.State.Velocity.IsZero());
				if (InitialVelocity.Size() < 2)
				{
					const FVector ExpectedDisplacement = InitialVelocity * (InitialVelocity.Size() / (2 * Fixture.Friction * 650));
					const FVector ActualDisplacement(Body.State.Location.X, Body.State.Location.Y, 0);
					TestTrue(TEXT("within-frame stop has the analytic Coulomb stopping distance"), ActualDisplacement.Equals(ExpectedDisplacement, 1.e-12));
				}
			}
		}
	}
	TestEqual(TEXT("all requested canonical cells were executed"), ExecutedCells,
		SelectedCell.IsEmpty() ? Cells.Num() : 1);
	return true;
}

// Source91: new exact registrations, not qualification of any older draft.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FMotionInitialization91Test,
    "IAmSpeed.AnalyticWorld.MotionLimits.InitializationAndImmutableTransfer",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FMotionInitialization91Test::RunTest(const FString&)
{
    const UWorld::InitializationValues options=UWorld::InitializationValues().AllowAudioPlayback(false)
        .CreatePhysicsScene(false).RequiresHitProxies(false).CreateNavigation(false)
        .CreateAISystem(false).ShouldSimulatePhysics(false).SetTransactional(false);
    UWorld* world=UWorld::CreateWorld(EWorldType::EditorPreview,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&options);
    if(!TestNotNull(TEXT("actual Initialize test world"),world))return false;
    ON_SCOPE_EXIT{world->DestroyWorld(false);};
    AActor* actor=world->SpawnActor<AActor>();if(!TestNotNull(TEXT("actual body owner"),actor))return false;
    FBoxLawBody owner(*actor);
    auto policy=owner.Box->GetInheritedMotionPolicyValues91();
    TestTrue(TEXT("real Box Initialize captured existing default getters"),
        policy.Captured&&policy.ParentMaxV==10000.f&&policy.ParentMaxOmega==100.f);
    owner.MaxLinearSpeed=2300.f;owner.MaxAngularSpeed=5.5f;owner.Box->Initialize(&owner);
    policy=owner.Box->GetInheritedMotionPolicyValues91();
    TestTrue(TEXT("raw car policy captured without a new clamp"),policy.Captured&&policy.ParentMaxV==2300.f&&policy.ParentMaxOmega==5.5f);
    Speed::FPreparedNativeBodyBinding immutableRow;
    immutableRow.InheritedMotionPolicy91=policy;
    owner.MaxLinearSpeed=6000.f;owner.MaxAngularSpeed=7.54f;
    TestTrue(TEXT("later mode does not mutate the init-only policy"),
        Speed::SameInheritedMotionPolicy91(immutableRow.InheritedMotionPolicy91,owner.Box->GetInheritedMotionPolicyValues91()));
    owner.Box->Initialize(&owner);policy=owner.Box->GetInheritedMotionPolicyValues91();
    TestTrue(TEXT("a genuine reinitialization captures ball/mode values"),
        policy.ParentMaxV==6000.f&&policy.ParentMaxOmega==7.54f&&
        !Speed::SameInheritedMotionPolicy91(immutableRow.InheritedMotionPolicy91,policy));
    owner.MaxLinearSpeed=0;owner.MaxAngularSpeed=0;owner.Box->Initialize(&owner);
    policy=owner.Box->GetInheritedMotionPolicyValues91();
    TestTrue(TEXT("legitimate static zero/zero captured"),policy.Captured&&policy.ParentMaxV==0&&policy.ParentMaxOmega==0);
    owner.Box->Initialize(nullptr);TestFalse(TEXT("null parent remains unavailable"),owner.Box->GetInheritedMotionPolicyValues91().Captured);
    return !HasAnyErrors();
}
namespace MotionFixture91
{
namespace C=Speed::Analytic::Certified;
namespace A=AnalyticCertified;
inline Speed::Analytic::FWorldQuery Query(FVector3d start=FVector3d::ZeroVector,FVector3d end=FVector3d::ZeroVector)
{
    Speed::Analytic::FWorldQuery q;q.Shape=Speed::Analytic::EQueryShape::Sphere;
    q.Start=start;q.End=end;q.Rotation=FQuat4d::Identity;q.Radius=1.;
    q.DomainTolerance=0;q.InitialOverlapTolerance=0;return q;
}
inline C::FInheritedReachInput91 Input()
{
    C::FInheritedReachInput91 input;input.Available=true;
    input.Policy.Captured=true;input.Policy.ParentMaxV=2300.f;input.Policy.ParentMaxOmega=5.5f;
    input.Owner.Rotation=FQuat::Identity;input.Body.Rotation=FQuat::Identity;return input;
}
inline bool Scene(TArray<FVector3d> points,C::FIndexedIntervalUnionPtr& scene)
{
    TArray<C::FIntervalTensorSurface> surfaces;
    for(const auto& point:points){C::FIntervalTensorSurface s;s.DegreeU=0;s.DegreeV=0;s.ControlPoints.Add(C::Detail::Point(point));surfaces.Add(s);}
    C::FDistanceBudget work{256};return C::FIndexedIntervalUnion::Build(surfaces,work,scene)&&bool(scene);
}
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FMotionContainment91Test,
    "IAmSpeed.AnalyticWorld.MotionLimits.CompleteMotionContainmentAndModes",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FMotionContainment91Test::RunTest(const FString&)
{
    namespace C=Speed::Analytic::Certified;using E=C::EInheritedReach91;
    const auto original=Speed::CaptureFrameFloatingPointContext();Speed::FScopedFrameFloatingPointContext restore(original);std::fenv_t held;
    if(!TestTrue(TEXT("guarded RNE fixture"),original.bValid&&restore.IsApplied()&&std::feholdexcept(&held)==0&&std::fesetround(FE_TONEAREST)==0))return false;
    const uint32 controls=VectorGetControlRegister();
    for(uint32 flush:{0u,0x40u,0x8000u,0x8040u})
    {
        VectorSetControlRegister((controls&~uint32(0x8040))|flush);
        auto input=MotionFixture91::Input();input.Owner.Location=FVector(4,0,0);input.Body.Location=FVector(10,0,0);
        auto q=MotionFixture91::Query(input.Body.Location,FVector3d(11,0,0));auto physical=q;physical.Radius=.5;
        C::FIntervalPoint full,reach;
        if(!TestTrue(TEXT("complete literal query volume"),C::BuildFixedWorldQueryVolumeBounds(q,full)))return false;
        C::FDistanceBudget work{256};
        TestTrue(TEXT("complete chord is contained before any rejection"),
            C::BuildInheritedMotionReach91(input,q,physical,.01,0,full,work,reach)==E::Near&&work.Used==32);
        const double theoretical=10.+1.+.01*(2300.+5.5*(6.+3.));
        TestTrue(TEXT("COM arm is six, not origin arm ten"),
            reach.Axis[0].Upper>=theoretical&&reach.Axis[0].Upper<theoretical+.01);
        const double oldUpper=reach.Axis[0].Upper;
        input.Body.Location.Z=5;q=MotionFixture91::Query(input.Body.Location,input.Body.Location);physical=q;physical.Radius=.5;
        C::BuildFixedWorldQueryVolumeBounds(q,full);work={256};
        TestTrue(TEXT("actual spring/body displacement enlarges the arm"),
            C::BuildInheritedMotionReach91(input,q,physical,.01,0,full,work,reach)==E::Near&&reach.Axis[0].Upper>oldUpper);
        input.Owner.Velocity=FVector(2400,0,0);work={256};
        TestTrue(TEXT("outside captured policy keeps original path, debit retained"),
            C::BuildInheritedMotionReach91(input,q,physical,.01,0,full,work,reach)==E::Outside&&work.Used==32);
        input.Owner.Velocity=FVector::ZeroVector;input.Policy.ParentMaxV=0;input.Policy.ParentMaxOmega=0;
        input.Owner.Location=input.Body.Location;work={256};
        TestTrue(TEXT("stationary zero policy is not arithmetic Unknown"),
            C::BuildInheritedMotionReach91(input,q,physical,0.,0.,full,work,reach)==E::Near);
        q.End.X+=5;C::BuildFixedWorldQueryVolumeBounds(q,full);work={256};
        TestTrue(TEXT("Delta zero never truncates a full suspension probe"),
            C::BuildInheritedMotionReach91(input,q,physical,0.,0.,full,work,reach)==E::Outside&&work.Used==32);
        input.Policy.ParentMaxV=2300;input.Policy.ParentMaxOmega=5.5;
        full.Axis[0].Upper=1.e8;work={256};
        TestTrue(TEXT("uncovered curved/reference/rounded excursion retains original"),
            C::BuildInheritedMotionReach91(input,q,physical,.01,0.,full,work,reach)==E::Outside);
        input.Available=false;work={0};
        TestTrue(TEXT("unavailable before attempt consumes nothing"),
            C::BuildInheritedMotionReach91(input,q,physical,.01,0.,full,work,reach)==E::Invalid&&work.Used==0);
    }
    TestTrue(TEXT("all four FTZ/DAZ contexts restored"),restore.Restore());return !HasAnyErrors();
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FMotionBudget91Test,
    "IAmSpeed.AnalyticWorld.MotionLimits.StrictPartitionAndBudget",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FMotionBudget91Test::RunTest(const FString&)
{
    namespace C=Speed::Analytic::Certified;namespace A=AnalyticCertified;using E=C::EInheritedReach91;
    const auto original=Speed::CaptureFrameFloatingPointContext();Speed::FScopedFrameFloatingPointContext restore(original);std::fenv_t held;
    if(!TestTrue(TEXT("RNE fixture"),original.bValid&&restore.IsApplied()&&std::feholdexcept(&held)==0&&std::fesetround(FE_TONEAREST)==0))return false;
    const uint32 controls=VectorGetControlRegister();
    for(uint32 flush:{0u,0x40u,0x8000u,0x8040u})
    {
        VectorSetControlRegister((controls&~uint32(0x8040))|flush);
        C::FIndexedIntervalUnionPtr scene;
        if(!TestTrue(TEXT("complete immutable scene"),MotionFixture91::Scene({FVector3d(100,0,0)},scene)))return false;
        C::FIntervalPoint hull;for(int32 d=0;d<3;++d)hull.Axis[d]={-3,3,true};
        C::FDistanceBudget work{8};
        TestTrue(TEXT("all-provider empty proof pays exactly N"),
            scene->EmptyBoundsProof91(hull,work)==C::EEmptyBounds91::Clear&&work.Used==1);
        hull.Axis[0].Upper=100;work={8};
        TestTrue(TEXT("touching bounds are retained"),scene->EmptyBoundsProof91(hull,work)==C::EEmptyBounds91::Near);
        hull.Axis[0].Upper=3;
        C::FIntervalBezierCenterPath path;C::CenterDetail::Linear(FVector3d::ZeroVector,FVector3d(1,0,0),path);
        C::FReferenceCandidateSetPtr candidates;work={8};
        TestTrue(TEXT("clear proof preserves complete original-order partition"),
            C::FReferenceCandidateSet::SelectInheritedEmpty91(scene,path,1.,hull,work,candidates)==C::EEmptyBounds91::Clear&&
            candidates&&candidates->GetCandidateIndices().IsEmpty()&&candidates->GetExcludedIndices().Num()==1&&
            candidates->GetExcludedIndices()[0]==0&&work.Used==2);
        path.ControlPoints[1]=C::Detail::Point(FVector3d(10,0,0));work={8};candidates.Reset();
        TestTrue(TEXT("caller cannot seal a longer capsule than its proof"),
            C::FReferenceCandidateSet::SelectInheritedEmpty91(scene,path,1.,hull,work,candidates)==C::EEmptyBounds91::Near&&!candidates&&work.Used==1);
        work={1};work.ConsumptionFloor=1;
        TestTrue(TEXT("provider floor cannot be bypassed"),
            scene->EmptyBoundsProof91(hull,work)==C::EEmptyBounds91::Unknown&&work.Used==0&&work.Remaining==1&&!work.Consume());
        auto input=MotionFixture91::Input();auto q=MotionFixture91::Query();auto physical=q;
        C::FIntervalPoint full,reach;C::BuildFixedWorldQueryVolumeBounds(q,full);
        work={40};work.ConsumptionFloor=10;
        TestTrue(TEXT("partial precharge exhaustion is terminal, monotone and sticky"),
            C::BuildInheritedMotionReach91(input,q,physical,.01,0.,full,work,reach)==E::Unknown&&
            work.Used==30&&work.Remaining==10&&work.ConsumptionFloor==10&&!work.Consume());
        C::FIndexedIntervalUnionPtr mixed;
        if(!TestTrue(TEXT("mixed provider inventory"),MotionFixture91::Scene({FVector3d(100,0,0),FVector3d::ZeroVector},mixed)))return false;
        work={8};TestTrue(TEXT("one near provider prevents whole-query rejection"),
            mixed->EmptyBoundsProof91(hull,work)==C::EEmptyBounds91::Near&&work.Used==2);
        full.Axis[0]={};work={128};
        TestTrue(TEXT("attempted malformed full volume is terminal Unknown"),
            C::BuildInheritedMotionReach91(input,q,physical,.01,0.,full,work,reach)==E::Unknown&&work.Used==32);
    }
    TestTrue(TEXT("context restored"),restore.Restore());return !HasAnyErrors();
}

#endif
