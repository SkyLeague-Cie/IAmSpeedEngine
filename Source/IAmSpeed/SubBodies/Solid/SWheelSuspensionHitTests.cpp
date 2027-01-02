#include "SWheelSubBody.h"
#if WITH_DEV_AUTOMATION_TESTS
#include "BoxSubBody.h"
#include "IAmSpeed/Components/SpeedWheeledComponent.h"
#include "IAmSpeed/Base/SUtils.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "Async/Async.h"
#include "HAL/PlatformProcess.h"
#include "Components/BoxComponent.h"
#include "Misc/AutomationTest.h"
#include "Misc/ScopeExit.h"
#include "HAL/IConsoleManager.h"
#include "ChaosVehicleWheel.h"
#include "SimpleVehicle.h"
#include "WheelSystem.h"
#include "SuspensionSystem.h"
#include <atomic>

// Expose inherited member pointers only. No derived UObject is instantiated,
// no production friendship/access/API change and no sweep override is used.
struct FWheelSuspensionTestAccess : USWheelSubBody
{
    static auto SphereSweep() { return &FWheelSuspensionTestAccess::SweepSuspensionOnSpheres; }
    static auto BoxSweep() { return &FWheelSuspensionTestAccess::SweepSuspensionOnBoxes; }
    static auto Spheres() { return &FWheelSuspensionTestAccess::ExternalSphereSubBodies; }
    static auto Boxes() { return &FWheelSuspensionTestAccess::ExternalBoxSubBodies; }
    static auto Margin() { return &FWheelSuspensionTestAccess::CollisionMargin; }
};

struct FWheelMovementTestAccess : USpeedWheeledComponent
{
    static auto PendingContacts()
    {
        using FGetter = TArray<SWheelGroundContact>& (USpeedWheeledComponent::*)();
        return static_cast<FGetter>(&FWheelMovementTestAccess::GetPendingWheelContacts);
    }
    static auto Mass() { return &FWheelMovementTestAccess::PhysMass; }
};

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FWheelSuspensionHitProducerTest,
    "IAmSpeed.Wheel.SuspensionHitProducers",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FWheelSuspensionHitProducerTest::RunTest(const FString& Parameters)
{
    // Real primitive producers, but no world queries, BeginPlay, network,
    // integration of the suspension force or cue rendering. The physics scene only holds the ground of the last check.
    const auto Options = UWorld::InitializationValues().AllowAudioPlayback(false)
        .CreatePhysicsScene(true).CreateNavigation(false).CreateAISystem(false)
        .ShouldSimulatePhysics(false);
    UWorld* World = UWorld::CreateWorld(EWorldType::Game, false, NAME_None,
        nullptr, true, ERHIFeatureLevel::Num, &Options);
    if (!TestNotNull(TEXT("Fixture world"), World)) return false;
    ON_SCOPE_EXIT { World->DestroyWorld(false); };
    // Each body says in this test whether its wheels are solid to spheres: a project that forces it for all of them must not reach it.
    IConsoleVariable* LetThrough = IConsoleManager::Get().FindConsoleVariable(TEXT("p.IAmSpeed.WheelSphere.LetThrough"));
    if (!TestNotNull(TEXT("Wheels against spheres setting"), LetThrough)) return false;
    const int32 PreviousLetThrough = LetThrough->GetInt();
    LetThrough->Set(-1, ECVF_SetByCode);
    ON_SCOPE_EXIT { LetThrough->Set(PreviousLetThrough, ECVF_SetByCode); };
    AActor* Owner = World->SpawnActor<AActor>();
    AActor* Other = World->SpawnActor<AActor>();
    if (!TestNotNull(TEXT("Owner"), Owner) || !TestNotNull(TEXT("Other owner"), Other)) return false;
    auto* Movement = NewObject<USpeedWheeledComponent>(Owner);
    auto* Wheel = NewObject<USWheelSubBody>(Owner);
    // Initialize performs an ISpeedWheeledComponent downcast: the fixture must
    // supply that real interface. Its default wheel config is invalid, so the
    // explicit stack-owned simulators below remain the only simulator owners.
    Wheel->Initialize(Movement);
    TestFalse(TEXT("Movement remains unregistered"), Movement->IsRegistered());
    TestTrue(TEXT("Default chassis mass is finite and positive"),
        FMath::IsFinite(Movement->GetPhysMass()) && Movement->GetPhysMass() > 0.0f);
    Chaos::FSimpleWheelConfig WheelSetup;
    Chaos::FSimpleWheelSim WheelSim(&WheelSetup);
    Chaos::FSimpleSuspensionConfig SuspensionSetup;
    SuspensionSetup.SetSuspensionMaxRaise(10.0f);
    SuspensionSetup.SetSuspensionMaxDrop(10.0f);
    Chaos::FSimpleSuspensionSim SuspensionSim(&SuspensionSetup);
    Wheel->SetWheelSim(&WheelSim);
    Wheel->SetSuspensionSim(&SuspensionSim);
    auto& Wheels = const_cast<TArray<TObjectPtr<USWheelSubBody>>&>(Movement->GetWheelSubBodies());
    Wheels.Add(Wheel);
    auto& PendingContacts = (Movement->*FWheelMovementTestAccess::PendingContacts())();
    ON_SCOPE_EXIT
    {
        PendingContacts.Reset();
        Wheels.Reset();
        Wheel->SetWheelSim(nullptr);
        Wheel->SetSuspensionSim(nullptr);
    };
    Wheel->SetRadiusForConfiguration(2.0f);
    Wheel->ConfigureSuspensionTravel(10.0f, 10.0f);
    Wheel->SetLocalOffset(FVector::ZeroVector);
    Movement->SetPhysLocation(FVector::ZeroVector);
    Movement->SetPhysRotation(FQuat::Identity);
    SKinematic WheelPose;
    WheelPose.Location = FVector::ZeroVector;
    Wheel->SetKinematicState(WheelPose);
    WheelSim.SetOnGround(true);
    constexpr float Delta = 1.0f / 120.0f;

    auto& Spheres = Wheel->*FWheelSuspensionTestAccess::Spheres();
    auto& Boxes = Wheel->*FWheelSuspensionTestAccess::Boxes();
    auto SphereSweep = FWheelSuspensionTestAccess::SphereSweep();
    auto BoxSweep = FWheelSuspensionTestAccess::BoxSweep();
    auto PoseAt = [](USSubBody* Body, float Z)
    {
        SKinematic Pose;
        Pose.Location = FVector(0.0f, 0.0f, Z);
        Pose.Rotation = FQuat::Identity;
        Body->SetKinematicState(Pose);
        Body->SetMobility(EComponentMobility::Movable);
    };
    auto* NearSphere = NewObject<USphereSubBody>(Other);
    auto* FarSphere = NewObject<USphereSubBody>(Other);
    auto* TieSphere = NewObject<USphereSubBody>(Other);
    auto* SelfSphere = NewObject<USphereSubBody>(Owner);
    for (auto* Sphere : {NearSphere, FarSphere, TieSphere, SelfSphere})
        Sphere->SetRadiusForConfiguration(2.0f);
    PoseAt(NearSphere, -4.0f); PoseAt(FarSphere, -8.0f);
    PoseAt(TieSphere, -4.0f); PoseAt(SelfSphere, 3.0f);
    auto* NearBox = NewObject<UBoxSubBody>(Other);
    auto* FarBox = NewObject<UBoxSubBody>(Other);
    auto* TieBox = NewObject<UBoxSubBody>(Other);
    auto* SelfBox = NewObject<UBoxSubBody>(Owner);
    for (auto* Box : {NearBox, FarBox, TieBox, SelfBox}) Box->SetBoxExtent(FVector(2.0f));
    PoseAt(NearBox, -4.0f); PoseAt(FarBox, -8.0f);
    PoseAt(TieBox, -4.0f); PoseAt(SelfBox, 3.0f);

    auto CheckHit = [&](const SHitResult& Hit, USSubBody* Support, const SHitResult& Geometry)
    {
        TestTrue(TEXT("Selected component identity"), Hit.Component.Get() == Support);
        TestTrue(TEXT("Selected subbody identity"), Hit.SubBody.Get() == Support);
        TestEqual(TEXT("Producer frame stamp"), Hit.FrameTag, static_cast<uint32>(Movement->NumFrame()));
        TestEqual(TEXT("TOI retained"), Hit.TOI, Geometry.TOI);
        TestEqual(TEXT("Impact point retained"), Hit.ImpactPoint, Geometry.ImpactPoint);
        TestEqual(TEXT("Blocking flag retained"), Hit.bBlockingHit, Geometry.bBlockingHit);
        TestEqual(TEXT("Penetration flag retained"), Hit.bStartPenetrating, Geometry.bStartPenetrating);
        TestEqual(TEXT("Penetration depth retained"), Hit.PenetrationDepth, Geometry.PenetrationDepth);
        const FVector Normal = Speed::QuantizeUnitNormal(Geometry.ImpactNormal);
        TestEqual(TEXT("Existing normal quantization"), Hit.ImpactNormal, Normal);
        TestEqual(TEXT("Existing wheel location"), Hit.Location, Geometry.ImpactPoint + Wheel->Radius() * Normal);
        TestEqual(TEXT("No fabricated static face"), Hit.FaceIndex, Geometry.FaceIndex);
        TestEqual(TEXT("No fabricated analytic identity"), Hit.SourceId, Geometry.SourceId);
    };
    // Derive the fixture's sweep segment from the configured travel. With zero
    // spring displacement and safety margin, PredictNextDisplacement = -drop.
    const FVector Start(0.0f, 0.0f, 10.0f);
    const FVector End(0.0f, 0.0f, -10.0f - (Wheel->*FWheelSuspensionTestAccess::Margin())());
    const SSphere Shape(Start, Wheel->Radius(), FVector::ZeroVector, FVector::ZeroVector);

    // Run each actual producer with its native candidate array and comparator.
    auto Exercise = [&](auto& Candidates, auto Sweep, auto* Near, auto* Far, auto* Tie,
                        auto* Self, const SHitResult& Geometry)
    {
        // Production SweepSuspension passes CurrentHit itself to these branches.
        // Keep that alias so real SetOnGround/register-contact sees the winner.
        SHitResult& Hit = const_cast<SHitResult&>(Wheel->GetHit());
        Hit.FrameTag = 123456u;
        Candidates = {nullptr, Self, Far, Near};
        if (!TestTrue(TEXT("Real producer hit"), (Wheel->*Sweep)(Hit, Delta))) return;
        TestEqual(TEXT("Real notification recounts the one fixture wheel"),
            Movement->NumWheelsOnGround(), static_cast<unsigned char>(1));
        TestEqual(TEXT("Real contact registration remains bounded"),
            PendingContacts.Num(), 1);
        CheckHit(Hit, Near, Geometry);
        Wheel->SetHit(Hit);
        TestTrue(TEXT("Produced movable contact is classified"), Wheel->IsOnDynamicObject());
        const SHitResult Produced = Hit;

        Candidates = {Near, Tie};
        TestTrue(TEXT("Equal TOI hit"), (Wheel->*Sweep)(Hit, Delta));
        TestTrue(TEXT("Equal TOI keeps first candidate"), Hit.SubBody.Get() == Near);
        Candidates = {Tie, Near};
        TestTrue(TEXT("Reversed equal TOI hit"), (Wheel->*Sweep)(Hit, Delta));
        TestTrue(TEXT("Equal TOI follows existing order"), Hit.SubBody.Get() == Tie);

        Candidates = {Near}; Wheel->SetHit(Produced); Wheel->AcceptHit();
        TestFalse(TEXT("AcceptHit excludes selected component this frame"), (Wheel->*Sweep)(Hit, Delta));
        Wheel->ResetForFrame(Delta);
        TestTrue(TEXT("ResetForFrame readmits selected support"), (Wheel->*Sweep)(Hit, Delta));
        Near->SetMobility(EComponentMobility::Static);
        TestTrue(TEXT("Static support still produced"), (Wheel->*Sweep)(Hit, Delta));
        Wheel->SetHit(Hit);
        TestTrue(TEXT("Dynamic to static classified static"), Wheel->IsOnStaticObject());
        TestFalse(TEXT("Static is not dynamic"), Wheel->IsOnDynamicObject());
        Near->SetMobility(EComponentMobility::Stationary);
        TestTrue(TEXT("Stationary support still produced"), (Wheel->*Sweep)(Hit, Delta));
        Wheel->SetHit(Hit);
        TestFalse(TEXT("Stationary classification unknown static"), Wheel->IsOnStaticObject());
        TestFalse(TEXT("Stationary classification unknown dynamic"), Wheel->IsOnDynamicObject());
        Near->SetMobility(EComponentMobility::Movable);

        Candidates = {nullptr, Self};
        TestFalse(TEXT("Absent and self candidates miss"), (Wheel->*Sweep)(Hit, Delta));
        // A branch miss does not itself clear retained CurrentHit. Do not claim
        // that IsOnDynamicObject is a freshness or restore certificate.
        Wheel->SetHit(Produced); WheelSim.SetOnGround(false);
        TestFalse(TEXT("Airborne retained hit is rejected"), Wheel->IsOnDynamicObject());
        WheelSim.SetOnGround(true); Wheel->SetHit(Produced);
        TestTrue(TEXT("Restored same-frame stored hit only classifies mobility"), Wheel->IsOnDynamicObject());
        TestEqual(TEXT("Restore may preserve same frame tag"), Wheel->GetHit().FrameTag, Produced.FrameTag);

        Near->MarkAsGarbage(); Candidates = {Near};
        TestFalse(TEXT("Destroyed candidate rejected by actual producer"), (Wheel->*Sweep)(Hit, Delta));
        TestFalse(TEXT("Destroyed retained support is not dynamic"), Wheel->IsOnDynamicObject());
        TestFalse(TEXT("Destroyed retained support is not static"), Wheel->IsOnStaticObject());
        // The game thread can destroy a body while the physics thread sweeps.
        // Another thread switches the candidate between destroyed and alive here, so an
        // implementation which reads the weak reference twice crashes on an empty pointer.
        {
            std::atomic<bool> bStop{false}; std::atomic<int32> Switches{0};
            TFuture<void> Switcher = Async(EAsyncExecution::Thread, [&]
            {
                while (!bStop.load()) { Near->ClearGarbage(); Near->MarkAsGarbage(); ++Switches; }
            });
            while (Switches.load() == 0) FPlatformProcess::Yield();
            Candidates.Init(Near, 64);
            for (int32 Sweeps = 0; Sweeps < 20000; ++Sweeps) (Wheel->*Sweep)(Hit, Delta);
            bStop = true; Switcher.Wait();
            TestTrue(TEXT("Candidate destroyed and restored during the sweeps"), Switches.load() > 1);
        }
        Candidates.Reset(); Wheel->ResetForFrame(Delta);
        // No contact solver is run. Clear real registered records before the
        // next producer fixture and before detaching stack-owned simulators.
        PendingContacts.Reset();
    };
    Exercise(Spheres, SphereSweep, NearSphere, FarSphere, TieSphere, SelfSphere,
        Shape.IntersectDuringMovement(NearSphere->MakeSphere(), Start, End, Delta));
    Exercise(Boxes, BoxSweep, NearBox, FarBox, TieBox, SelfBox,
        Shape.IntersectDuringMovement(NearBox->MakeBox(), Start, End, Delta));

    // This world has no analytic surfaces: its ground is a plain Unreal box.
    IConsoleVariable* Backend = IConsoleManager::Get().FindConsoleVariable(TEXT("p.IAmSpeed.StaticCollision.Backend"));
    if (!TestNotNull(TEXT("Static collision backend setting"), Backend)) return false;
    const int32 PreviousBackend = Backend->GetInt();
    Backend->Set(0, ECVF_SetByCode);
    ON_SCOPE_EXIT { Backend->Set(PreviousBackend, ECVF_SetByCode); };

    // A sphere that met the hull inside the step and left: the wheel keeps what it reached then, in that step only,
    // and only when nothing else supports it at the end. This is the whole search, not one of its branches.
    auto* Passing = NewObject<USphereSubBody>(Other);
    Passing->SetRadiusForConfiguration(2.0f);
    const SHitResult& Hit = Wheel->GetHit();
    auto MeetAt = [&](std::initializer_list<float> Heights)
    {
        Wheel->ResetForFrame(Delta);
        Spheres = {Passing};
        for (const float Z : Heights)
        {
            PoseAt(Passing, Z);
            Wheel->ObserveSphereAtImpact(*Passing, Delta);
        }
        PoseAt(Passing, -40.0f);
    };
    auto Supported = [&](const TCHAR* What, const FVector& Point)
    {
        Wheel->SweepSuspension(Delta);
        TestTrue(What, Wheel->IsOnGround() && Hit.ImpactPoint.Equals(Point, 0.05f));
    };
    MeetAt({-4.0f});
    Wheel->SweepSuspension(Delta);
    TestFalse(TEXT("A solid wheel keeps nothing of the impact"), Wheel->IsOnGround());
    Movement->bWheelsLetSpheresThrough = true;
    MeetAt({-4.0f});
    Movement->SetPhysLocation(FVector(3.0f, 0.0f, 0.0f));
    Supported(TEXT("The impact counts and follows the car"), FVector(3.0f, 0.0f, -2.0f));
    TestTrue(TEXT("It names the sphere"), Hit.SubBody.Get() == Passing);
    Movement->SetPhysLocation(FVector::ZeroVector);
    Wheel->ResetForFrame(Delta);
    Wheel->SweepSuspension(Delta);
    TestFalse(TEXT("It is gone at the next step"), Wheel->IsOnGround());
    MeetAt({-4.0f, -7.0f});
    Supported(TEXT("Two impacts, the first one deeper"), FVector(0.0f, 0.0f, -2.0f));
    MeetAt({-7.0f, -4.0f});
    Supported(TEXT("Two impacts, the second one deeper"), FVector(0.0f, 0.0f, -2.0f));
    MeetAt({-4.0f});
    PoseAt(Passing, -5.0f);
    Supported(TEXT("The sphere still in reach wins"), FVector(0.0f, 0.0f, -3.0f));
    MeetAt({-4.0f});
    PoseAt(NearBox = NewObject<UBoxSubBody>(Other), -9.0f); NearBox->SetBoxExtent(FVector(2.0f)); Boxes = {NearBox};
    Supported(TEXT("The box of another car wins"), FVector(0.0f, 0.0f, -7.0f));
    TestTrue(TEXT("It names the box"), Hit.SubBody.Get() == NearBox);
    Boxes.Reset();

    // Force of a wheel on its car while the body meets the sphere.
    FVector Push = FVector::ZeroVector, At = FVector::ZeroVector;
    PoseAt(Passing, -4.0f);
    // A new vehicle is frozen and ignores the speed it is given.
    Movement->SetIsFrozen(false);
    Movement->SetPhysCOMVelocity(FVector(0.0f, 0.0f, -500.0f));
    TestEqual(TEXT("The car moves toward the sphere"), Movement->GetPhysCOMVelocity().Z, -500.0);
    TestFalse(TEXT("A wheel that stands on something else does not push off the sphere"), Wheel->TryComputePushOffSphere(*Passing, Delta, Push, At));
    WheelSim.SetOnGround(false);
    TestTrue(TEXT("A wheel that reaches the sphere pushes the car"), Wheel->TryComputePushOffSphere(*Passing, Delta, Push, At));
    TestTrue(TEXT("Away from the sphere, where the wheel reaches it"), Push.Z > 0.0 && At.Equals(FVector(0.0f, 0.0f, -2.0f), 0.05f));
    TestFalse(TEXT("The wheel itself is unchanged"), Wheel->IsOnGround());
    // Length of a first push, in steps. Nothing jumps where the wheel reaches the sphere, nor where it stops closing in.
    const auto First = [](double Depth, double Travel) { return USWheelSubBody::FirstPushSteps(Depth, Travel); };
    TestEqual(TEXT("Half a step before the wheel touches"), First(-2.0, 4.0), 0.0, 1.e-9);
    TestEqual(TEXT("Touching"), First(0.0, 4.0), 0.5, 1.e-9);
    TestEqual(TEXT("In the sphere for a whole step"), First(4.0, 4.0), 1.5, 1.e-9);
    TestEqual(TEXT("Deeper than one step of travel"), First(4.00001, 4.0), 1.5, 1.e-5);
    TestEqual(TEXT("Closing slowly"), First(1.0, 1.e-6), 1.0, 1.e-5);
    TestEqual(TEXT("Leaving"), First(1.0, -1.e-6), 1.0, 1.e-9);
    TestEqual(TEXT("Leaving without having touched"), First(-1.0, -1.0), 0.0, 1.e-9);
    // Whenever the sphere reaches the wheel, then the body, the pushes before that last the time between the two plus half a step.
    auto* OtherMovement = NewObject<USpeedWheeledComponent>(Other);
    Passing->Initialize(OtherMovement);
    constexpr double Travel = 4.0;
    Movement->SetPhysCOMVelocity(FVector(0.0, 0.0, -Travel / Delta));
    Spheres = {Passing};
    const auto StepsAt = [&](double TimePassed, bool bAroundStep = false)
    {
        double Steps = 0.0;
        Wheel->TryComputePushOffSphere(*Passing, Delta, Push, At, float(TimePassed * Delta), &Steps, bAroundStep);
        return Steps;
    };
    const auto PushesBefore = [&](double Reaches, double Meets, bool bAroundStep = false)
    {
        // Times in steps. The bottom of the wheel is 12 cm below the car, and the sphere has a radius of 2 cm.
        const auto DepthAt = [&](double Time) { return Travel * (Time - Reaches); };
        SuspensionSim.SetLastDisplacement(-10.0f);
        double Pushes = 0.0;
        for (int32 Step = 0; Step < 16; ++Step)
        {
            PoseAt(Passing, float(DepthAt(Step) - 14.0));
            Wheel->ResetForFrame(Delta);
            Wheel->SweepSuspension(Delta);
            // Only the count and the length of the spring come back after a rewind.
            Wheel->ForgetPushOnSphere();
            Wheel->MeasurePushOnSphere(Delta, bAroundStep);
            // As in the engine: the suspension first, then this, then the impacts of the step.
            Wheel->ResetForFrame(Delta);
            const double Now = bAroundStep || Wheel->IsOnGround() ? StepsAt(0.0, bAroundStep) : 0.0;
            SuspensionSim.SetLastDisplacement(Wheel->IsOnGround() ? float(DepthAt(Step) - 10.0) : -10.0f);
            const double Passed = Meets - Step;
            if (Passed < 1.0)
            {
                PoseAt(Passing, float(DepthAt(Meets) - 14.0));
                return Pushes + Now * Passed + StepsAt(Passed, bAroundStep);
            }
            Pushes += Now;
        }
        return -1.0;
    };
    for (const double Reaches : {3.0, 3.25, 3.5, 3.9})
    {
        for (const double InSphere : {-0.4, -0.1, 0.05, 0.3, 0.7, 0.95, 1.5, 2.3})
        {
            TestEqual(*FString::Printf(TEXT("Pushes of a wheel reached at %.2f and in the sphere for %.2f steps"), Reaches, InSphere),
                PushesBefore(Reaches, Reaches + InSphere), InSphere + 0.5, 0.01);
            TestEqual(*FString::Printf(TEXT("Each around its instant, reached at %.2f and in the sphere for %.2f steps"), Reaches, InSphere),
                PushesBefore(Reaches, Reaches + InSphere, true), InSphere + 0.5, 0.01);
        }
    }
    // Part of the span around an instant that a wheel spends in a sphere. Nothing jumps where it arrives, nor where it leaves.
    const auto Within = [](double Depth, double PerStep, double Before = 0.5) { return USWheelSubBody::StepsInSphere(Depth, PerStep, Before); };
    TestEqual(TEXT("It arrives in half a step"), Within(-2.0, 4.0), 0.0, 1.e-9);
    TestEqual(TEXT("It arrives in a quarter of a step"), Within(-1.0, 4.0), 0.25, 1.e-9);
    TestEqual(TEXT("It arrives now"), Within(0.0, 4.0), 0.5, 1.e-9);
    TestEqual(TEXT("It arrived long ago"), Within(40.0, 4.0), 1.0, 1.e-9);
    TestEqual(TEXT("It leaves in half a step"), Within(2.0, -4.0), 1.0, 1.e-9);
    TestEqual(TEXT("It leaves now"), Within(0.0, -4.0), 0.5, 1.e-9);
    TestEqual(TEXT("It left a quarter of a step ago"), Within(-1.0, -4.0), 0.25, 1.e-9);
    TestEqual(TEXT("It left half a step ago"), Within(-2.0, -4.0), 0.0, 1.e-9);
    TestEqual(TEXT("It stays in the sphere"), Within(1.0, 0.0), 1.0, 1.e-9);
    TestEqual(TEXT("It stays out"), Within(-1.0, 0.0), 0.0, 1.e-9);
    TestEqual(TEXT("A longer span before"), Within(40.0, 4.0, 1.25), 1.75, 1.e-9);
    TestEqual(TEXT("It left a whole step ago, seen from further"), Within(-4.0, -4.0, 1.25), 0.25, 1.e-9);
    // With what a whole push takes from the wheel: it leaves as fast as it came, and gets one whole push at least, whenever it arrives.
    for (const double Comes : {0.05, 0.3, 0.5, 0.6, 1.0, 2.5, 4.0})
    {
        for (const double Early : {0.02, 0.2, 0.45, 0.5, 0.55, 0.8, 1.0})
        {
            double Depth = -Comes * Early, PerStep = Comes, Pushes = 0.0;
            bool bTouched = false;
            for (int32 Step = 0; Step < 24; ++Step)
            {
                const double Given = USWheelSubBody::PushStepsAround(Depth, PerStep, 1.0, bTouched);
                bTouched = Depth >= 0.0;
                Pushes += Given;
                PerStep -= Given;
                Depth += PerStep;
            }
            TestEqual(*FString::Printf(TEXT("Pushes of a wheel that comes at %.2f whole pushes, %.2f step before"), Comes, Early),
                Pushes, FMath::Max(1.0, 2.0 * Comes), 1.e-6);
        }
    }
    for (const double Depth : {-2.5, -1.0, 0.0, 1.0, 2.5, 40.0})
    {
        for (const double PerStep : {4.0, 0.0, -4.0})
            TestEqual(TEXT("A push that moves nothing lasts the time in the sphere"), USWheelSubBody::PushStepsAround(Depth, PerStep, 0.0), Within(Depth, PerStep), 1.e-9);
    }
    // One that leaves, or is deeper than its travel, without having touched one step before: the body met the sphere in between. It got
    // its due until now.
    const auto Unseen = [](double Depth, double PerStep, double Taken) { return USWheelSubBody::PushStepsAround(Depth, PerStep, Taken, false); };
    TestEqual(TEXT("Out of the sphere, nothing is left"), Unseen(-1.0, -4.0, 1.0), 0.0);
    TestEqual(TEXT("In it, the time until it comes out"), Unseen(1.0, -4.0, 0.0), 0.25, 1.e-9);
    TestEqual(TEXT("Shorter under its own push"), Unseen(1.0, -4.0, 10.0), 0.2, 1.e-9);
    TestEqual(TEXT("This step counts half a step at most"), Unseen(40.0, -4.0, 1.0), 0.5, 1.e-9);
    for (const double Rounding : {-1.e-6, 0.0, 1.e-6})
        TestEqual(TEXT("When the sphere stays against the body, no rounding changes it"), Unseen(1.0, Rounding, 50.0), 0.2, 1.e-5);
    for (const double Depth : {-1.0, 0.0, 1.0, 4.0})
        TestEqual(TEXT("One that may have come by itself"), Unseen(Depth, 4.0, 1.0), USWheelSubBody::PushStepsAround(Depth, 4.0, 1.0));
    TestEqual(TEXT("Twice as deep, half way between the two"), Unseen(8.0, 4.0, 1.0), 0.75, 1.e-9);
    // The pushes that are each around their instant last together the time the wheel spends in the sphere, whenever it arrives and leaves.
    const auto Show = [&](double Depth, double PerStep, bool bTouched = false)
    {
        // In cm and in cm per step, closing in when positive. bTouched: the wheel touched something one step before.
        Movement->SetPhysCOMVelocity(FVector(0.0, 0.0, -PerStep / Delta));
        PoseAt(Passing, float(Depth - 14.0));
        SuspensionSim.SetLastDisplacement(bTouched ? -9.0f : -10.0f);
        Wheel->ResetForFrame(Delta);
        Wheel->SweepSuspension(Delta);
        // The next step begins: the suspension first, then the reset, then the impacts.
        Wheel->MeasurePushOnSphere(Delta, true);
        Wheel->ResetForFrame(Delta);
    };
    for (const double Reaches : {3.0, 3.25, 3.5, 3.9})
    {
        for (const double Leaves : {6.0, 6.1, 6.5, 6.75})
        {
            double Pushes = 0.0;
            for (int32 Step = 0; Step < 12; ++Step)
            {
                // It closes in until the fifth step, then leaves a little slower.
                if (Step < 5) Show(Travel * (Step - Reaches), Travel);
                else Show(3.0 * (Leaves - Step), -3.0);
                Pushes += StepsAt(0.0, true);
            }
            TestEqual(*FString::Printf(TEXT("All the pushes of a wheel in the sphere from %.2f to %.2f"), Reaches, Leaves), Pushes, Leaves - Reaches, 0.01);
        }
    }
    // Out of the sphere, a wheel has the force of one that just touches it, where it would touch it, for its part of the step.
    Show(0.0, Travel);
    FVector Touching = FVector::ZeroVector, Nearby = FVector::ZeroVector;
    TestTrue(TEXT("A wheel that touches the sphere pushes"), Wheel->TryComputePushOffSphere(*Passing, Delta, Touching, At) && Touching.Z > 100.0);
    Show(-1.0, Travel);
    TestTrue(TEXT("So does one that arrives in a quarter of a step"), !Wheel->IsOnGround() && Wheel->PushesNearbySphere()
        && Wheel->TryComputePushNearSphere(Nearby, At));
    TestTrue(TEXT("For a quarter of a step, at the bottom of the wheel"), Nearby.Equals(0.25 * Touching, 2.0) && At.Equals(FVector(0.0, 0.0, -12.0), 0.05));
    TestFalse(TEXT("It has no contact to renew"), Wheel->RenewPushOnSphere());
    // All of it on a car so light that this push sends it back as fast in the quarter of a step that is left: 32 cm per step.
    const float Mass = Movement->*FWheelMovementTestAccess::Mass();
    for (const double Sent : {1.01, 0.99})
    {
        Movement->*FWheelMovementTestAccess::Mass() = float(Touching.Z * Delta * Delta / (Sent * 2.0 * Travel / 0.25));
        Show(-1.0, Travel);
        TestEqual(TEXT("One whole push when it sends the car back at once"),
            Wheel->TryComputePushNearSphere(Nearby, At) && Nearby.Equals(Touching, 2.0), Sent > 1.0);
    }
    Show(-2.5, Travel);
    TestFalse(TEXT("Not one that arrives later"), Wheel->PushesNearbySphere() || Wheel->TryComputePushNearSphere(Nearby, At));
    Show(-1.0, -Travel, true);
    TestTrue(TEXT("One that has just left still counts"), Wheel->PushesNearbySphere());
    Wheel->ResetForFrame(Delta);
    TestTrue(TEXT("The impacts of the step still find it: the suspension runs before the reset"), Wheel->PushesNearbySphere());
    Movement->HandleSuspension(0.0f);
    TestFalse(TEXT("Nothing of it stays for the next step, even one without suspension"), Wheel->PushesNearbySphere());
    Show(-1.0, -Travel);
    TestFalse(TEXT("Nor one that the body sent back before the wheel was seen in the sphere"), Wheel->PushesNearbySphere());
    // This wheel would be 3 cm deep one step later, and three whole pushes send it back as fast as it came. When all that the car is given
    // takes it out before, no step sees it in the sphere: it gives these three at once.
    Movement->*FWheelMovementTestAccess::Mass() = float(Touching.Z * Delta * Delta * 3.0 / (2.0 * Travel));
    for (const double Moves : {2.9, 3.1})
    {
        const FVector All(0.0, 0.0, Moves / (Delta * Delta));
        Show(-1.0, Travel);
        TestEqual(*FString::Printf(TEXT("A wheel that the car is moved away from by %.1f cm"), Moves),
            Wheel->PushAllAtOnceIfGoneByNextStep(All, FVector::ZeroVector, Delta), Moves > 3.0);
        TestTrue(TEXT("Its push"), Wheel->TryComputePushNearSphere(Nearby, At)
            && Nearby.Equals((Moves > 3.0 ? 3.0 : 0.19722) * Touching, 0.01 * Touching.Z));
        TestFalse(TEXT("It changes once"), Wheel->PushAllAtOnceIfGoneByNextStep(All, FVector::ZeroVector, Delta));
    }
    // The car asks each wheel again with the sum of them all. This one would be 3.6 cm deep one step later, and its own push takes 2.23 cm
    // of them. A second wheel at the same place takes the rest, and so do 1.5 cm from wheels that are in the sphere.
    const double PerPush = 2.0 * Travel / 0.6; // in cm: 0.6 of a whole push sends the car back as fast as it came
    Movement->*FWheelMovementTestAccess::Mass() = float(Touching.Z * Delta * Delta / PerPush);
    struct FCrowd { int32 Wheels; double InSphere; bool bAtOnce; };
    for (const FCrowd& Crowd : {FCrowd{1, 0.0, false}, FCrowd{2, 0.0, true}, FCrowd{1, 1.3, false}, FCrowd{1, 1.5, true}})
    {
        const FVector Weight(0.0, 0.0, -650.0), FromContacts(0.0, 0.0, Crowd.InSphere / (Delta * Delta));
        Show(-0.4, Travel);
        Wheels.Init(Wheel, Crowd.Wheels);
        Movement->SetPhysAcceleration(Weight + FromContacts);
        Movement->PushOffSpheres.Emplace();
        Movement->PushOffSpheres->Acceleration = FromContacts;
        Movement->PushOffNearbySpheres(Delta);
        const double Gives = Crowd.Wheels * (Crowd.bAtOnce ? 1.0 : 0.167544) * PerPush;
        TestEqual(*FString::Printf(TEXT("%d near wheels, and %.1f cm from the others"), Crowd.Wheels, Crowd.InSphere),
            Movement->PushOffSpheres->Near.Z * Delta * Delta, Gives, 0.02 * Gives);
        TestTrue(TEXT("The car gets these pushes, each once"),
            Movement->GetPhysAcceleration().Equals(Weight + FromContacts + Movement->PushOffSpheres->Near, 1.e-3)
            && Movement->PushOffSpheres->Acceleration.Equals(FromContacts + Movement->PushOffSpheres->Near, 1.e-3));
        if (Crowd.InSphere > 0.0) continue;
        const FVector Near = Movement->PushOffSpheres->Near;
        Movement->RenewPushOffSpheres();
        TestTrue(TEXT("Pushing again at the same velocity, they give the same"), Movement->PushOffSpheres->Near.Equals(Near, 1.e-3)
            && Movement->GetPhysAcceleration().Equals(Weight + Near, 1.e-3));
    }
    Wheels.Init(Wheel, 1);
    Movement->PushOffSpheres.Reset();
    Movement->SetPhysAcceleration(FVector::ZeroVector);
    Movement->*FWheelMovementTestAccess::Mass() = Mass;
    // The body behind the wheel sends the sphere back inside a step. This step counted on a sphere that keeps its speed: once the time out
    // of the wheel is taken back, and what the next step cannot know is given, what is left is the time the sphere spends in it.
    for (const double Reaches : {-1.5, -0.3, 0.0, 0.2, 0.45, 0.6, 0.9})
    {
        for (const double Meets : {0.05, 0.3, 0.5, 0.8, 1.0})
        {
            for (const double Leaving : {1.0, 3.0, 5.0})
            {
                const double Depth = Travel * (Meets - Reaches), Leaves = Meets + Depth / Leaving, Later = Depth - Leaving * (1.0 - Meets);
                double Taken = 0.0, Late = 0.0;
                USWheelSubBody::RecountSteps(Depth, Travel, Leaving, Meets, Taken, Late);
                // A wheel in the sphere when this step began tells it to the next one, which then counts from the middle of this one.
                const double Next = Reaches <= 0.0 ? Within(Later, -Leaving) : Late + Unseen(Later, -Leaving, 0.0);
                TestEqual(*FString::Printf(TEXT("Reached at %.2f, sent back at %.2f by %.0f cm per step"), Reaches, Meets, Leaving),
                    Within(-Travel * Reaches, Travel) * (1.0 - Taken) + Next, FMath::Max(0.0, FMath::Min(Leaves, 1.5) - FMath::Max(Reaches, -0.5)), 1.e-9);
            }
        }
    }
    // One that stays against the body, or still closes in, spends in the wheel all the time that is counted.
    for (const double Reaches : {-1.5, 0.0, 0.2, 0.45})
    {
        for (const double Slower : {0.0, 1.e-9, 1.0, 3.9})
        {
            const double Meets = 0.5, Depth = Travel * (Meets - Reaches), Later = Depth + Slower * (1.0 - Meets);
            double Taken = 0.0, Late = 0.0;
            USWheelSubBody::RecountSteps(Depth, Travel, -Slower, Meets, Taken, Late);
            const double Next = Reaches <= 0.0 ? Within(Later, Slower) : Late + Unseen(Later, Slower, 0.0);
            TestEqual(*FString::Printf(TEXT("Reached at %.2f, then closing in by %.1f cm per step"), Reaches, Slower),
                Within(-Travel * Reaches, Travel) * (1.0 - Taken) + Next, 1.5 - FMath::Max(Reaches, -0.5), 1.e-6);
        }
    }
    const FVector Given(0.0, 30.0, 6000.0), Turned(12.0, 0.0, 0.0);
    OtherMovement->SetIsFrozen(false);
    USWheelSubBody::FPushRecount Recount;
    const auto SendBack = [&](double Depth, double PerStep, double Passed)
    {
        PoseAt(Passing, float(Depth - 14.0));
        Wheel->ObserveSphereBeforeImpact(*Passing, Delta);
        OtherMovement->SetPhysCOMVelocity(FVector(0.0, 0.0, -(Travel + PerStep) / Delta));
        const bool bChanges = Wheel->ReadPushRecount(*Passing, Delta, float(Passed * Delta), Recount);
        OtherMovement->SetPhysCOMVelocity(FVector::ZeroVector);
        return bChanges;
    };
    Show(-1.0, Travel);
    Wheel->KeepPushOnSphere(Given, Turned);
    TestFalse(TEXT("A sphere that the body does not send back stays counted"), SendBack(-1.0, -1.0, 0.0));
    TestTrue(TEXT("One sent back before the wheel reaches it does not"), SendBack(-1.0, 3.0, 0.0));
    TestTrue(TEXT("All of this push was for nothing, and no other is due"), Recount.Taken == 1.0 && Recount.Velocity.Equals(Delta * Given, 1.e-9)
        && Recount.Spin.Equals(Delta * Turned, 1.e-9) && Recount.Impulse.IsZero());
    TestFalse(TEXT("The same impact counts once"), Wheel->ReadPushRecount(*Passing, Delta, 0.0f, Recount));
    TestTrue(TEXT("Another impact"), SendBack(-1.0, 3.0, 0.0));
    Wheel->BookPushRecount(Recount, 0.75);
    TestTrue(TEXT("Finds what the car did not give back"), SendBack(-1.0, 3.0, 0.0) && Recount.Velocity.Equals(0.25 * Delta * Given, 1.e-9));
    OtherMovement->SetPhysCOMVelocity(FVector(0.0, 0.0, -2.0 * Travel / Delta));
    Wheel->ObserveSphereBeforeImpact(*Passing, Delta);
    TestFalse(TEXT("Nothing for a sphere that already leaves"), Wheel->ReadPushRecount(*Passing, Delta, 0.0f, Recount));
    OtherMovement->SetPhysCOMVelocity(FVector::ZeroVector);
    // In the sphere from a quarter of this step to a quarter of the next one. Before the middle of this step, its push has counted it.
    // So it is for a sphere that stays against the body.
    struct FSentBack { double Leaving; bool bTouched; };
    for (const FSentBack& Back : {FSentBack{Travel, false}, FSentBack{0.0, false}, FSentBack{Travel, true}})
    {
        Show(-1.0, Travel, Back.bTouched);
        TestEqual(TEXT("The second half of this step is due, unless the next one counts it"), SendBack(2.0, Back.Leaving, 0.75), !Back.bTouched);
        TestTrue(TEXT("As long as the time in the wheel, with its force there"), Wheel->TryComputePushOffSphere(*Passing, Delta, Push, At)
            && Recount.Taken == 0.0 && Recount.Impulse.Equals((Back.bTouched ? 0.0 : 0.5 * Delta) * Push, 1.e-3)
            && (Back.bTouched || Recount.Point.Equals(At, 1.e-3)));
        Wheel->BookPushRecount(Recount, 0.0);
        TestFalse(TEXT("It is given once"), SendBack(2.0, Back.Leaving, 0.75));
    }
    // The car takes all of it back, but never so much that it closes in on the sphere again. This push gave it 50 cm/s.
    for (const double Leaving : {30.0, 360.0})
    {
        Show(-1.0, Travel);
        Wheel->KeepPushOnSphere(Given, Turned);
        Wheel->ObserveSphereBeforeImpact(*Passing, Delta);
        Movement->SetPhysCOMVelocity(FVector(0.0, 0.0, Leaving));
        USpeedWheeledComponent::FWheelPushAhead Ahead;
        Ahead.Away = FVector::DownVector;
        Ahead.Point = FVector(0.0, 0.0, -12.0);
        Ahead.Recount = 1.0;
        Movement->RecountPushesAfterImpact(Ahead, *Passing, Delta, 0.0f);
        TestEqual(TEXT("The sphere still leaves the car"), Movement->GetPhysCOMVelocity().Z, FMath::Max(0.0, Leaving - 50.0), 1.e-3);
        Movement->SetPhysCOMVelocity(FVector(0.0, 0.0, -Travel / Delta));
        TestEqual(TEXT("What the car keeps stays counted"), SendBack(-1.0, 3.0, 0.0) ? Recount.Velocity.Z : 0.0, FMath::Max(0.0, 50.0 - Leaving), 1.e-3);
        Movement->SetPhysAngularVelocity(FVector::ZeroVector);
    }
    Show(-1.0, Travel);
    Wheel->KeepPushOnSphere(Given, Turned);
    Movement->ForgetPushOffSpheres();
    TestTrue(TEXT("A push that the car has already taken back is not taken back again"), SendBack(-1.0, 3.0, 0.0)
        && Recount.Velocity.IsZero() && Recount.Spin.IsZero());
    // The speed of the car changes inside the step, and the wheels push again: this one, near the sphere, no longer does. An impact later
    // in the step must not take back the push that it gave at the former speed.
    Show(-1.0, Travel);
    Movement->SetPhysAcceleration(FVector::ZeroVector);
    Movement->PushOffSpheres.Emplace();
    Movement->PushOffNearbySpheres(Delta);
    TestTrue(TEXT("At its first speed, the wheel near the sphere pushes"), Movement->PushOffSpheres->Near.Z > 0.0
        && SendBack(-1.0, 3.0, 0.0) && Recount.Velocity.Z > 0.0);
    Movement->SetPhysCOMVelocity(FVector(0.0, 0.0, 10.0 * Travel / Delta));
    Movement->RenewPushOffSpheres();
    TestTrue(TEXT("Once the car leaves fast, it does not"), Movement->PushOffSpheres->Near.IsZero() && Movement->GetPhysAcceleration().IsNearlyZero(1.e-3));
    Movement->SetPhysCOMVelocity(FVector(0.0, 0.0, -Travel / Delta));
    TestTrue(TEXT("And an impact takes nothing back"), SendBack(-1.0, 3.0, 0.0) && Recount.Velocity.IsZero() && Recount.Spin.IsZero());
    Movement->PushOffSpheres.Reset();
    Movement->SetPhysAcceleration(FVector::ZeroVector);
    // A whole step is the same when it is played again from what a rewind gives back: the velocities, the contact of the wheel with its
    // count, and the length of its spring. In between, another step of the same number stops right after its impact.
    {
        IConsoleVariable* Form = IConsoleManager::Get().FindConsoleVariable(TEXT("p.IAmSpeed.WheelSphere.PushBeforeImpact"));
        if (!TestNotNull(TEXT("Form of the pushes before an impact"), Form)) return false;
        const int32 PreviousForm = Form->GetInt();
        // The axle holds this wheel twice. One of its pushes takes from the car the speed at which it closes in.
        USpeedSimulation Simulation;
        Simulation.PVehicle = MakeUnique<Chaos::FSimpleWheeledVehicle>();
        Simulation.PVehicle->Axles.AddDefaulted_GetRef().Setup.WheelIndex.Init(0, 2);
        Movement->SkySimulation = &Simulation;
        Movement->*FWheelMovementTestAccess::Mass() = float(Touching.Z * Delta * Delta / Travel);
        Wheel->SetIdx(0);
        Wheel->SetChaosWheel(NewObject<UChaosVehicleWheel>(Owner)); // the suspension also places the visible wheel, from the travel set there
        ON_SCOPE_EXIT
        {
            Form->Set(PreviousForm, ECVF_SetByCode);
            Movement->SkySimulation = nullptr;
            Wheel->SetChaosWheel(nullptr);
            Movement->*FWheelMovementTestAccess::Mass() = Mass;
            Movement->PushOffSpheres.Reset();
            Movement->SetPhysAcceleration(FVector::ZeroVector);
            OtherMovement->SetPhysLocation(FVector::ZeroVector);
            OtherMovement->SetPhysCOMVelocity(FVector::ZeroVector);
        };
        // Depths in cm and speeds in cm per step, seen from the car. Times in steps.
        const auto Place = [&](double DepthNow, double LeavesBy)
        {
            PoseAt(Passing, float(DepthNow - 14.0));
            OtherMovement->SetPhysLocation(FVector(0.0, 0.0, DepthNow - 14.0));
            OtherMovement->SetPhysCOMVelocity(FVector(0.0, 0.0, Movement->GetPhysCOMVelocity().Z - LeavesBy / Delta));
        };
        const auto Begin = [&](double DepthNow)
        {
            Movement->SetPhysCOMVelocity(FVector(0.0, 0.0, -Travel / Delta));
            Movement->SetPhysAcceleration(FVector::ZeroVector);
            Place(DepthNow, -Travel);
            Movement->RecoverWheelState();
            Movement->HandleSuspension(Delta);
            Wheel->ResetForFrame(Delta);
        };
        const auto Impact = [&](double DepthNow, double Passed, double LeavesBy)
        {
            Place(DepthNow, -Travel);
            Wheel->ObserveSphereAtImpact(*Passing, Delta);
            USpeedWheeledComponent::FWheelPushAhead PushAhead;
            Movement->PushOffSphereBeforeImpact(*Passing, FVector(0.0, 0.0, DepthNow - 12.0), FVector::UpVector, Delta,
                float(Passed * Delta), PushAhead);
            Place(DepthNow, LeavesBy);
            Movement->GiveBackPushAhead(PushAhead, *OtherMovement);
            Movement->RecountPushesAfterImpact(PushAhead, *Passing, Delta, float(Passed * Delta));
        };
        const auto PlayStep = [&](double StartsAt, double Passed, double LeavesBy)
        {
            TArray<double> Seen;
            Begin(StartsAt);
            Seen.Append({Movement->GetPhysAcceleration().Z, double(Wheel->GetSuspensionForce()), double(Wheel->SpringDisplacement())});
            Impact(StartsAt + Travel * Passed, Passed, LeavesBy);
            Seen.Add(Movement->GetPhysCOMVelocity().Z);
            Place(StartsAt + Travel * Passed - LeavesBy * (1.0 - Passed), LeavesBy);
            Wheel->SweepSuspension(Delta);
            Movement->RegisterWheelState();
            Seen.Append({double(Wheel->IsOnGround()), Wheel->GetHit().ImpactPoint.Z, double(Wheel->GetConsecutiveGroundFrames()),
                double(Movement->WheeledPhysicsState.SuspensionLastDisplacement[0])});
            return Seen;
        };
        struct FReplay { int32 Pushes; double StartsAt, Passed, LeavesBy; bool bTouched; };
        TArray<FReplay> Replays;
        for (const int32 Pushes : {0, 2, 3, 4})
            for (const double StartsAt : {-1.0, 2.0})
                for (const double Passed : {0.25, 0.75})
                    for (const double LeavesBy : {4.0, 12.0}) // in the wheel until the end of the step, or out of it before
                        for (const bool bTouched : {false, true})
                            Replays.Add({Pushes, StartsAt, Passed, LeavesBy, bTouched});
        for (const FReplay& Replay : Replays)
        {
            Form->Set(Replay.Pushes, ECVF_SetByCode);
            // The end of the step before, in which the wheel touched or not.
            Movement->SetPhysCOMVelocity(FVector(0.0, 0.0, -Travel / Delta));
            Place(Replay.StartsAt, -Travel);
            Wheel->SetConsecutiveGroundFrames(Replay.bTouched ? 3 : 0);
            Wheel->ResetForFrame(Delta);
            Wheel->SweepSuspension(Delta);
            SuspensionSim.SetLastDisplacement(Replay.bTouched ? -9.0f : -10.0f);
            Movement->RegisterWheelState();
            const SHitResult ContactThen = Wheel->GetHit();
            const bool bInContactThen = Wheel->IsOnGround();
            const uint8 CountThen = Wheel->GetConsecutiveGroundFrames();
            const FWheeledPhysicsState StateThen = Movement->WheeledPhysicsState;
            const auto Rewind = [&]()
            {
                Wheel->SetHit(ContactThen);
                WheelSim.SetOnGround(bInContactThen);
                Wheel->SetConsecutiveGroundFrames(CountThen);
                Movement->WheeledPhysicsState = StateThen;
            };
            // A wheel that reaches the sphere just before the body does, which then sends the sphere back slowly.
            const auto PlayAnother = [&]()
            {
                Movement->WheeledPhysicsState.SuspensionLastDisplacement[0] = -10.0f;
                WheelSim.SetOnGround(false);
                Begin(-0.4);
                Impact(3.2, 0.9, 1.0);
                Rewind();
            };
            const FString What = FString::Printf(TEXT("Form %d, %.0f cm deep, met at %.2f, sent back by %.0f cm per step, touched before: %d"),
                Replay.Pushes, Replay.StartsAt, Replay.Passed, Replay.LeavesBy, Replay.bTouched ? 1 : 0);
            const TArray<double> Once = PlayStep(Replay.StartsAt, Replay.Passed, Replay.LeavesBy);
            PlayAnother();
            TestTrue(*(What + TEXT(": the same step again")), PlayStep(Replay.StartsAt, Replay.Passed, Replay.LeavesBy) == Once);
            if (Replay.Pushes != 4 || Replay.bTouched || Replay.StartsAt > 0.0 || Replay.Passed < 0.5) continue;
            // This is no empty check. Had the suspension of this step not forgotten the other one, its impact would give less.
            PlayAnother();
            Movement->SetPhysCOMVelocity(FVector(0.0, 0.0, -Travel / Delta));
            Impact(Replay.StartsAt + Travel * Replay.Passed, Replay.Passed, Replay.LeavesBy);
            TestTrue(*(What + TEXT(": what another step leaves would show")), Movement->GetPhysCOMVelocity().Z < Once[3] - 10.0);
        }
        // A start on a support sweeps the wheels before the step resets them: by then, the impact of another play must be gone too.
        Begin(-0.4);
        Impact(3.2, 0.9, 1.0);
        PoseAt(Passing, -40.0f);
        Wheel->SweepSuspension(0.0f);
        TestTrue(TEXT("Until the next step, the impact of this one supports the wheel"), Wheel->IsOnGround());
        TestTrue(TEXT("And the wheel keeps its push"), Wheel->PushesNearbySphere());
        Movement->RecoverWheelState();
        TestFalse(TEXT("The next step begins without it, before its suspension measures its own"), Wheel->PushesNearbySphere());
        Wheel->SweepSuspension(0.0f);
        TestFalse(TEXT("The next step knows nothing of it, even before its reset"), Wheel->IsOnGround());
    }
    // In the sphere, the contact of the wheel pushes, and a shorter time when it is about to leave.
    Show(8.0, Travel, true);
    Wheel->UpdateSuspension(Delta);
    const float Inside = Wheel->GetSuspensionForce();
    Wheel->ForgetPushOnSphere();
    SuspensionSim.SetLastDisplacement(-9.0f);
    Wheel->UpdateSuspension(Delta);
    TestEqual(TEXT("In the middle of a contact, a whole push"), Inside, Wheel->GetSuspensionForce());
    TestFalse(TEXT("And it is not near the sphere but in it"), Wheel->PushesNearbySphere());
    Movement->SetPhysCOMVelocity(FVector::ZeroVector);
    OtherMovement->SetIsFrozen(false);
    OtherMovement->SetPhysCOMVelocity(FVector(0.0, 0.0, -Travel / Delta)); // the sphere leaves a car at rest
    PoseAt(Passing, -6.0f);
    Wheel->ResetForFrame(Delta);
    Wheel->SweepSuspension(Delta);
    TestEqual(TEXT("The sphere leaves"), StepsAt(0.0, true), 1.0, 1.e-3);
    PoseAt(Passing, -13.0f);
    Wheel->ResetForFrame(Delta);
    Wheel->SweepSuspension(Delta);
    Wheel->MeasurePushOnSphere(Delta, true);
    TestEqual(TEXT("A quarter of a step before it is gone"), StepsAt(0.0, true), 0.75, 0.01);
    // A contact recalled from an impact inside the last step, when the sphere is already far: nothing pushes.
    MeetAt({-4.0f});
    Wheel->SweepSuspension(Delta);
    Wheel->MeasurePushOnSphere(Delta, true);
    TestTrue(TEXT("The impact still supports the wheel"), Wheel->RestsOnSphereItLetsThrough());
    Wheel->UpdateSuspension(Delta);
    TestTrue(TEXT("But it no longer pushes"), Wheel->GetSuspensionForce() == 0.0f && !Wheel->PushesNearbySphere());
    OtherMovement->SetPhysCOMVelocity(FVector::ZeroVector);
    Movement->SetPhysCOMVelocity(FVector(0.0, 0.0, -Travel / Delta));
    // In the middle of a contact, one step at a time, even right after a jump has restarted the count.
    PoseAt(Passing, -8.0f);
    Wheel->ResetForFrame(Delta);
    Wheel->SweepSuspension(Delta);
    for (const uint8 Frames : {uint8(1), uint8(5)})
    {
        for (const float Spring : {-10.0f, -6.0f})
        {
            Wheel->SetConsecutiveGroundFrames(Frames);
            SuspensionSim.SetLastDisplacement(Spring);
            Wheel->MeasurePushOnSphere(Delta);
            TestEqual(TEXT("Only a first contact with a free spring is an arrival"), StepsAt(0.0),
                Frames == 1 && Spring == -10.0f ? First(6.0, Travel) : 1.0, 0.01);
        }
    }
    Wheel->ForgetPushOnSphere();
    // The velocity changes at once after the suspension of the step: the push becomes the one the car would have got with it.
    const float Compression = SuspensionSetup.CompressionDamping;
    SuspensionSetup.CompressionDamping = 0.4f;
    const auto PushAfter = [&](float Before, float Now, float SpringBefore)
    {
        SuspensionSim.SetLastDisplacement(SpringBefore);
        Wheel->ResetForFrame(Delta);
        Wheel->SweepSuspension(Delta);
        Movement->SetPhysCOMVelocity(FVector(0.0f, 0.0f, Before));
        Wheel->UpdateSuspension(Delta);
        if (Now != Before)
        {
            const float Spring = Wheel->SpringDisplacement();
            Movement->SetPhysCOMVelocity(FVector(0.0f, 0.0f, Now));
            TestTrue(TEXT("A wheel on a sphere it lets through pushes again"), Wheel->RenewPushOnSphere());
            TestEqual(TEXT("Its spring does not move"), Wheel->SpringDisplacement(), Spring);
        }
        return Wheel->GetSuspensionForce();
    };
    for (const float SpringBefore : {-6.0f, -2.0f}) // the spring closes or opens in this step, with another damping
    {
        for (const float Now : {-480.0f, -60.0f, 0.0f, 300.0f})
            TestEqual(TEXT("As if the car had this velocity from the start"), PushAfter(-200.0f, Now, SpringBefore), PushAfter(Now, Now, SpringBefore));
        TestTrue(TEXT("Faster into the sphere, harder"), PushAfter(-200.0f, -480.0f, SpringBefore) > PushAfter(-200.0f, -60.0f, SpringBefore));
    }
    // Counted by time, a first push keeps its length: it tells how long the wheel was in the sphere before this step.
    const float Whole = PushAfter(-200.0f, -480.0f, -10.0f);
    SuspensionSim.SetLastDisplacement(-10.0f);
    Wheel->SetConsecutiveGroundFrames(1);
    Movement->SetPhysCOMVelocity(FVector(0.0f, 0.0f, -200.0f));
    Wheel->MeasurePushOnSphere(Delta);
    const double FirstSteps = StepsAt(0.0);
    Wheel->UpdateSuspension(Delta);
    Movement->SetPhysCOMVelocity(FVector(0.0f, 0.0f, -480.0f));
    TestTrue(TEXT("A first push is renewed too"), Wheel->RenewPushOnSphere() && FirstSteps > 1.05);
    TestEqual(TEXT("With its length"), Wheel->GetSuspensionForce(), float(FirstSteps) * Whole, 1.0f); // forces are whole numbers
    Wheel->ForgetPushOnSphere();
    // Overturned, with the sphere right above: the wheel pushes as much as with the sphere right below. This is no ceiling.
    const float Upright = PushAfter(-200.0f, -200.0f, -6.0f);
    Movement->SetPhysRotation(FQuat(FVector::ForwardVector, UE_DOUBLE_PI));
    Movement->SetPhysLocation(FVector::ZeroVector);
    PoseAt(Passing, 8.0f);
    const float Overturned = PushAfter(200.0f, 200.0f, -6.0f);
    TestTrue(TEXT("Overturned, the wheel reaches the sphere"), Wheel->RestsOnSphereItLetsThrough());
    TestTrue(TEXT("Upright, it pushes"), Upright > 50.0f);
    TestEqual(TEXT("Overturned, as much"), Overturned, Upright, 1.0f);
    Movement->SetPhysRotation(FQuat::Identity);
    Movement->SetPhysLocation(FVector::ZeroVector);
    Movement->SetPhysCOMVelocity(FVector(0.0f, 0.0f, -60.0f));
    SuspensionSetup.CompressionDamping = Compression;
    SuspensionSim.SetLastDisplacement(0.0f);
    PoseAt(Passing, -40.0f);
    Wheel->ResetForFrame(Delta);
    Wheel->SweepSuspension(Delta);
    TestFalse(TEXT("The sphere is gone"), Wheel->IsOnGround());
    TestFalse(TEXT("Then there is no push to renew"), Wheel->RenewPushOnSphere());
    PoseAt(Passing, -4.0f);
    TestTrue(TEXT("And the wheel is as before"), Wheel->TryComputePushOffSphere(*Passing, Delta, Push, At));
    Movement->bWheelsLetSpheresThrough = false;
    TestFalse(TEXT("A solid wheel does not"), Wheel->TryComputePushOffSphere(*Passing, Delta, Push, At));
    Movement->bWheelsLetSpheresThrough = true;
    PoseAt(Passing, -40.0f);
    TestFalse(TEXT("Nor a wheel out of reach"), Wheel->TryComputePushOffSphere(*Passing, Delta, Push, At));
    Movement->SetPhysCOMVelocity(FVector::ZeroVector);
    AActor* Floor = World->SpawnActor<AActor>();
    auto* FloorBox = NewObject<UBoxComponent>(Floor);
    FloorBox->SetBoxExtent(FVector(50.0f, 50.0f, 2.0f));
    FloorBox->SetCollisionEnabled(ECollisionEnabled::QueryOnly);
    FloorBox->SetCollisionObjectType(ECC_WorldStatic);
    FloorBox->SetCollisionResponseToAllChannels(ECR_Block);
    Floor->SetRootComponent(FloorBox);
    FloorBox->SetWorldLocation(FVector(0.0f, 0.0f, -10.0f));
    FloorBox->RegisterComponentWithWorld(World);
    MeetAt({-4.0f});
    Supported(TEXT("The ground wins"), FVector(0.0f, 0.0f, -8.0f));
    TestTrue(TEXT("It names the ground"), Hit.Component.Get() == FloorBox);
    Movement->bWheelsLetSpheresThrough = false;
    Spheres.Reset(); PendingContacts.Reset();
    return true;
}
#endif
