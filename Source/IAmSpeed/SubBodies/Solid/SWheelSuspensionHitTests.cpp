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
            for (int32 Step = 0; Step < 24; ++Step)
            {
                const double Given = USWheelSubBody::PushStepsAround(Depth, PerStep, 1.0);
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
    // The pushes that are each around their instant last together the time the wheel spends in the sphere, whenever it arrives and leaves.
    const auto Show = [&](double Depth, double PerStep)
    {
        // In cm and in cm per step, closing in when positive.
        Movement->SetPhysCOMVelocity(FVector(0.0, 0.0, -PerStep / Delta));
        PoseAt(Passing, float(Depth - 14.0));
        SuspensionSim.SetLastDisplacement(-10.0f);
        Wheel->ResetForFrame(Delta);
        Wheel->SweepSuspension(Delta);
        Wheel->MeasurePushOnSphere(Delta, true);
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
    Movement->*FWheelMovementTestAccess::Mass() = Mass;
    Show(-2.5, Travel);
    TestFalse(TEXT("Not one that arrives later"), Wheel->PushesNearbySphere() || Wheel->TryComputePushNearSphere(Nearby, At));
    Show(-1.0, -Travel);
    TestTrue(TEXT("One that has just left still counts"), Wheel->PushesNearbySphere());
    // The body behind the wheel sends the sphere back inside a step. This step and the next one count on a sphere that keeps its speed;
    // once the time out of the wheel is taken back, what is left is the time the sphere spends in it.
    for (const double Reaches : {-1.5, -0.3, 0.0, 0.2, 0.45, 0.6, 0.9})
    {
        for (const double Meets : {0.05, 0.3, 0.5, 0.8, 1.0})
        {
            for (const double Leaving : {1.0, 3.0, 5.0})
            {
                const double Depth = Travel * (Meets - Reaches), Leaves = Meets + Depth / Leaving;
                double Now = 0.0, Next = 0.0;
                USWheelSubBody::StepsOutOfSphere(Depth, Travel, Leaving, Meets, Now, Next);
                const double Counted = Within(-Travel * Reaches, Travel) * (1.0 - Now) + Within(Depth - Leaving * (1.0 - Meets), -Leaving) - Next;
                TestEqual(*FString::Printf(TEXT("Reached at %.2f, sent back at %.2f by %.0f cm per step"), Reaches, Meets, Leaving), Counted,
                    FMath::Max(0.0, FMath::Min(Leaves, 1.5) - FMath::Max(Reaches, -0.5)), 1.e-9);
            }
        }
    }
    const FVector Given(0.0, 30.0, 6000.0), Turned(12.0, 0.0, 0.0);
    FVector OfVelocity, OfSpin, Impulse;
    const auto SendBack = [&](double PerStep)
    {
        Show(-1.0, Travel);
        Wheel->KeepPushOnSphere(Given, Turned);
        Wheel->ObserveSphereBeforeImpact(*Passing, Delta);
        Movement->SetPhysCOMVelocity(FVector(0.0, 0.0, PerStep / Delta));
        return Wheel->TakeBackPushAfterImpact(*Passing, Delta, 0.0f, 0.5, OfVelocity, OfSpin, Impulse, At);
    };
    TestFalse(TEXT("A sphere that the body does not send back stays counted"), SendBack(-1.0));
    TestTrue(TEXT("One sent back before the wheel reaches it does not"), SendBack(3.0));
    TestTrue(TEXT("Half of this push, as asked"), OfVelocity.Equals(0.5 * Delta * Given, 1.e-9) && OfSpin.Equals(0.5 * Delta * Turned, 1.e-9) && Impulse.IsZero());
    TestFalse(TEXT("The same impact counts once"), Wheel->TakeBackPushAfterImpact(*Passing, Delta, 0.0f, 0.5, OfVelocity, OfSpin, Impulse, At));
    Wheel->ObserveSphereBeforeImpact(*Passing, Delta);
    TestFalse(TEXT("Nor does a sphere that already leaves"), Wheel->TakeBackPushAfterImpact(*Passing, Delta, 0.0f, 0.5, OfVelocity, OfSpin, Impulse, At));
    // In the sphere, the contact of the wheel pushes, and a shorter time when it is about to leave.
    Show(8.0, Travel);
    Wheel->UpdateSuspension(Delta);
    const float Inside = Wheel->GetSuspensionForce();
    Wheel->ForgetPushOnSphere();
    SuspensionSim.SetLastDisplacement(-10.0f);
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
