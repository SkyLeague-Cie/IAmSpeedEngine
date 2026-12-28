#if WITH_DEV_AUTOMATION_TESTS
#include "IAmSpeed/SubBodies/Sensor/SphereSensor.h"
#include "IAmSpeed/World/Simulation/SensorReplayState.h"
#include "Misc/AutomationTest.h"
#include "UObject/StrongObjectPtr.h"

// A body destroyed inside a sensor must leave every list of that sensor. A
// leftover reference makes each later replay capture of the sensor fail.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FIAmSpeedSensorDestroyedOverlapTest,
    "IAmSpeed.Physics.Sensor.DestroyedOverlapIsForgotten",
    EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::EngineFilter)
bool FIAmSpeedSensorDestroyedOverlapTest::RunTest(const FString&)
{
    TStrongObjectPtr<USphereSensor> Sensor(NewObject<USphereSensor>());
    TStrongObjectPtr<USphereSensor> Other(NewObject<USphereSensor>());
    int32 Ended = 0;
    Sensor->OnEndOverlap.AddLambda([&Ended](USensorSubBody*, UPrimitiveComponent*) { ++Ended; });
    const auto References = [&Sensor]
    {
        int32 Count = 0;
        Sensor->VisitNativeOverlapTargetTokens([&Count](const FWeakObjectPtr&) { ++Count; });
        return Count;
    };
    SHitResult Hit(true, FVector::ZeroVector, FVector::UpVector, 0.f);
    Hit.Component = Other.Get();
    USensorSubBody* Body = Sensor.Get();
    Body->SetHit(Hit);
    Body->ResolveCurrentHit(1.f / 120.f, 0.f);
    Body->PostPhysicsUpdate();
    TestTrue(TEXT("the body overlaps the sensor"), Sensor->HasOverlaps());
    TestEqual(TEXT("it is in the ordered list and in the set"), References(), 2);

    Other->MarkAsGarbage();
    Body->SetHit(SHitResult());
    Body->PostPhysicsUpdate();
    TestFalse(TEXT("the destroyed body no longer overlaps"), Sensor->HasOverlaps());
    TestEqual(TEXT("no list keeps a reference to it"), References(), 0);
    TestEqual(TEXT("no end event is sent for a destroyed body"), Ended, 0);
    Speed::Replay::FSensorReplayState State;
    TestTrue(TEXT("the replay can still record the sensor"), Sensor->CaptureReplaySensorState(State));

    // Many bodies destroyed in the same frame, around one that stays. A small set has a single hash bucket, where a
    // null key happens to find a destroyed body; a set of this size does not hide the defect.
    constexpr int32 Destroyed = 32;
    TArray<TStrongObjectPtr<USphereSensor>> Group;
    for (int32 i = 0; i <= Destroyed; ++i) Group.Emplace(NewObject<USphereSensor>());
    const TStrongObjectPtr<USphereSensor> Alive = Group[Destroyed / 2];
    const auto Touch = [&](USphereSensor* Touching)
    {
        Hit.Component = Touching;
        Body->SetHit(Hit);
        Body->ResolveCurrentHit(1.f / 120.f, 0.f);
    };
    for (const auto& Each : Group) Touch(Each.Get());
    Body->PostPhysicsUpdate();
    TestEqual(TEXT("every body is in the list and in the set"), References(), 2 * (Destroyed + 1));
    for (const auto& Each : Group) if (Each != Alive) Each->MarkAsGarbage();
    Touch(Alive.Get());
    Body->PostPhysicsUpdate();
    int32 Kept = 0;
    Sensor->VisitNativeOverlapTargetTokens([&](const FWeakObjectPtr& Token) { Kept += Token.Get() == Alive.Get() ? 1 : 0; });
    TestEqual(TEXT("only the living body stays, in both"), References(), 2);
    TestEqual(TEXT("and both references are the living body"), Kept, 2);
    TestTrue(TEXT("the living body still overlaps"), Sensor->GetFirstOverlappingComponent() == Alive.Get());
    TestEqual(TEXT("the living body gets no end event"), Ended, 0);

    // This body belongs to no simulated component: the replay cannot name it.
    TestFalse(TEXT("a reference that cannot be named is still refused"), Sensor->CaptureReplaySensorState(State));

    // Lists that disagree are refused, and a coherent state is accepted.
    const auto Accepted = [](const Speed::Replay::FSensorReplayState& Value)
    {
        try { Speed::Replay::ValidateSensorState(Value); return true; }
        catch (const Speed::Replay::FFieldError&) { return false; }
    };
    Speed::Replay::FSensorReplayState Lists = State;
    Lists.Ordered = {{7, 0}};
    Lists.Present = {{7, 0}};
    TestTrue(TEXT("matching lists are accepted"), Accepted(Lists));
    Lists.Present = {{7, 0}, {8, 0}};
    TestFalse(TEXT("a body missing from the ordered list is refused"), Accepted(Lists));
    Lists.Present.clear();
    TestFalse(TEXT("a body missing from the set is refused"), Accepted(Lists));
    return true;
}
#endif
