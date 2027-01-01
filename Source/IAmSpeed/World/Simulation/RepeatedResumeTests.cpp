#if WITH_DEV_AUTOMATION_TESTS
#include "RealTimeSimulation.h"
#include "SimulationWorker.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "HAL/IConsoleManager.h"
#include "Misc/AutomationTest.h"
#include "Misc/ScopeExit.h"

// Controllers ask for a resume on every game frame, including while the simulation runs.
// The clock is written by hand here: no wait, and the same result on every machine.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FIAmSpeedRepeatedResumeTest,
	"IAmSpeed.Simulation.RepeatedResume",
	EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::EngineFilter)

bool FIAmSpeedRepeatedResumeTest::RunTest(const FString& Parameters)
{
	IConsoleVariable* Keep = IConsoleManager::Get().FindConsoleVariable(
		TEXT("p.IAmSpeed.Simulation.RepeatedResumeKeepsCadence"));
	if (!TestNotNull(TEXT("setting"), Keep)) return false;
	const int32 Before = Keep->GetInt();
	const EConsoleVariableFlags SetBy = static_cast<EConsoleVariableFlags>(Keep->GetFlags() & ECVF_SetByMask);
	ON_SCOPE_EXIT { Keep->Set(Before, SetBy); };

	const auto Options = UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false)
		.RequiresHitProxies(false).CreateNavigation(false).CreateAISystem(false)
		.ShouldSimulatePhysics(false).SetTransactional(false);
	UWorld* World = UWorld::CreateWorld(EWorldType::Game, false, NAME_None, nullptr, true, ERHIFeatureLevel::Num, &Options);
	if (!TestNotNull(TEXT("world"), World)) return false;
	GEngine->CreateNewWorldContext(EWorldType::Game).SetCurrentWorld(World);
	ON_SCOPE_EXIT { World->DestroyWorld(false); GEngine->DestroyWorldContext(World); };
	World->InitializeActorsForPlay(FURL());
	ARealTimeSimulation* Driver = World->SpawnActor<ARealTimeSimulation>();
	if (!TestNotNull(TEXT("driver"), Driver)) return false;

	// A real worker acknowledges the stops. It never steps, so only this test moves the pacer.
	Driver->ActiveExecutionModeValue.Store(static_cast<uint8>(ESimulationExecutionMode::IAmSpeedThread));
	Driver->SimulationWorker = MakeUnique<FSimulationWorker>(
		[]() { return ESimulationWorkerResult::Idle; }, [](FSimulationWorkerWaitContext&) {});
	ON_SCOPE_EXIT { Driver->StopOwnedWorker(); };
	if (!TestTrue(TEXT("worker starts"), Driver->SimulationWorker->Start())) return false;

	constexpr double Interval = 1.0 / 120.0;
	constexpr double Window = 0.010;
	constexpr double Delay = 0.004;
	FRealTimeFramePacer& Pacer = Driver->FramePacer;
	const auto GameFrames = [Driver]() { for (int32 Count = 0; Count < 3; ++Count) Driver->ResumeOwnedSimulation(); };
	// One frame starts 4 ms late, then every frame starts when planned.
	const auto PlayAfterDelay = [&](const double First)
	{
		Pacer.Reset();
		Pacer.BeginFrame(First, Interval, Window);
		double Start = First + Interval + Delay;
		for (int32 Frame = 0; Frame < 4; ++Frame)
		{
			GameFrames();
			Pacer.BeginFrame(Start, Interval, Window);
			Start = Pacer.GetNextDeadlineSeconds();
		}
		return Start - (First + 5.0 * Interval);
	};

	Keep->Set(0, SetBy);
	TestTrue(TEXT("setting off: the repeated resumes lose the 4 ms"),
		FMath::IsNearlyEqual(PlayAfterDelay(10.0), Delay, 1.e-9));
	Keep->Set(1, SetBy);
	TestTrue(TEXT("setting on: the 4 ms are recovered during play"),
		FMath::IsNearlyEqual(PlayAfterDelay(10.0), 0.0, 1.e-9));

	// Each stop begins while 2 ms are still to recover, and lasts 10 seconds.
	const auto FirstIntervalAfterStop = [&](TFunctionRef<bool()> Stop, TFunctionRef<void()> Release)
	{
		Pacer.Reset();
		Pacer.BeginFrame(10.0, Interval, Window);
		Pacer.BeginFrame(10.0 + Interval + Delay, Interval, Window);
		if (!TestTrue(TEXT("the worker acknowledges the stop"), Stop())) return 0.0;
		Release();
		GameFrames();
		Pacer.BeginFrame(20.0, Interval, Window);
		GameFrames();
		Pacer.BeginFrame(20.0 + Interval, Interval, Window);
		return Pacer.GetNextDeadlineSeconds() - 20.0;
	};
	// A user pause, or an input owner that binds.
	TestTrue(TEXT("nothing is recovered after a pause"), FMath::IsNearlyEqual(FirstIntervalAfterStop(
		[Driver]() { return Driver->TryPauseOwnedSimulation() == ESimulationQuiescence::BoundaryAcknowledged; },
		[]() {}), 2.0 * Interval, 1.e-9));
	// A structural change: a body that leaves or enters the world.
	TestTrue(TEXT("nothing is recovered after a structural stop"), FMath::IsNearlyEqual(FirstIntervalAfterStop(
		[Driver]() { return Driver->TrySuspendOwnedBoundaryService() == ESimulationQuiescence::BoundaryAcknowledged; },
		[Driver]() { Driver->ResumeOwnedBoundaryService(); }), 2.0 * Interval, 1.e-9));
	TestFalse(TEXT("the simulation runs again"), Driver->IsOwnedSimulationPaused());
	return true;
}
#endif
