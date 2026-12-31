#include "SimulationFrameJournal.h"

#if WITH_DEV_AUTOMATION_TESTS

#include "SimulationWorld.h"
#include "IAmSpeed/Input/InputSessionRegistry.h"
#include "SimulationWorker.h"
#include "RealTimeSimulation.h"
#include "IAmSpeed/Components/SpeedMovementComponent.h"
#include "IAmSpeed/Components/SpeedWheeledComponent.h"
#include "Async/Async.h"
#include "UObject/StrongObjectPtr.h"
#include "IAmSpeed/SubBodies/Solid/BoxSubBody.h"
#include "IAmSpeed/SubBodies/Solid/SphereSubBody.h"
#include "HAL/PlatformProcess.h"
#include "HAL/PlatformTime.h"
#include "Misc/AutomationTest.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FIAmSpeedWheeledInputQueueTest,
	"IAmSpeed.Simulation.WheeledInputQueue",
	EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::EngineFilter)

bool FIAmSpeedWheeledInputQueueTest::RunTest(const FString& Parameters)
{
	using namespace Speed::Input;
	using namespace Speed::Input::V2;
	FInputActionContractDescription Description;
	Description.Revision={1}; Description.Actions=FInputActionContract::BaseActions();
	Description.Physical={{Throttle,EPhysicalDestination::Throttle},{Brake,EPhysicalDestination::Brake},{Steering,EPhysicalDestination::Steering}};
	auto Contract=FInputActionContract::Create(Description);
	if (!TestTrue(TEXT("base action contract"),bool(Contract))) return false;
	FSessionDescriptor Binding;
	Binding.Id=Binding.Epoch=Binding.Controller=Binding.Producer=1;
	Binding.Contract=Contract; Binding.Kind=EProducerContract::ExactScenario;
	Binding.AllowScenarioAppend=true; Binding.Actors={{1,1}};
	const auto MakeFrame=[&](uint64 N,int16 ThrottleValue)
	{
		FInputFrameData D; D.ConsumptionFrame=N; D.SourceSequence=N+1;
		D.Producer={EProducerKind::Device,1}; D.StreamEpoch={1}; D.DeviceGeneration={1}; D.Reset=N==0;
		D.Values[Throttle]=ThrottleValue; D.ActiveMask=ThrottleValue?1:0;
		if (N==1) D.Transitions.push_back({Throttle,ETransition::Started,ThrottleValue,{N+1,0}});
		return Speed::Input::V2::FInputFrame(Contract,D);
	};
	Binding.Scenario.push_back(MakeFrame(0,0));
	auto Commands=std::make_shared<FInputSessionCommands>();
	FBoundaryCommandDescriptor Command;
	Command.Id=1; Command.WorkerGeneration=1; Command.Binding=Binding;
	if (!TestTrue(TEXT("inert scenario admitted"),Commands->Submit(Command)==ECommandAdmission::Enqueued)) return false;
	FInputSessionRegistry Registry(Commands,1);
	if (!TestTrue(TEXT("worker creates exact producer"),Registry.ServiceBoundary())) return false;
	for (uint64 N=0; N<HistoryCapacity+4; ++N)
	{
		if (N)
		{
			const auto Frame=MakeFrame(N,255);
			if (!TestTrue(TEXT("append exact future frame"),Registry.AppendExactScenarioFrame(1,1,1,Frame))) return false;
			TestFalse(TEXT("sealed frame cannot be replaced"),Registry.AppendExactScenarioFrame(1,1,1,Frame));
		}
		if (!TestTrue(TEXT("prepare and install same frame"),Registry.PrepareFrame(N) && Registry.InstallAll())) return false;
		const auto Installed=Registry.ReadInstalled();
		if (!TestTrue(TEXT("one snapshot"),Installed && Installed->Inputs.size()==1)) return false;
		TestEqual(TEXT("canonical clock"),Installed->Frame,N);
		TestEqual(TEXT("exact value without component slew"),int32(Installed->Inputs[0].Snapshot->Applied[Throttle]),N?255:0);
		if (!TestTrue(TEXT("complete before next frame"),Registry.BeginAll() && Registry.ValidateComplete() && Registry.CompleteAll())) return false;
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FIAmSpeedSleepEligibilityTest,
	"IAmSpeed.Simulation.SleepEligibility",
	EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::EngineFilter)

bool FIAmSpeedSleepEligibilityTest::RunTest(const FString& Parameters)
{
	Speed::FSimulationSleepState Sleep;
	SKinematic Rest;
	TestFalse(TEXT("new or restored bodies cannot reuse a previous pose"), Sleep.CanSleep(Rest, true));
	Sleep.ObserveCompletedPose(Rest);
	TestFalse(TEXT("zero speed in mid-air is not sleep"), Sleep.CanSleep(Rest, false));
	TestTrue(TEXT("unchanged supported equilibrium can sleep"), Sleep.CanSleep(Rest, true));
	SKinematic Changed = Rest;
	Changed.Velocity.X = 0.000001;
	TestFalse(TEXT("any linear impulse wakes immediately"), Sleep.CanSleep(Changed, true));
	Changed = Rest;
	Changed.AngularVelocity.Z = 0.000001;
	TestFalse(TEXT("even normal-axis spin remains awake"), Sleep.CanSleep(Changed, true));
	Changed = Rest;
	Changed.Acceleration.X = 1;
	TestFalse(TEXT("a force wakes before translation begins"), Sleep.CanSleep(Changed, true));
	Changed = Rest;
	Changed.AngularAcceleration.Z = 1;
	TestFalse(TEXT("a torque wakes before rotation begins"), Sleep.CanSleep(Changed, true));
	Changed = Rest;
	Changed.Location.Z = 1;
	TestFalse(TEXT("teleport invalidates the old support pose"), Sleep.CanSleep(Changed, true));
	Changed = Rest;
	Changed.Rotation = FQuat(FVector::UpVector, 0.1);
	TestFalse(TEXT("orientation changes invalidate the pose"), Sleep.CanSleep(Changed, true));
	Sleep.Reset();
	TestFalse(TEXT("restoration invalidates sleep even at the same pose"), Sleep.CanSleep(Rest, true));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FIAmSpeedSnapshotHashBytesTest,
	"IAmSpeed.Simulation.SnapshotHashBytes",
	EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::EngineFilter)

bool FIAmSpeedSnapshotHashBytesTest::RunTest(const FString& Parameters)
{
	const auto OriginalByteHash = [](const uint8* Bytes, const SIZE_T Count)
	{
		uint64 Hash = 1469598103934665603ull;
		for (SIZE_T Index = 0; Index < Count; ++Index)
		{
			Hash ^= Bytes[Index];
			Hash *= 1099511628211ull;
		}
		return Hash == 0 ? uint64(1) : Hash;
	};
	TestEqual(TEXT("empty null payload keeps the original offset"),
		Speed::SimulationBoundary::HashBytes(nullptr, 0), OriginalByteHash(nullptr, 0));
	TArray<uint8> Storage;
	Storage.SetNumUninitialized(65536 + 16);
	FRandomStream Random(72319);
	for (int32 Pattern = 0; Pattern < 4; ++Pattern)
	{
		for (int32 Index = 0; Index < Storage.Num(); ++Index)
		{
			Storage[Index] = Pattern == 0 ? 0 : Pattern == 1 ? 255 :
				Pattern == 2 ? uint8(Random.RandRange(0, 255)) :
				(Index % 67 == 0 ? uint8(Random.RandRange(1, 255)) : 0);
		}
		for (int32 Alignment = 0; Alignment < 16; ++Alignment)
		{
			const uint8* Bytes = Storage.GetData() + Alignment;
			for (SIZE_T Count = 0; Count <= 256; ++Count)
			{
				if (!TestEqual(TEXT("all short lengths, tails and alignments preserve byte hash"),
					Speed::SimulationBoundary::HashBytes(Bytes, Count), OriginalByteHash(Bytes, Count)))
					return false;
			}
			for (const SIZE_T Count : { SIZE_T(8191), SIZE_T(8192), SIZE_T(65535), SIZE_T(65536) })
			{
				if (!TestEqual(TEXT("large dense/sparse/zero payload keeps exact original hash"),
					Speed::SimulationBoundary::HashBytes(Bytes, Count), OriginalByteHash(Bytes, Count)))
					return false;
			}
		}
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FIAmSpeedInputJournalTest,
	"IAmSpeed.Simulation.InputJournal",
	EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::EngineFilter)

bool FIAmSpeedInputJournalTest::RunTest(const FString& Parameters)
{
	const TArray<uint8> FirstPayload = { 1, 2, 3 };
	const TArray<uint8> SecondPayload = { 9, 8 };
	Speed::SimulationBoundary::FInputJournal A(3);
	Speed::SimulationBoundary::FInputJournal B(3);
	TestTrue(TEXT("first append"), A.Append(10, 1, FirstPayload));
	TestTrue(TEXT("out-of-order append"), A.Append(2, 1, SecondPayload));
	TestTrue(TEXT("same frame may address another body"), A.Append(2, 2, FirstPayload));
	TestFalse(TEXT("frame and target pair is unique"), A.Append(2, 2, SecondPayload));
	TestFalse(TEXT("capacity is bounded"), A.Append(11, 1, FirstPayload));
	TestTrue(TEXT("reverse first append"), B.Append(2, 1, SecondPayload));
	TestTrue(TEXT("reverse second append"), B.Append(2, 2, FirstPayload));
	TestTrue(TEXT("reverse third append"), B.Append(10, 1, FirstPayload));
	A.Seal();
	B.Seal();
	TestEqual(TEXT("sealed hash is independent of append order"), A.StableHash(), B.StableHash());
	TestEqual(TEXT("commands are ordered by frame"), A.GetCommands()[0].ActivationFrame, uint64(2));
	TestEqual(TEXT("frame index returns only addressed commands"), A.GetCommandsForFrame(2).Num(), 2);
	TestEqual(TEXT("missing frame has an empty range"), A.GetCommandsForFrame(3).Num(), 0);
	TestEqual(TEXT("indexed command lookup preserves payload"), A.Find(10, 1)->Payload[0], uint8(1));
	TestFalse(TEXT("sealed journal rejects writes"), A.Append(12, 1, FirstPayload));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FIAmSpeedSnapshotBufferTest,
	"IAmSpeed.Simulation.SnapshotBuffer",
	EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::EngineFilter)

bool FIAmSpeedSnapshotBufferTest::RunTest(const FString& Parameters)
{
	Speed::SimulationBoundary::FSnapshotBuffer Buffer(4);
	FSimulationSnapshot Source;
	Source.NumFrame = 7;
	Source.Payload = { 4, 3, 2, 1 };
	Source.StateHash = Speed::SimulationBoundary::HashBytes(Source.Payload.GetData(), Source.Payload.Num());
	TestEqual(TEXT("no receipt before the first publication"), Buffer.LatestReceipt().Serial, uint64(0));
	const double BeforePublication = FPlatformTime::Seconds();
	TestTrue(TEXT("bounded snapshot publishes"), Buffer.Publish(Source));
	TestEqual(TEXT("the receipt names the publication"), Buffer.LatestReceipt().Serial, Buffer.PublishedSerial());
	TestTrue(TEXT("the receipt is dated"), Buffer.LatestReceipt().Seconds >= BeforePublication);
	Source.Payload[0] = 99;
	FSimulationSnapshot Published;
	TestTrue(TEXT("published snapshot is readable"), Buffer.ReadLatest(Published));
	TestEqual(TEXT("publication owns an immutable copy"), Published.Payload[0], uint8(4));
	TestEqual(TEXT("published frame"), Buffer.PublishedFrame(), uint64(7));
	Source.Payload.Add(0);
	TestFalse(TEXT("oversized payload is rejected"), Buffer.Publish(Source));
	TestEqual(TEXT("failed publication preserves previous frame"), Buffer.PublishedFrame(), uint64(7));
	TestEqual(TEXT("failed publication gives no receipt"), Buffer.LatestReceipt().Serial, uint64(1));
    Speed::PublicationCadence::FObserver PublicationObserver;
    const auto Receipt = Buffer.ReadCadenceObservation(PublicationObserver, 0.00025);
    TestTrue(TEXT("accepted publication has a receipt"), Receipt.Available);
    TestEqual(TEXT("rejected publication preserves receipt frame"), uint64(Receipt.Latest.Frame), uint64(7));
    TestEqual(TEXT("rejected publication has no extra serial"), uint64(Receipt.Latest.Serial), uint64(1));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FIAmSpeedPresentationSnapshotTest,
	"IAmSpeed.Simulation.PresentationSnapshot",
	EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::EngineFilter)

bool FIAmSpeedPresentationSnapshotTest::RunTest(const FString& Parameters)
{
	Speed::SimulationBoundary::FSnapshotBuffer Buffer(4096);
	FSimulationSnapshot First;
	First.NumFrame = 7;
	First.InputJournalHash = 31;
	First.Payload = { 4, 3, 2, 1 };
	First.StateHash = Speed::SimulationBoundary::HashBytes(First.Payload.GetData(), First.Payload.Num());
	FSimulationPresentationBody& Body = First.PresentationBodies.AddDefaulted_GetRef();
	Body.StableId = 17;
	Body.COMState.Location = FVector(10, 20, 30);
	Body.COMState.Velocity = FVector(5, 7, 11);
	Body.COMState.Rotation = FQuat::Identity;
	Body.COMState.AngularVelocity = FVector(0, 0, 2);
	Body.CenterOfMassLocal = FVector(1, 2, 3);
	Body.Extension = { 8, 9 };
	TestTrue(TEXT("presentation snapshot publishes"), Buffer.Publish(First));

	Speed::SimulationBoundary::FPresentationFrameLatch Latch;
	FSimulationPoseConsumption Consumed;
	TestTrue(TEXT("stable body resolves"), Latch.ReadBody(100, Buffer, 17, Consumed));
	TestEqual(TEXT("first publication serial"), Consumed.PublicationSerial, uint64(1));
	TestTrue(TEXT("COM-local origin is reconstructed"), Consumed.Body.OriginLocation().Equals(FVector(9, 18, 27)));
	TestTrue(TEXT("origin velocity includes angular offset"), Consumed.Body.OriginVelocity().Equals(FVector(9, 5, 11)));
	TestEqual(TEXT("sidecar leaves canonical hash untouched"), Consumed.StateHash,
		Speed::SimulationBoundary::HashBytes(First.Payload.GetData(), First.Payload.Num()));

	FSimulationSnapshot Second = First;
	Second.NumFrame = 8;
	Second.PresentationBodies[0].COMState.Location = FVector(100, 200, 300);
	TestTrue(TEXT("new presentation snapshot publishes"), Buffer.Publish(Second));
	TestTrue(TEXT("same game frame still resolves"), Latch.ReadBody(100, Buffer, 17, Consumed));
	TestEqual(TEXT("same game frame stays latched"), Consumed.NumFrame, uint64(7));
	TestTrue(TEXT("next game frame resolves"), Latch.ReadBody(101, Buffer, 17, Consumed));
	TestEqual(TEXT("next game frame observes new snapshot"), Consumed.NumFrame, uint64(8));
	TestEqual(TEXT("publication serial advances"), Consumed.PublicationSerial, uint64(2));

	FSimulationSnapshot Duplicate = Second;
	const FSimulationPresentationBody DuplicateBody = Duplicate.PresentationBodies[0];
	Duplicate.PresentationBodies.Add(DuplicateBody);
	TestTrue(TEXT("buffer can carry an invalid identity set for reader validation"), Buffer.Publish(Duplicate));
	TestFalse(TEXT("latch rejects duplicate stable ids"), Latch.ReadBody(102, Buffer, 17, Consumed));

	Speed::SimulationBoundary::FSnapshotBuffer Tiny(4);
	FSimulationSnapshot Oversized;
	Oversized.PresentationBodies.AddDefaulted_GetRef().StableId = 1;
	TestFalse(TEXT("presentation sidecar is bounded"), Tiny.Publish(Oversized));

	Speed::SimulationBoundary::FSnapshotBuffer ConcurrentBuffer(4096);
	TAtomic<bool> WriterDone = false;
	TAtomic<bool> Coherent = true;
	TFuture<void> Writer = Async(EAsyncExecution::Thread, [&ConcurrentBuffer, &WriterDone]()
	{
		for (uint64 Frame = 1; Frame <= 1000; ++Frame)
		{
			FSimulationSnapshot Snapshot;
			Snapshot.NumFrame = Frame;
			Snapshot.Payload.SetNumUninitialized(sizeof(Frame));
			FMemory::Memcpy(Snapshot.Payload.GetData(), &Frame, sizeof(Frame));
			Snapshot.StateHash = Speed::SimulationBoundary::HashBytes(Snapshot.Payload.GetData(), Snapshot.Payload.Num());
			FSimulationPresentationBody& PublishedBody = Snapshot.PresentationBodies.AddDefaulted_GetRef();
			PublishedBody.StableId = 17;
			PublishedBody.Extension = Snapshot.Payload;
			if (!ConcurrentBuffer.Publish(Snapshot)) break;
		}
		WriterDone.Store(true);
	});
	while (!WriterDone.Load())
	{
		FSimulationSnapshot Snapshot;
		if (!ConcurrentBuffer.ReadLatest(Snapshot)) continue;
		uint64 PayloadFrame = 0;
		uint64 ExtensionFrame = 0;
		if (Snapshot.Payload.Num() != sizeof(uint64) || Snapshot.PresentationBodies.Num() != 1 ||
			Snapshot.PresentationBodies[0].Extension.Num() != sizeof(uint64))
		{
			Coherent.Store(false);
			break;
		}
		FMemory::Memcpy(&PayloadFrame, Snapshot.Payload.GetData(), sizeof(uint64));
		FMemory::Memcpy(&ExtensionFrame, Snapshot.PresentationBodies[0].Extension.GetData(), sizeof(uint64));
		if (PayloadFrame != Snapshot.NumFrame || ExtensionFrame != Snapshot.NumFrame)
		{
			Coherent.Store(false);
			break;
		}
	}
	Writer.Wait();
	FSimulationSnapshot FinalConcurrentSnapshot;
	if (ConcurrentBuffer.ReadLatest(FinalConcurrentSnapshot) &&
		FinalConcurrentSnapshot.Payload.Num() == sizeof(uint64) &&
		FinalConcurrentSnapshot.PresentationBodies.Num() == 1 &&
		FinalConcurrentSnapshot.PresentationBodies[0].Extension.Num() == sizeof(uint64))
	{
		uint64 PayloadFrame = 0;
		uint64 ExtensionFrame = 0;
		FMemory::Memcpy(&PayloadFrame, FinalConcurrentSnapshot.Payload.GetData(), sizeof(uint64));
		FMemory::Memcpy(&ExtensionFrame,
			FinalConcurrentSnapshot.PresentationBodies[0].Extension.GetData(), sizeof(uint64));
		Coherent.Store(Coherent.Load() && PayloadFrame == FinalConcurrentSnapshot.NumFrame &&
			ExtensionFrame == FinalConcurrentSnapshot.NumFrame);
	}
	else Coherent.Store(false);
	TestTrue(TEXT("canonical payload and presentation sidecar publish coherently"), Coherent.Load());
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FIAmSpeedFrameHashJournalTest,
	"IAmSpeed.Simulation.FrameHashJournal",
	EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::EngineFilter)

bool FIAmSpeedFrameHashJournalTest::RunTest(const FString& Parameters)
{
	Speed::SimulationBoundary::FFrameHashJournal Expected(3);
	Speed::SimulationBoundary::FFrameHashJournal Actual(3);
	TestTrue(TEXT("first expected hash"), Expected.Append(4, 100));
	TestTrue(TEXT("second expected hash"), Expected.Append(5, 200));
	TestTrue(TEXT("first actual hash"), Actual.Append(4, 100));
	TestTrue(TEXT("second actual hash"), Actual.Append(5, 201));
	TestFalse(TEXT("frames must increase"), Actual.Append(5, 202));
	const TOptional<FSimulationHashDivergence> Divergence = Expected.FirstDivergence(Actual);
	TestTrue(TEXT("divergence is reported"), Divergence.IsSet());
	TestEqual(TEXT("first divergent frame"), Divergence->NumFrame, uint64(5));
	Expected.RemoveFrom(5);
	TestEqual(TEXT("rollback removes restored and later hashes"), Expected.Num(), 1);
	TestTrue(TEXT("restored frame hash can be replaced"), Expected.Append(5, 201));
	TestFalse(TEXT("replacement eliminates divergence"), Expected.FirstDivergence(Actual).IsSet());
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FIAmSpeedSnapshotKinematicLayoutTest,
	"IAmSpeed.Simulation.SnapshotKinematicLayout",
	EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::EngineFilter)

bool FIAmSpeedSnapshotKinematicLayoutTest::RunTest(const FString& Parameters)
{
	TStrongObjectPtr<USpeedMovementComponent> First(NewObject<USpeedMovementComponent>());
	TStrongObjectPtr<USpeedMovementComponent> Second(NewObject<USpeedMovementComponent>());
	Speed::FSimulationWorld World;
	World.AddAdapter(*First);
	World.AddAdapter(*Second);
	World.RebuildOrderedAdapters();
	FRandomStream Random(19385);
	for (int32 Sample = 0; Sample < 1024; ++Sample)
	{
		SKinematic State;
		double* Fields[] = { &State.Location.X, &State.Location.Y, &State.Location.Z,
			&State.Velocity.X, &State.Velocity.Y, &State.Velocity.Z,
			&State.Acceleration.X, &State.Acceleration.Y, &State.Acceleration.Z,
			&State.Rotation.X, &State.Rotation.Y, &State.Rotation.Z, &State.Rotation.W,
			&State.AngularVelocity.X, &State.AngularVelocity.Y, &State.AngularVelocity.Z,
			&State.AngularAcceleration.X, &State.AngularAcceleration.Y, &State.AngularAcceleration.Z };
		for (double* Field : Fields)
		{
			// Arbitrary finite double bits, including subnormals and signed zero;
			// no numerical conversion or quaternion normalization belongs here.
			uint64 Bits = (uint64(Random.GetUnsignedInt()) << 32) | Random.GetUnsignedInt();
			if ((Bits & 0x7ff0000000000000ull) == 0x7ff0000000000000ull)
				Bits ^= 0x0010000000000000ull;
			if (Sample % 4 == 0) Bits = 0;
			if (Sample % 4 == 1) Bits = 0x8000000000000000ull;
			FMemory::Memcpy(Field, &Bits, sizeof(Bits));
		}
		First->SetKinematicState(State);
		Second->SetKinematicState(State);
		First->SetIsFrozen(Sample % 2 != 0);
		Second->SetIsFrozen(Sample % 2 == 0);
		const uint64 Frame = uint64(Sample);
		constexpr uint64 InputHash = 19385723;
		TArray<uint8> Expected;
		const auto OriginalAppend = [&Expected](const auto& Value)
		{
			Expected.Append(reinterpret_cast<const uint8*>(&Value), sizeof(Value));
		};
		OriginalAppend(uint32(2)); // Existing schema, not the implementation's writer.
		OriginalAppend(Frame);
		OriginalAppend(InputHash);
		OriginalAppend(uint32(2));
		for (USpeedMovementComponent* Component : { First.Get(), Second.Get() })
		{
			OriginalAppend(World.FindStableId(*Component));
			for (const double* Field : Fields) OriginalAppend(*Field);
			OriginalAppend(uint8(Component->IsFrozen()));
			OriginalAppend(uint32(0)); // No mechanic payload in this base adapter.
		}
		OriginalAppend(uint32(0)); // Active pairs.
		OriginalAppend(uint32(0)); // Pending pairs.
		const FSimulationSnapshot Snapshot = World.CaptureSnapshot(Frame, InputHash);
		if (!TestTrue(TEXT("batched fields keep the original bytes, including the unaligned second body"),
			Snapshot.Payload == Expected)) return false;
		const FSimulationSnapshot WithPresentation = World.CaptureSnapshot(Frame, InputHash, true);
		if (!TestTrue(TEXT("presentation capture leaves canonical bytes unchanged"),
			WithPresentation.Payload == Snapshot.Payload) ||
			!TestEqual(TEXT("presentation capture leaves canonical hash unchanged"),
				WithPresentation.StateHash, Snapshot.StateHash) ||
			!TestEqual(TEXT("presentation capture includes every ordered body"),
				WithPresentation.PresentationBodies.Num(), 2)) return false;
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FIAmSpeedSnapshotRestoreTest,
	"IAmSpeed.Simulation.SnapshotRestore",
	EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::EngineFilter)

bool FIAmSpeedSnapshotRestoreTest::RunTest(const FString& Parameters)
{
	USpeedMovementComponent* Component = NewObject<USpeedMovementComponent>();
	Speed::FSimulationWorld World;
	TestTrue(TEXT("component registers"), World.AddAdapter(*Component));
	TestTrue(TEXT("registration publishes stable id"), Component->GetPublishedSimulationStableId() != 0);
	World.RebuildOrderedAdapters();

	SKinematic ExpectedState;
	ExpectedState.Location = FVector(100.25, -20.5, 77.75);
	ExpectedState.Velocity = FVector(2.0, 3.0, 4.0);
	ExpectedState.Acceleration = FVector(-5.0, 6.0, 7.0);
	ExpectedState.Rotation = FQuat(FVector::UpVector, 0.25);
	ExpectedState.AngularVelocity = FVector(0.1, 0.2, 0.3);
	ExpectedState.AngularAcceleration = FVector(0.4, 0.5, 0.6);
	Component->SetKinematicState(ExpectedState);
	Component->SetIsFrozen(true);
	const uint64 InputHash = 123456789u;
	const FSimulationSnapshot Snapshot = World.CaptureSnapshot(42, InputHash);

	SKinematic MutatedState;
	MutatedState.Location = FVector(-999.0, 0.0, 0.0);
	Component->SetKinematicState(MutatedState);
	Component->SetIsFrozen(false);
	TestTrue(TEXT("valid snapshot restores"), World.RestoreSnapshot(Snapshot, InputHash));
	TestEqual(TEXT("location is restored"),
		FVector(Component->GetKinematicState().Location), FVector(ExpectedState.Location));
	TestEqual(TEXT("velocity is restored"),
		FVector(Component->GetKinematicState().Velocity), FVector(ExpectedState.Velocity));
	TestEqual(TEXT("rotation is restored"),
		Component->GetKinematicState().Rotation, ExpectedState.Rotation);
	TestTrue(TEXT("frozen state is restored"), Component->IsFrozen());
	const FSimulationSnapshot RoundTrip = World.CaptureSnapshot(42, InputHash);
	TestEqual(TEXT("round-trip snapshot hash is exact"), RoundTrip.StateHash, Snapshot.StateHash);

	FSimulationSnapshot Corrupted = Snapshot;
	Corrupted.Payload.Last() ^= 1;
	TestFalse(TEXT("corrupted payload is rejected"), World.RestoreSnapshot(Corrupted, InputHash));
	TestEqual(TEXT("rejected restore leaves live state unchanged"),
		World.CaptureSnapshot(42, InputHash).StateHash, Snapshot.StateHash);
	TestFalse(TEXT("wrong input history is rejected"), World.RestoreSnapshot(Snapshot, InputHash + 1));
	const uint64 FirstStableId = Component->GetPublishedSimulationStableId();
	TestTrue(TEXT("component removes"), World.RemoveAdapter(*Component));
	TestEqual(TEXT("removal clears published stable id"), Component->GetPublishedSimulationStableId(), uint64(0));
	TestTrue(TEXT("component re-registers"), World.AddAdapter(*Component));
	TestTrue(TEXT("re-registration never reuses stable id"), Component->GetPublishedSimulationStableId() > FirstStableId);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FIAmSpeedPersistentPairIndexTest,
	"IAmSpeed.Simulation.PersistentPairIndex",
	EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::EngineFilter)

bool FIAmSpeedPersistentPairIndexTest::RunTest(const FString& Parameters)
{
	USphereSubBody* BodyA = NewObject<USphereSubBody>();
	UBoxSubBody* BodyB = NewObject<UBoxSubBody>();
	const uint32 LowId = FMath::Min(BodyA->GetUniqueID(), BodyB->GetUniqueID());
	const uint32 HighId = FMath::Max(BodyA->GetUniqueID(), BodyB->GetUniqueID());
	const uint64 PairKey = (static_cast<uint64>(LowId) << 32) | HighId;

	Speed::FSimulationWorld World;
	World.AddPendingRollingContactPair(PairKey, *BodyA, *BodyB);
	TestNotNull(TEXT("pending pair is indexed"), World.FindPendingRollingContactPair(PairKey));
	TestTrue(TEXT("pending pair is promoted"), World.ActivatePendingRollingContactPair(PairKey));
	TestNull(TEXT("promotion removes pending index"), World.FindPendingRollingContactPair(PairKey));
	TestNotNull(TEXT("promotion adds active index"), World.FindDynamicContactPair(PairKey));
	const TSet<uint64>* BodyPairs = World.FindDynamicContactPairKeys(BodyA->GetUniqueID());
	TestTrue(TEXT("body adjacency index contains pair"), BodyPairs && BodyPairs->Contains(PairKey));

	World.RemoveDynamicContactPairAtSwap(World.FindDynamicContactPairIndex(PairKey));
	TestNull(TEXT("removal clears active index"), World.FindDynamicContactPair(PairKey));
	TestNull(TEXT("removal clears body adjacency index"),
		World.FindDynamicContactPairKeys(BodyA->GetUniqueID()));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FIAmSpeedSimulationWorkerLifecycleTest,
	"IAmSpeed.Simulation.WorkerLifecycle",
	EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::EngineFilter)

bool FIAmSpeedSimulationWorkerLifecycleTest::RunTest(const FString& Parameters)
{
	TAtomic<int32> WorkCount = 0;
	TAtomic<int32> WaitCount = 0;
	FSimulationWorker Worker(
		[&WorkCount]()
		{
			const int32 Count = ++WorkCount;
			return Count >= 3
				? ESimulationWorkerResult::Complete
				: ESimulationWorkerResult::Advanced;
		},
		[&WaitCount](FSimulationWorkerWaitContext&)
		{
			++WaitCount;
		});
	TestTrue(TEXT("worker starts"), Worker.Start());
	const double Deadline = FPlatformTime::Seconds() + 1.0;
	while (Worker.IsRunning() && FPlatformTime::Seconds() < Deadline)
	{
		FPlatformProcess::SleepNoStats(0.001f);
	}
	Worker.StopAndJoin();
	TestEqual(TEXT("worker stops on terminal result"), WorkCount.Load(), 3);
	TestEqual(TEXT("pacing policy runs only between committed frames"), WaitCount.Load(), 2);
	TestFalse(TEXT("joined worker is no longer running"), Worker.IsRunning());
	return true;
}

namespace
{
    Speed::PublicationCadence::FStartOutcome MakePublicationCadenceOutcome(double Interval = 1.0 / 300.0)
    {
        Speed::PublicationCadence::FStartOutcome Outcome;
        Outcome.ActualIntervalSeconds = Outcome.TargetIntervalSeconds = Interval;
        Outcome.BaseIntervalSeconds = 1.0 / 300.0;
        Outcome.HasPreviousStart = true;
        return Outcome;
    }
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FIAmSpeedRealTimeFramePacerTest,
	"IAmSpeed.Simulation.RealTimeFramePacer",
	EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::EngineFilter)

bool FIAmSpeedRealTimeFramePacerTest::RunTest(const FString& Parameters)
{
	constexpr double FrameIntervalSeconds = 1.0 / 300.0;
	FRealTimeFramePacer Pacer;
	const FRealTimeFramePacer::FFrameStartSample First =
		Pacer.BeginFrame(10.0, FrameIntervalSeconds);
	TestFalse(TEXT("first frame has no preceding interval"), First.bHasPreviousStart);
	TestEqual(TEXT("first deadline is based on its actual start"),
		First.NextDeadlineSeconds, 10.0 + FrameIntervalSeconds);

	constexpr double RecoverableLatenessSeconds = 0.0006;
	const double LateStartSeconds =
		10.0 + FrameIntervalSeconds + RecoverableLatenessSeconds;
	const FRealTimeFramePacer::FFrameStartSample Late =
		Pacer.BeginFrame(LateStartSeconds, FrameIntervalSeconds);
	TestTrue(TEXT("late frame reports its preceding interval"), Late.bHasPreviousStart);
	TestEqual(TEXT("late interval is measured from actual starts"),
		Late.IntervalSeconds, FrameIntervalSeconds + RecoverableLatenessSeconds);
	const double ExpectedRecoveryPerInterval = RecoverableLatenessSeconds / 3.0;
	TestTrue(TEXT("ordinary lateness is spread over three intervals"),
		FMath::IsNearlyEqual(
			Late.NextDeadlineSeconds,
			LateStartSeconds + FrameIntervalSeconds - ExpectedRecoveryPerInterval,
			1.e-12));
	TestFalse(TEXT("ordinary lateness fits within the bounded recovery policy"),
		Late.bRecoveryLimited);

	const FRealTimeFramePacer::FFrameStartSample Recovery2 =
		Pacer.BeginFrame(Late.NextDeadlineSeconds, FrameIntervalSeconds);
	const FRealTimeFramePacer::FFrameStartSample Recovery3 =
		Pacer.BeginFrame(Recovery2.NextDeadlineSeconds, FrameIntervalSeconds);
	TestTrue(TEXT("three smoothed intervals recover the original phase"),
		FMath::IsNearlyEqual(
			Recovery3.NextDeadlineSeconds,
			10.0 + FrameIntervalSeconds * 4.0,
			1.e-12));

	Pacer.Reset();
	Pacer.BeginFrame(15.0, FrameIntervalSeconds);
	const FRealTimeFramePacer::FFrameStartSample LargeHitch = Pacer.BeginFrame(
		15.0 + FrameIntervalSeconds * 4.0, FrameIntervalSeconds);
	TestTrue(TEXT("large hitch reports bounded recovery"), LargeHitch.bRecoveryLimited);
	TestTrue(TEXT("large hitch cannot shorten the next interval by more than 25 percent"),
		LargeHitch.NextDeadlineSeconds >=
			15.0 + FrameIntervalSeconds * 4.75 - UE_DOUBLE_SMALL_NUMBER);
	const FRealTimeFramePacer::FFrameCountExpectation TenMillisecondTick =
		FRealTimeFramePacer::BuildFrameCountExpectation(0.010, FrameIntervalSeconds);
	TestEqual(TEXT("10 ms tick expects at least three physical frames"),
		TenMillisecondTick.MinimumFrames, uint64(3));
	TestEqual(TEXT("clock phase allows a fourth physical frame"),
		TenMillisecondTick.MaximumFrames, uint64(4));

    // Independent counterexamples preserve lawful recovery/commit latency while
    // actual early starts, limited late starts and incomplete evidence stay red.
    {
        using namespace Speed::PublicationCadence;
        constexpr double Dt = 1.0 / 300.0;
        const auto Put = [this](FHistory& H, unsigned F, unsigned Serial, double Start,
            double Commit, FStartOutcome Outcome = MakePublicationCadenceOutcome(), unsigned Epoch = 1)
        {
            H.Publish(F, Serial, Commit, {Epoch, Start, true});
            TestTrue(TEXT("publication timing completes exact serial/start"), H.Complete(Serial, Start, Outcome));
        };
 {FHistory H;FObserver O;TestTrue(TEXT("publication cadence contract cell 1"), !H.Observe(O,0,.00025).Available);}
 {FHistory H;FObserver O;Put(H,0,1,0,.0001);H.Observe(O,.0002,.00025);for(unsigned i=1;i<=3;++i)Put(H,i,i+1,i*Dt,i*Dt+.0001);auto R=H.Observe(O,.0102,.00025);TestTrue(TEXT("publication cadence contract cell 2"), R.Publications==3&&!R.EarlyStart&&!R.LateStart&&R.HistoryComplete);}
 // Unequal actor-tick phase does not fabricate a frame-start violation.
 {FHistory H;FObserver O;Put(H,0,1,-.004333333,-.0042);H.Observe(O,-.0011,.00025);for(unsigned i=1;i<=4;++i)Put(H,i,i+1,-.004333333+i*Dt,-.004233333+i*Dt);auto R=H.Observe(O,.0092,.00025);TestTrue(TEXT("publication cadence contract cell 3"), R.Publications==4&&!R.EarlyStart&&!R.LateStart);}
 // Four lawful recovery starts fit into 8.67ms; there is no global 400Hz band.
 {FHistory H;FObserver O;Put(H,0,1,-.003333333,-.0032);H.Observe(O,-.00001,.00025);for(unsigned i=1;i<=4;++i)Put(H,i,i+1,(i-1)*.0025,(i-1)*.0025+.0001,MakePublicationCadenceOutcome(.0025));auto R=H.Observe(O,.008661721,.00025);TestTrue(TEXT("publication cadence contract cell 4"), R.Publications==4&&!R.EarlyStart&&!R.LateStart);}
 // Variable start-to-commit latency cannot turn regular starts into fast physics.
 {FHistory H;FObserver O;Put(H,0,1,-Dt,-.0032);H.Observe(O,.0028,.00025);Put(H,1,2,0,.0029);Put(H,2,3,Dt,.0034);Put(H,3,4,2*Dt,.0067);Put(H,4,5,3*Dt,.0101);auto R=H.Observe(O,.0102,.00025);TestTrue(TEXT("publication cadence contract cell 5"), R.Publications==4&&!R.EarlyStart&&!R.LateStart);}
 {FHistory H;FObserver O;Put(H,0,1,0,.0001);H.Observe(O,.0002,.00025);auto S=MakePublicationCadenceOutcome();S.ActualIntervalSeconds=Dt-.0003;Put(H,1,2,.003,.0031,S);TestTrue(TEXT("publication cadence contract cell 6"), H.Observe(O,.0032,.00025).EarlyStart);}
 {FHistory H;FObserver O;Put(H,0,1,0,.0001);H.Observe(O,.0002,.00025);auto S=MakePublicationCadenceOutcome();S.ActualIntervalSeconds=.008608771;S.RecoveryLimited=true;Put(H,1,2,.008608771,.0088,S);TestTrue(TEXT("publication cadence contract cell 7"), H.Observe(O,.009,.00025).LateStart);}
 {FHistory H;FObserver O;Put(H,10,1,0,.0001);H.Observe(O,.0002,.00025);Put(H,2,2,.003,.0031,MakePublicationCadenceOutcome(),2);auto R=H.Observe(O,.004,.00025);TestTrue(TEXT("publication cadence contract cell 8"), R.Rebased&&!R.FrameAccountingMismatch);}
 {FHistory H;FObserver O;Put(H,0,1,0,.0001);H.Observe(O,.0002,.00025);H.Publish(1,2,.0034,{1,Dt,true});auto R=H.Observe(O,.0035,.00025);TestTrue(TEXT("publication cadence contract cell 9"), R.Publications==0);TestTrue(TEXT("publication cadence contract cell 10"), H.Complete(2,Dt,MakePublicationCadenceOutcome()));TestTrue(TEXT("publication cadence contract cell 11"), H.Observe(O,.0036,.00025).Publications==1);TestTrue(TEXT("publication cadence contract cell 12"), !H.Complete(2,Dt,MakePublicationCadenceOutcome()));}
 {FHistory H;FObserver O;Put(H,0,1,0,.0001);H.Observe(O,.0002,.00025);for(unsigned i=1;i<=257;++i)Put(H,i,i+1,i*Dt,i*Dt+.0001);TestTrue(TEXT("publication cadence contract cell 13"), !H.Observe(O,1,.00025).HistoryComplete);}
 {FHistory H;FObserver O;Put(H,0,1,0,.0001);H.Observe(O,.0002,.00025);Put(H,2,2,Dt,Dt+.0001);TestTrue(TEXT("publication cadence contract cell 14"), H.Observe(O,.004,.00025).FrameAccountingMismatch);}
 {FHistory H;FObserver O;Put(H,0,1,0,.0001);TestTrue(TEXT("publication cadence contract cell 15"), !H.Observe(O,0,.00025).HistoryComplete);}

    }

	Pacer.Reset();
	TestFalse(TEXT("reset starts a new pacing sequence"),
		Pacer.BeginFrame(20.0, FrameIntervalSeconds).bHasPreviousStart);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FIAmSpeedSimulationWorkerRealTimeSpacingTest,
	"IAmSpeed.Simulation.WorkerRealTimeSpacing",
	EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::EngineFilter)

bool FIAmSpeedSimulationWorkerRealTimeSpacingTest::RunTest(const FString& Parameters)
{
	constexpr int32 TargetFrameCount = 12;
	constexpr double FrameIntervalSeconds = 1.0 / 300.0;
	FRealTimeFramePacer Pacer;
	TArray<double> FrameStarts;
	TArray<double> ScheduledStarts;
	FrameStarts.Reserve(TargetFrameCount);
	ScheduledStarts.Reserve(TargetFrameCount);
	FSimulationWorker Worker(
		[&Pacer, &FrameStarts, &ScheduledStarts]()
		{
			const double StartSeconds = FPlatformTime::Seconds();
			FrameStarts.Add(StartSeconds);
			ScheduledStarts.Add(Pacer.GetNextDeadlineSeconds());
			Pacer.BeginFrame(StartSeconds, FrameIntervalSeconds);
			return FrameStarts.Num() >= TargetFrameCount
				? ESimulationWorkerResult::Complete
				: ESimulationWorkerResult::Advanced;
		},
		[&Pacer](FSimulationWorkerWaitContext& WaitContext)
		{
			WaitContext.WaitUntil(Pacer.GetNextDeadlineSeconds(), 0.00025);
		});
	TestTrue(TEXT("paced worker starts"), Worker.Start());
	const double CompletionDeadline = FPlatformTime::Seconds() + 2.0;
	while (Worker.IsRunning() && FPlatformTime::Seconds() < CompletionDeadline)
	{
		FPlatformProcess::SleepNoStats(0.001f);
	}
	Worker.StopAndJoin();
	TestEqual(TEXT("paced worker completes every requested frame"),
		FrameStarts.Num(), TargetFrameCount);
	for (int32 Index = 1; Index < FrameStarts.Num(); ++Index)
	{
		TestTrue(FString::Printf(TEXT("frame start %d respects its smoothed deadline"), Index),
			FrameStarts[Index] >= ScheduledStarts[Index] - 0.000001);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FIAmSpeedSimulationWorkerPauseBoundaryTest,
	"IAmSpeed.Simulation.WorkerPauseBoundary",
	EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::EngineFilter)

bool FIAmSpeedSimulationWorkerPauseBoundaryTest::RunTest(const FString& Parameters)
{
	TAtomic<int32> WorkCount = 0;
	FSimulationWorker Worker(
		[&WorkCount]()
		{
			++WorkCount;
			return ESimulationWorkerResult::Advanced;
		},
		[](FSimulationWorkerWaitContext& WaitContext)
		{
			WaitContext.WaitUntil(FPlatformTime::Seconds() + 0.001);
		});
	TestTrue(TEXT("worker starts"), Worker.Start());
	const double StartDeadline = FPlatformTime::Seconds() + 1.0;
	while (WorkCount.Load() == 0 && FPlatformTime::Seconds() < StartDeadline)
	{
		FPlatformProcess::SleepNoStats(0.001f);
	}

	Worker.Pause();
	const int32 PausedWorkCount = WorkCount.Load();
	FPlatformProcess::SleepNoStats(0.02f);
	TestEqual(TEXT("pause returns at a stable frame boundary"),
		WorkCount.Load(), PausedWorkCount);

	Worker.Resume();
	const double ResumeDeadline = FPlatformTime::Seconds() + 1.0;
	while (WorkCount.Load() == PausedWorkCount &&
		FPlatformTime::Seconds() < ResumeDeadline)
	{
		FPlatformProcess::SleepNoStats(0.001f);
	}
	TestTrue(TEXT("resume advances the next canonical frame"),
		WorkCount.Load() > PausedWorkCount);
	Worker.StopAndJoin();
	return true;
}

#endif
