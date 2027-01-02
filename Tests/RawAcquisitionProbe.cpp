#include "IAmSpeed/Input/RawAcquisitionJournal.h"
#include "IAmSpeed/Input/InputStreamV2.h"
#include "IAmSpeed/Input/ControlActionReader.h"
#include "IAmSpeed/Input/ControlBatchPolicy.h"
#include "IAmSpeed/Input/ControlApplicationJournal.h"
#include "IAmSpeed/Input/InputAcquisitionWorker.h"
#include "IAmSpeed/Input/SameFrameInputOwner.h"
#if defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include "IAmSpeed/Input/Windows/PreciseCadenceWait.h"
#endif
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <future>
#include <iostream>
#include <stdexcept>

using namespace Speed::Input::V2;
static unsigned Checks = 0;
static void Check(bool Value, const char* Message)
{ ++Checks; if (!Value) { std::cerr << "FAIL " << Message << '\n'; std::exit(1); } }
static FAcquiredRawState Reading(std::uint64_t Sequence, bool Held, bool Fresh = false, std::uint64_t Generation = 1)
{
	FAcquiredRawState R; R.DeviceId = 1; R.Sequence = Sequence; R.TimestampMicroseconds = Sequence;
	R.Generation = {Generation}; R.FreshBaseline = Fresh; R.State.Count = 1;
	R.State.Values[0] = {{ERawControlKind::KeyboardUsage, 4}, Held ? 1.0f : 0.0f}; return R;
}
static FRawAcquisitionBatch Batch(std::initializer_list<FAcquiredRawState> Readings)
{
	FRawAcquisitionBatch B; for (const auto& R : Readings) B.Readings[B.Count++] = R; return B;
}
static auto Contract()
{
	FInputActionContractDescription D; D.Revision = {1}; D.Actions = FInputActionContract::BaseActions();
	FActionDefinition A; A.Id = 3; A.Owner = "Fixture"; A.Name = "Button"; A.Wiring = EActionWiring::Wired;
	D.Actions.push_back(A); D.Mapping = {{{ERawControlKind::KeyboardUsage, 4}, 3, 1}};
	D.Physical = {{0, EPhysicalDestination::Throttle}, {1, EPhysicalDestination::Brake}, {2, EPhysicalDestination::Steering}};
	return FInputActionContract::Create(D);
}
int main()
{
	{
		const auto Request = [](EControlCommand Command, std::uint32_t Ordinal)
		{
			FControlRequest R; R.Session = 50; R.Command = Command;
			R.Ordinal = Ordinal; R.State = EStateAction::Started; return R;
		};
		const auto Up = Request(EControlCommand::AutoControl, 0);
		const auto Pause = Request(EControlCommand::Pause, 1);
		const auto Reset = Request(EControlCommand::ResetWorld, 2);
		const auto Verify = [&](std::initializer_list<FControlRequest> Requests,
			bool PausedAtStart, bool PausedNow, bool ExpectSuppressed, const char* Message)
		{
			FControlRequests B; B.Status = EControlRead::Batch;
			B.Requests.assign(Requests);
			FControlApplicationJournal Receipts;
			bool Valid = true;
			for (const auto& R : B.Requests)
			{
				const bool Suppressed = SuppressGameplayControl(B, R, PausedAtStart, PausedNow);
				Valid &= R.Command == EControlCommand::Pause || Suppressed == ExpectSuppressed;
				Valid &= Receipts.Record(R, Suppressed ? EControlApplication::Rejected : EControlApplication::Applied);
			}
			const auto Read = Receipts.Read(0);
			Valid &= Read.Receipts.size() == B.Requests.size();
			for (std::size_t I = 0; I < B.Requests.size(); ++I)
				Valid &= Read.Receipts[I].Result == (B.Requests[I].Command != EControlCommand::Pause && ExpectSuppressed
					? EControlApplication::Rejected : EControlApplication::Applied);
			Check(Valid, Message);
		};
		Verify({Up, Pause, Reset}, false, false, true, "Up before Pause cannot dispatch gameplay; refusals retained");
		Verify({Pause, Up, Reset}, false, false, true, "Pause before Up cannot dispatch gameplay; refusals retained");
		Verify({Pause, Up, Pause}, false, false, true, "two Pause starts do not reopen same-batch gameplay");
		Verify({Up, Reset}, true, false, true, "paused batch remains suppressed after resume request");
		Verify({Up, Reset}, false, false, false, "fresh unpaused batch resumes gameplay");
		FControlRequests Resync; Resync.Status = EControlRead::Resynchronized;
		Check(Resync.Requests.empty() && !SuppressGameplayControl(Resync, Up, false, false),
			"resync contains no invented pause edge or gameplay receipt");
	}
	{
		FRawAcquisitionJournal Hub(33);
		Check(!Hub.FreezeForOwner(0) && !Hub.CloseFrozenCutoff({}),
			"zero cutoff after failed preparation releases no lock");
		Check(Hub.Publish(Hub.BeginAcquisition(), Batch({Reading(1, false, true)})),
			"failed freeze does not obstruct later baseline");
		const auto Cutoff = Hub.FreezeForOwner(0);
		Check(bool(Cutoff), "owner freezes after failed preparation");
		auto WrongThread = std::async(std::launch::async, [&] { return Hub.CloseFrozenCutoff(*Cutoff); });
		Check(WrongThread.wait_for(std::chrono::seconds(2)) == std::future_status::ready && !WrongThread.get(),
			"foreign close rejected without unlocking owner lease");
		Check(Hub.Poll(0) && Hub.CloseFrozenCutoff(*Cutoff), "owner closes after foreign misuse");
		Check(!Hub.CloseFrozenCutoff(*Cutoff), "double close cannot reuse released lease");
	}
	{
		FRawAcquisitionJournal Hub(34);
		Check(Hub.Publish(Hub.BeginAcquisition(), Batch({Reading(1, true, true)})), "shutdown fixture baseline");
		const auto Cutoff = Hub.FreezeForOwner(0);
		Check(Cutoff && Hub.Poll(0), "shutdown fixture frozen cutoff");
		std::atomic<bool> Entered{false};
		auto Shutdown = std::async(std::launch::async, [&]
		{
			Entered = true;
			const auto Cancel = Hub.CancelLifecycle();
			Hub.Close();
			return Cancel == ELifecycleResult::Applied;
		});
		while (!Entered) std::this_thread::yield();
		Check(Shutdown.wait_for(std::chrono::milliseconds(10)) == std::future_status::timeout,
			"concurrent shutdown waits for owner cutoff");
		Check(Hub.CloseFrozenCutoff(*Cutoff), "owner releases before lifecycle shutdown");
		Check(Shutdown.wait_for(std::chrono::seconds(2)) == std::future_status::ready && Shutdown.get(),
			"concurrent cancel and close complete after owner release");
	}
	{
		struct FThrowingRaw final : IRawInputSource
		{
			std::shared_ptr<FRawAcquisitionJournal> Journal;
			explicit FThrowingRaw(std::shared_ptr<FRawAcquisitionJournal> In) : Journal(std::move(In)) {}
			IInputProducerPollFence* PollFence() noexcept override { return Journal.get(); }
			std::optional<FRawInputSample> Poll(Speed::Input::FFrameNumber N) override
			{ (void)Journal->Poll(N); throw std::runtime_error("mapping fixture"); }
		};
		auto Hub = std::make_shared<FRawAcquisitionJournal>(35);
		Check(Hub->Publish(Hub->BeginAcquisition(), Batch({Reading(1, true, true)})),
			"exception fixture baseline");
		auto C = Contract();
		auto Producer = FDeviceInputProducer::Create(std::make_shared<FThrowingRaw>(Hub), C,
			{35}, {Speed::Input::EProducerKind::Device, 35}, 0);
		FOwnerInputBinding Binding{35, {Speed::Input::EProducerKind::Device, 35}, {35}, C, {}};
		auto Owner = FSameFrameInputOwner::Create(std::move(Producer), Binding, 0);
		Check(bool(Owner), "exception fixture owner constructed");
		const auto Rejected = Owner->Poll(0);
		Check(Rejected.Status == EOwnerInputStatus::ResyncRequired
			&& Owner->GetLastPollFailure() == EOwnerPollFailure::Exception,
			"producer exception rejects the frame without publication");
		auto Acquisition = std::async(std::launch::async, [&]
		{ auto Admission = Hub->ReserveAcquisition(); return Admission.owns_lock(); });
		Check(Acquisition.wait_for(std::chrono::seconds(2)) == std::future_status::ready && Acquisition.get(),
			"producer exception closed the journal cutoff lease");
	}
	{
		FRawAcquisitionJournal Hub(31);
		Check(Hub.Publish(Hub.BeginAcquisition(), Batch({Reading(1, true, true)})), "cutoff fixture baseline");
		const auto Cutoff = Hub.FreezeForOwner(0);
		Check(Cutoff && Hub.Poll(0), "physical cutoff freezes first state");
		std::atomic<bool> Entered{false};
		auto Recovery = std::async(std::launch::async, [&]
		{
			Entered = true;
			auto Admission = Hub.ReserveAcquisition();
			const auto Ticket = Hub.BeginAcquisition();
			Hub.Invalidate();
			return Hub.Publish(Ticket, Batch({Reading(2, false, true, 2)}));
		});
		while (!Entered) std::this_thread::yield();
		Check(Recovery.wait_for(std::chrono::milliseconds(10)) == std::future_status::timeout,
			"acquisition recovery waits until frozen physical cutoff closes");
		Check(Hub.CloseFrozenCutoff(*Cutoff), "pre-recovery physical cutoff closes unchanged");
		Check(Recovery.wait_for(std::chrono::seconds(2)) == std::future_status::ready && Recovery.get(),
			"invalidation and fresh baseline publish after cutoff");
		const auto Next = Hub.FreezeForOwner(1);
		const auto Neutral = Hub.Poll(1);
		Check(Next && Neutral && Neutral->Status == ERawSampleStatus::Resync && Neutral->Changes.empty()
			&& Hub.CloseFrozenCutoff(*Next), "next cutoff is one fresh neutral baseline");
	}
	{
		FRawAcquisitionJournal Hub(32);
		Check(Hub.Publish(Hub.BeginAcquisition(), Batch({Reading(1, true, true)})), "pre-recovery fixture baseline");
		auto Admission = Hub.ReserveAcquisition();
		const auto Ticket = Hub.BeginAcquisition();
		Hub.Invalidate();
		auto Physical = std::async(std::launch::async, [&]
		{
			const auto Cutoff = Hub.FreezeForOwner(0);
			const auto Sample = Hub.Poll(0);
			return Cutoff && Sample && Sample->Status == ERawSampleStatus::Resync
				&& Sample->Changes.empty() && Hub.CloseFrozenCutoff(*Cutoff);
		});
		Check(Physical.wait_for(std::chrono::milliseconds(10)) == std::future_status::timeout,
			"physical freeze cannot split invalidation from neutral publish");
		Check(Hub.Publish(Ticket, Batch({Reading(2, false, true, 2)})), "recovery publishes within acquisition transaction");
		Admission.unlock();
		Check(Physical.wait_for(std::chrono::seconds(2)) == std::future_status::ready && Physical.get(),
			"physical poll resumes only after complete recovery");
	}
	{
		FRawAcquisitionJournal Hub(21);
		auto R = Reading(1, true, true); R.Kind = ERawDeviceKind::Desktop;
		Check(R.State.IsValid(R.Kind), "desktop state structurally representable");
		Check(!Hub.Publish(Hub.BeginAcquisition(), Batch({R})) && !Hub.ReadControlBaseline(),
			"legacy journal rejects desktop without versioned provenance lifecycle envelope");
		R.Kind = ERawDeviceKind::Keyboard;
		Check(Hub.Publish(Hub.BeginAcquisition(), Batch({R})), "rejected desktop batch did not advance journal sequence");
	}
	{
		auto D = Contract()->GetDescription(); D.Mapping.push_back({{ERawControlKind::KeyboardUsage, 5}, 3, 1});
		auto C = FInputActionContract::Create(D); Check(bool(C), "OR binding fixture");
		FActionMapper Mapper(C, {1}, {Speed::Input::EProducerKind::Device, 7});
		FRawAcquisitionJournal Hub(13);
		auto A = Reading(1, true, true); A.State.Count = 2; A.State.Values[1] = {{ERawControlKind::KeyboardUsage, 5}, 0};
		Check(Hub.Publish(Hub.BeginAcquisition(), Batch({A})), "atomic OR baseline");
		Check(bool(Mapper.Map(*Hub.Poll(0), 0).Frame), "OR baseline mapped");
		auto B = A; B.Sequence = B.TimestampMicroseconds = 2; B.FreshBaseline = false;
		B.State.Values[0].Value = 0; B.State.Values[1].Value = 1;
		Check(Hub.Publish(Hub.BeginAcquisition(), Batch({B})), "simultaneous OR handover acquisition");
		const auto M = Mapper.Map(*Hub.Poll(1), 1);
		Check(M.Frame && M.Frame->GetData().Values[3] == 1 && M.Frame->GetData().Transitions.empty(), "atomic reading creates no false completed started on OR handover");
	}
	{
		auto Hub = std::make_shared<FRawAcquisitionJournal>(12);
		auto Reader = FControlActionReader::Create(Contract(), Hub, {Speed::Input::EProducerKind::Device, 7}, 12, {{3, EControlCommand::Pause}});
		Check(bool(Reader), "control actions use same action contract");
		Check(Hub->Publish(Hub->BeginAcquisition(), Batch({Reading(1, false, true), Reading(2, true), Reading(3, false)})), "control startup batch");
		const auto First = Reader->Read();
		Check(First.Status == EControlRead::Batch && First.Requests.size() == 2
			&& First.Requests[0].State == EStateAction::Started && First.Requests[1].State == EStateAction::Completed
			&& First.Requests[0].AcquisitionSequence == 2 && First.Requests[0].Session == 12, "first observer retains short press with acquisition identity");
		Check(Reader->Read().Status == EControlRead::NoChange, "control cursor no duplicate requests");
		const auto Barrier = Hub->Invalidate();
		Check(Barrier.Session == 12 && Barrier.Serial == 3 && Barrier.BarrierBefore == 0
			&& Barrier.BarrierAfter == 4, "invalidation receipt captures barrier change under lock");
		Check(!Hub->ReadControlBaseline() && Reader->Read().Status == EControlRead::WaitingForBaseline, "gap cannot resync from stale cache");
		Check(Hub->Publish(Hub->BeginAcquisition(), Batch({Reading(4, true, true)})), "control recovery fresh held");
		const auto Resync = Reader->Read();
		Check(Resync.Status == EControlRead::Resynchronized && Resync.Requests.empty()
			&& Resync.HistoryStatus == EAcquisitionRead::Gap && Resync.NeedsBaselineBeforeRead
			&& Resync.PreviousSerial == 3 && Resync.LatestSerial == 4 && Resync.BaselineSerial == 4
			&& Resync.ControlBarrier == 4 && Resync.InvalidationBarrier && !Resync.RingOverflow,
			"barrier recovery reports exact cause without synthetic control start");
		Check(Hub->Publish(Hub->BeginAcquisition(), Batch({Reading(5, false), Reading(6, true)})), "post recovery transitions");
		const auto Recovered = Reader->Read();
		Check(Recovered.Requests.size() == 2 && Recovered.Requests[0].State == EStateAction::Completed
			&& Recovered.Requests[1].State == EStateAction::Started, "recovery continues from exact held baseline");
	}
	{
		auto Hub = std::make_shared<FRawAcquisitionJournal>(14);
		auto Reader = FControlActionReader::Create(Contract(), Hub,
			{Speed::Input::EProducerKind::Device, 7}, 14, {{3, EControlCommand::Pause}});
		Check(bool(Reader), "capacity diagnostic reader");
		bool Published = true;
		for (std::uint64_t I = 1; I <= FRawAcquisitionJournal::Capacity + 1; ++I)
			Published &= Hub->Publish(Hub->BeginAcquisition(), Batch({Reading(I, false, true)}));
		Check(Published, "fresh baselines fill control history without physical change overflow");
		const auto Resync = Reader->Read();
		Check(Resync.Status == EControlRead::Resynchronized && Resync.Requests.empty()
			&& Resync.HistoryStatus == EAcquisitionRead::Gap && !Resync.NeedsBaselineBeforeRead
			&& Resync.PreviousSerial == 0 && Resync.LatestSerial == FRawAcquisitionJournal::Capacity + 1
			&& Resync.BaselineSerial == Resync.LatestSerial && Resync.ControlBarrier == 0
			&& Resync.RingOverflow && !Resync.InvalidationBarrier,
			"ring overflow reports exact capacity cause without replay");
	}
	{
		struct FDeferredSource final : IInputAcquisition
		{
			std::mutex Mutex; std::condition_variable Changed;
			bool Entered = false, Release = false;
			EAcquisitionPumpResult Pump() override
			{
				std::unique_lock<std::mutex> Lock(Mutex);
				Entered = true; Changed.notify_all();
				Changed.wait(Lock, [&] { return Release; });
				return EAcquisitionPumpResult::Installed;
			}
			bool Close() override { return true; }
		};
		auto Source = std::make_shared<FDeferredSource>();
		FInputAcquisitionWorker Worker(Source);
		Check(Worker.Start(std::chrono::microseconds(1000)), "deferred acquisition starts without publication");
		{
			std::unique_lock<std::mutex> Lock(Source->Mutex);
			Check(Source->Changed.wait_for(Lock, std::chrono::seconds(2), [&] { return Source->Entered; }),
				"deferred acquisition enters OS pump independently");
		}
		Check(Worker.StartupState(std::chrono::seconds(2)) == EAcquisitionStartup::Waiting,
			"host can service an unpublished acquisition without blocking");
		Check(!Worker.IsStartupTimedOut(std::chrono::seconds(2)) && !Worker.IsStartupTimedOut(std::chrono::milliseconds(0)),
			"waiting attempt and invalid timeout do not authorize recovery");
		std::this_thread::sleep_for(std::chrono::milliseconds(10));
		Check(Worker.StartupState(std::chrono::milliseconds(1)) == EAcquisitionStartup::Failed,
			"unpublished acquisition fails after configured deadline");
		Check(Worker.IsStartupTimedOut(std::chrono::milliseconds(1)),
			"expired live attempt is distinguished from a source failure");
		{ std::lock_guard<std::mutex> Lock(Source->Mutex); Source->Release = true; Source->Changed.notify_all(); }
		Check(Worker.WaitForFirstPublication(std::chrono::seconds(2)), "deferred acquisition eventually publishes");
		Check(Worker.StartupState(std::chrono::seconds(2)) == EAcquisitionStartup::Ready,
			"fresh publication resumes within deadline");
		Check(Worker.StartupState(std::chrono::milliseconds(1)) == EAcquisitionStartup::Failed,
			"late publication cannot retroactively satisfy an expired deadline");
		Check(Worker.IsStartupTimedOut(std::chrono::milliseconds(1)) && !Worker.IsStartupTimedOut(std::chrono::seconds(2)),
			"late real baseline still belongs to the expired attempt only");
		Check(Worker.Stop() && Worker.StartupState(std::chrono::seconds(2)) == EAcquisitionStartup::Failed,
			"closed acquisition cannot resume gameplay");
		Check(!Worker.IsStartupTimedOut(std::chrono::milliseconds(1)),
			"closed acquisition never authorizes timeout recovery");
	}
	{
		struct FCountedSource final : IInputAcquisition
		{
			EAcquisitionPumpResult Pump() override { ++Calls; return EAcquisitionPumpResult::Installed; }
			bool Close() override { return true; }
			std::atomic<unsigned> Calls{0};
		};
		struct FScriptedWait final : IAcquisitionCadenceWait
		{
			FScriptedWait(std::atomic<unsigned>& InWaits, unsigned InFailAt) : Waits(InWaits), FailAt(InFailAt) {}
			bool WaitUntil(std::chrono::steady_clock::time_point) override
			{
				if (++Waits == FailAt) return false;
				if (Waits < 3) return true;
				std::unique_lock<std::mutex> Lock(Mutex);
				Changed.wait(Lock, [&] { return Woken; });
				return true;
			}
			void Wake() override
			{ std::lock_guard<std::mutex> Lock(Mutex); Woken = true; Changed.notify_all(); }
			std::atomic<unsigned>& Waits; const unsigned FailAt;
			std::mutex Mutex; std::condition_variable Changed; bool Woken = false;
		};
		const auto WaitFor = [](const std::atomic<unsigned>& Value, unsigned Least)
		{
			const auto Deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
			while (Value < Least && std::chrono::steady_clock::now() < Deadline)
				std::this_thread::sleep_for(std::chrono::milliseconds(1));
			return Value >= Least;
		};
		{
			auto Source = std::make_shared<FCountedSource>(); std::atomic<unsigned> Waits{0};
			FInputAcquisitionWorker Worker(Source);
			Check(Worker.Start(std::chrono::seconds(1), std::make_unique<FScriptedWait>(Waits, 0)), "platform wait owner starts");
			Check(WaitFor(Waits, 3) && Source->Calls == 3, "one reading per platform wait");
			Check(Worker.Stop() && Worker.HasFinished() && Source->Calls == 3, "host Stop ends a platform wait without another reading");
		}
		{
			auto Source = std::make_shared<FCountedSource>(); std::atomic<unsigned> Waits{0};
			FInputAcquisitionWorker Worker(Source);
			Check(Worker.Start(std::chrono::microseconds(1000), std::make_unique<FScriptedWait>(Waits, 1)), "failing platform wait owner starts");
			Check(WaitFor(Source->Calls, 5) && Waits == 1, "a failed platform wait returns to the usual wait");
			Check(Worker.Stop() && Worker.HasFinished(), "host Stop still ends the usual wait");
		}
#if defined(_WIN32)
		{
			auto Wait = Speed::Input::Windows::FPreciseCadenceWait::Create();
			Check(bool(Wait), "high-resolution timer exists");
			auto Source = std::make_shared<FCountedSource>(); FInputAcquisitionWorker Worker(Source);
			const auto Began = std::chrono::steady_clock::now();
			Check(Worker.Start(std::chrono::microseconds(1000), std::move(Wait)), "precise wait owner starts");
			std::this_thread::sleep_for(std::chrono::milliseconds(500));
			const unsigned Calls = Source->Calls;
			const double Milliseconds = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - Began).count();
			std::cout << "precise 1 ms cadence: " << Calls * 1000. / Milliseconds << " readings per second\n";
			// The lower limit leaves room for a loaded test machine.
			Check(Calls <= Milliseconds + 2 && Calls > 100, "precise cadence never reads faster than configured");
			Check(Worker.Stop() && Worker.HasFinished(), "host Stop ends a precise wait");
		}
#endif
	}
	{
		struct FUnavailableSource final : IInputAcquisition
		{
			explicit FUnavailableSource(EAcquisitionPumpResult InResult, bool InStartReady = false)
				: Outcome(InResult), StartReady(InStartReady) {}
			EAcquisitionPumpResult Pump() override
			{ const auto Call = ++Calls; return StartReady && Call == 1 ? EAcquisitionPumpResult::Installed : Outcome; }
			bool Close() override { Closed = true; return true; }
			EAcquisitionPumpResult Outcome; bool StartReady = false;
			std::atomic<unsigned> Calls{0}; std::atomic<bool> Closed{false};
		};
		for (auto Outcome : {EAcquisitionPumpResult::RetryableUnavailable, EAcquisitionPumpResult::Rejected})
		{
			auto Source = std::make_shared<FUnavailableSource>(Outcome); FInputAcquisitionWorker Worker(Source);
			Check(Worker.Start(std::chrono::microseconds(1000)), "backend outcome owner starts");
			Check(!Worker.WaitForFirstPublication(std::chrono::seconds(2)), "backend failure does not satisfy startup");
			Check(Outcome == EAcquisitionPumpResult::RetryableUnavailable
				? !Worker.HasFinished() && !Source->Closed : Worker.HasFinished() && Source->Closed,
				"unavailable source remains owned until host Stop; rejected source terminates");
			Check(Worker.StartupState(std::chrono::seconds(2)) == EAcquisitionStartup::Failed
				&& !Worker.IsStartupTimedOut(std::chrono::milliseconds(1)), "backend failure remains distinct from timeout");
			Check(Worker.IsRetryableUnavailable() == (Outcome == EAcquisitionPumpResult::RetryableUnavailable),
				"only explicit backend unavailability authorizes host recovery");
			Check(Source->Calls == 1, "unavailable source is not polled again by the old worker");
			Check(Worker.Stop() && Worker.HasFinished() && Source->Closed && !Worker.IsRetryableUnavailable(),
				"host Stop joins and closes the unavailable acquisition before replacement");
		}
		auto Source = std::make_shared<FUnavailableSource>(EAcquisitionPumpResult::RetryableUnavailable, true);
		FInputAcquisitionWorker Worker(Source);
		Check(Worker.Start(std::chrono::microseconds(1000)), "previously ready backend owner starts");
		const auto Deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
		while (!Worker.IsRetryableUnavailable() && std::chrono::steady_clock::now() < Deadline)
			std::this_thread::sleep_for(std::chrono::milliseconds(1));
		Check(Worker.IsRetryableUnavailable() && Source->Calls == 2 && !Source->Closed,
			"backend stops polling after a previously successful publication");
		Check(Worker.StartupState(std::chrono::seconds(2)) == EAcquisitionStartup::Failed
			&& !Worker.WaitForFirstPublication(std::chrono::milliseconds(0)),
			"explicit unavailability overrides a previously ready startup gate");
		Check(Worker.Stop() && Source->Closed, "previously ready unavailable owner closes on host Stop");
	}
	{
		struct FBlockingSource final : IInputAcquisition
		{
			std::mutex Mutex; std::condition_variable Changed;
			unsigned Calls = 0; bool Release = false; std::atomic<bool> Closed{false};
			FInputAcquisitionWorker* Worker = nullptr; bool SelfStop = true;
			EAcquisitionPumpResult Pump() override
			{
				std::unique_lock<std::mutex> Lock(Mutex); ++Calls; Changed.notify_all();
				if (Calls == 2) { Changed.wait(Lock, [&] { return Release; }); SelfStop = Worker->Stop(); }
				return EAcquisitionPumpResult::Installed;
			}
			bool Close() override { Closed = true; return true; }
		};
		auto Source = std::make_shared<FBlockingSource>(); FInputAcquisitionWorker Worker(Source);
		Source->Worker = &Worker;
		Check(!Worker.Start(std::chrono::microseconds(0)) && Worker.Start(std::chrono::microseconds(1000)), "explicit valid acquisition cadence");
		Check(Worker.WaitForFirstPublication(std::chrono::milliseconds(2000)), "acquisition startup published independently");
		{
			std::unique_lock<std::mutex> Lock(Source->Mutex);
			Check(Source->Changed.wait_for(Lock, std::chrono::seconds(2), [&] { return Source->Calls >= 2; }), "acquisition advances without UE or physics ticks");
		}
		std::atomic<bool> Stopped{false}; bool StopResult = false;
		std::thread Stopper([&] { StopResult = Worker.Stop(); Stopped = true; });
		const auto StopDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
		while (!Worker.IsStopRequested() && std::chrono::steady_clock::now() < StopDeadline) std::this_thread::yield();
		Check(Worker.IsStopRequested(), "external stop owns join fence");
		Check(!Source->Closed && !Stopped, "inflight acquisition not destroyed early");
		{ std::lock_guard<std::mutex> Lock(Source->Mutex); Source->Release = true; Source->Changed.notify_all(); }
		Stopper.join();
		Check(StopResult && Source->Closed && Stopped && !Source->SelfStop && Worker.Stop(), "self-stop refuses before external join mutex and external stop closes idempotently");
	}
	{
		struct FThrowingSource final : IInputAcquisition
		{
			std::shared_ptr<FRawAcquisitionJournal> Hub = std::make_shared<FRawAcquisitionJournal>(14);
			unsigned Calls = 0; std::mutex Mutex; std::condition_variable Changed; bool Closed = false;
			EAcquisitionPumpResult Pump() override
			{
				if (++Calls > 1) throw 1;
				return Hub->Publish(Hub->BeginAcquisition(), Batch({Reading(1, true, true)}))
					? EAcquisitionPumpResult::Installed : EAcquisitionPumpResult::Rejected;
			}
			bool Close() override
			{
				Hub->Close(); std::lock_guard<std::mutex> Lock(Mutex); Closed = true; Changed.notify_all(); return true;
			}
		};
		auto Source = std::make_shared<FThrowingSource>(); FInputAcquisitionWorker Worker(Source);
		Check(Worker.Start(std::chrono::microseconds(1000)), "failing owner starts");
		{
			std::unique_lock<std::mutex> Lock(Source->Mutex);
			Check(Source->Changed.wait_for(Lock, std::chrono::seconds(2), [&] { return Source->Closed; }), "terminal pump exception closes source before host stop");
		}
		Check(!Source->Hub->Poll(0) && Source->Hub->ReadControlsSince({14, 0}).Status == EAcquisitionRead::Closed,
			"held value cannot survive terminal acquisition failure");
		// The source closes just before the worker reports its end.
		for (const auto End = std::chrono::steady_clock::now() + std::chrono::seconds(2);
			!Worker.HasFinished() && std::chrono::steady_clock::now() < End; ) std::this_thread::yield();
		Check(Worker.StartupState(std::chrono::seconds(2)) == EAcquisitionStartup::Failed,
			"terminated worker cannot satisfy a previously successful startup");
		Check(!Worker.IsStartupTimedOut(std::chrono::milliseconds(1)),
			"source rejection cannot be retried as an expired startup attempt");
		Check(Worker.Stop(), "failed owner teardown joined");
	}
	{
		auto Hub = std::make_shared<FRawAcquisitionJournal>(90);
		auto C = Contract(); Check(bool(C), "initial resume contract");
		auto Device = FDeviceInputProducer::Create(Hub, C, {1},
			{Speed::Input::EProducerKind::Device, 7}, 0, std::uint32_t{1} << 3);
		Check(Device && Device->SetLifecyclePaused(true) == ELifecycleResult::Applied,
			"initial registration pause has no prior gameplay");
		Check(Hub->RequestFreshResume()
			&& Hub->Publish(Hub->BeginAcquisition(), Batch({Reading(1, true, true)}))
			&& Device->SetLifecyclePaused(false) == ELifecycleResult::Applied,
			"initial registration resumes from fresh held reading");
		auto Initial = Device->Produce(0);
		Check(Initial && Initial->GetData().Reset && Initial->GetData().Values[3] == 1
			&& Initial->GetData().Transitions.empty(),
			"initial held BackCam remains immediately available without a preceding menu");
		Hub->Close();
	}
	{
		auto Hub = std::make_shared<FRawAcquisitionJournal>(91);
		auto C = Contract(); Check(bool(C), "resume rearm contract");
		Check(!FDeviceInputProducer::Create(Hub, C, {1}, {Speed::Input::EProducerKind::Device, 7}, 0, std::uint32_t{1} << 2),
			"resume rearm refuses an axis action");
		auto Device = FDeviceInputProducer::Create(Hub, C, {1}, {Speed::Input::EProducerKind::Device, 7},
			0, std::uint32_t{1} << 3);
		Check(bool(Device), "resume rearm device created");
		Check(Hub->Publish(Hub->BeginAcquisition(), Batch({Reading(1, false, true)}))
			&& bool(Device->Produce(0)), "neutral initial baseline");
		Check(Device->SetLifecyclePaused(true) == ELifecycleResult::Applied, "menu pause acknowledged");
		Check(Hub->Publish(Hub->BeginAcquisition(), Batch({Reading(2, true)})), "menu key held during pause");
		Check(Hub->RequestFreshResume()
			&& Hub->Publish(Hub->BeginAcquisition(), Batch({Reading(3, true, true)}))
			&& Device->SetLifecyclePaused(false) == ELifecycleResult::Applied, "fresh resume acknowledged");
		auto Held = Device->Produce(1);
		Check(Held && Held->GetData().Reset && Held->GetData().Values[3] == 0
			&& !(Held->GetData().ActiveMask & (std::uint32_t{1} << 3))
			&& Held->GetData().Transitions.empty(), "held menu button cannot become gameplay BackCam");
		Check(Hub->Publish(Hub->BeginAcquisition(), Batch({Reading(4, true)})), "continued held reading");
		auto StillHeld = Device->Produce(2);
		Check(StillHeld && StillHeld->GetData().Values[3] == 0
			&& StillHeld->GetData().Transitions.empty(), "held menu button stays suppressed without a timer");
		Check(Hub->Publish(Hub->BeginAcquisition(), Batch({Reading(5, false), Reading(6, true)})),
			"release and fresh press retained within one physical poll");
		auto Repressed = Device->Produce(3);
		Check(Repressed && Repressed->GetData().Values[3] == 1
			&& Repressed->GetData().Transitions.size() == 1
			&& Repressed->GetData().Transitions[0].Action == 3
			&& Repressed->GetData().Transitions[0].State == ETransition::Started,
			"post-menu release rearms and same-poll press starts exactly once");
		Check(Hub->Publish(Hub->BeginAcquisition(), Batch({Reading(7, false)})), "fresh press released");
		auto Released = Device->Produce(4);
		Check(Released && Released->GetData().Values[3] == 0
			&& Released->GetData().Transitions.size() == 1
			&& Released->GetData().Transitions[0].State == ETransition::Completed,
			"normal gameplay release follows rearmed press");
		Hub->Close();
	}
	{
		auto Hub = std::make_shared<FRawAcquisitionJournal>(92);
		auto D = Contract()->GetDescription();
		FActionDefinition Other; Other.Id = 4; Other.Owner = "Fixture"; Other.Name = "OtherButton";
		Other.Wiring = EActionWiring::Wired; D.Actions.push_back(Other);
		D.Mapping.push_back({{ERawControlKind::KeyboardUsage, 5}, 4, 1});
		auto C = FInputActionContract::Create(D);
		Check(bool(C), "second gameplay button contract");
		const auto Both = [](std::uint64_t Sequence, bool Back, bool OtherHeld, bool Fresh)
		{
			auto R = Reading(Sequence, Back, Fresh); R.State.Count = 2;
			R.State.Values[1] = {{ERawControlKind::KeyboardUsage, 5}, OtherHeld ? 1.0f : 0.0f};
			return R;
		};
		auto Device = FDeviceInputProducer::Create(Hub, C, {1},
			{Speed::Input::EProducerKind::Device, 7}, 0, std::uint32_t{1} << 3);
		Check(Device && Hub->Publish(Hub->BeginAcquisition(), Batch({Both(1, false, false, true)}))
			&& bool(Device->Produce(0)), "two-button initial baseline");
		Check(Device->SetLifecyclePaused(true) == ELifecycleResult::Applied
			&& Hub->RequestFreshResume()
			&& Hub->Publish(Hub->BeginAcquisition(), Batch({Both(2, true, true, true)}))
			&& Device->SetLifecyclePaused(false) == ELifecycleResult::Applied, "two-button pause resume");
		auto Resumed = Device->Produce(1);
		Check(Resumed && Resumed->GetData().Values[3] == 0
			&& Resumed->GetData().Values[4] == 1
			&& (Resumed->GetData().ActiveMask & (std::uint32_t{1} << 4))
			&& !(Resumed->GetData().ActiveMask & (std::uint32_t{1} << 3)),
			"only menu-consumed BackCam is masked; other held gameplay button resumes");
		Hub->Close();
	}
	{
		auto Hub = std::make_shared<FRawAcquisitionJournal>(1);
		Check(Hub->Publish(Hub->BeginAcquisition(), Batch({Reading(1, false, true), Reading(2, true), Reading(3, false)})), "atomic baseline press release batch");
		auto C = Contract(); Check(bool(C), "action contract");
		auto Device = FDeviceInputProducer::Create(Hub, C, {1}, {Speed::Input::EProducerKind::Device, 7});
		std::shared_ptr<IInputProducer> Producer = std::move(Device);
		FInputStream Stream(Producer, C, {1}, {Speed::Input::EProducerKind::Device, 7});
		Check(Stream.Activate(), "shared physical stream activated");
		auto First = Stream.Consume(0);
		Check(First.Reservation && First.Frame->GetData().Reset && First.Frame->GetData().Transitions.empty(), "baseline contains no synthetic edge");
		Check(Stream.SetLifecyclePaused(true) == ELifecycleResult::Rejected, "pending reservation prevents lifecycle mutation");
		Check(Stream.ConfirmPhysicalCommit(*First.Reservation, true) && Stream.PreparePublication(*First.Reservation), "prepare accepted frame");
		Check(Stream.SetLifecyclePaused(true) == ELifecycleResult::Rejected, "prepared publication still prevents pause");
		Check(Stream.FinalizePublication(*First.Reservation), "finalize reserved frame");
		auto Next = Stream.Consume(1);
		Check(Next.Reservation && Next.Frame->GetData().Transitions.size() == 2
			&& Next.Frame->GetData().Transitions[0].State == ETransition::Started
			&& Next.Frame->GetData().Transitions[1].State == ETransition::Completed
			&& Next.Frame->GetData().Values[3] == 0, "real short press survives neutral final value and baseline split");
		Check(Stream.ConfirmPhysicalCommit(*Next.Reservation, true) && Stream.PublishCompleted(*Next.Reservation), "publish full short press once");
		Check(Stream.Consume(1).Status == EConsumeStatus::PublishedReplay && !Hub->Poll(1), "replay has no second raw consumption");
		auto Controls = Hub->ReadControlsSince({1, 0});
		Check(Controls.Status == EAcquisitionRead::Batch && Controls.Readings.size() == 3, "control history independent of physics reads");
		Check(Stream.SetLifecyclePaused(true) == ELifecycleResult::Applied, "pause after owner commit");
		Check(Hub->Publish(Hub->BeginAcquisition(), Batch({Reading(4, true), Reading(5, false)})), "acquisition continues during pause");
		Check(Stream.Consume(2).Status == EConsumeStatus::Paused, "physical frame unchanged while paused");
		Controls = Hub->ReadControlsSince(Controls.Next);
		Check(Controls.Readings.size() == 2 && Controls.Readings[0].State.Values[0].Value == 1, "paused short control press retained");
		const auto OldTicket = Hub->BeginAcquisition();
		Check(Hub->RequestFreshResume() && !Hub->IsResumeReady(), "resume asks independent acquisition fence");
		Check(Hub->Publish(OldTicket, Batch({Reading(6, true, true)})) && !Hub->IsResumeReady(), "inflight old acquisition may update control but cannot acknowledge resume");
		Check(Hub->Publish(Hub->BeginAcquisition(), Batch({Reading(7, true, true)})) && Hub->IsResumeReady(), "new current reading acknowledges resume");
		Check(Hub->Publish(Hub->BeginAcquisition(), Batch({Reading(8, false), Reading(9, true)})), "post acknowledged resume edges before worker wake");
		Check(Stream.SetLifecyclePaused(false) == ELifecycleResult::Applied, "resume only after fresh acquisition");
		auto Resumed = Stream.Consume(2);
		Check(Resumed.Reservation && Resumed.Frame->GetData().Reset && Resumed.Frame->GetData().Values[3] == 1
			&& Resumed.Frame->GetData().Transitions.empty(), "fresh held resume at unchanged frame without paused edges");
		Check(Stream.ConfirmPhysicalCommit(*Resumed.Reservation, true) && Stream.PublishCompleted(*Resumed.Reservation), "resume baseline publication");
		auto PostResume = Stream.Consume(3);
		Check(PostResume.Reservation && PostResume.Frame->GetData().Transitions.size() == 2, "delayed worker wake cannot discard post resume requests");
		Check(Stream.Abort(*PostResume.Reservation, EAbortReason::Cancelled) && Stream.CancelSourceAtBoundary() == ELifecycleResult::Applied, "abort drains before cancellation");
		Check(Hub->Publish(Hub->BeginAcquisition(), Batch({Reading(10, false)})) && !Hub->Poll(4), "physical cancellation leaves independent controls alive");
		Check(Hub->ReadControlsSince(Controls.Next).Readings.size() == 5, "controls do not replay physical edges");
		Hub->Close(); Check(Hub->ReadControlsSince({1, 0}).Status == EAcquisitionRead::Closed, "acquisition lifetime closure explicit");
	}
	// A game that stops reads its pause button later, and loses no press. Two sticks move
	// at every reading, one reading per millisecond, and a step reads every eight of them.
	for (unsigned Stall : {300u, 900u})
	{
		auto D = Contract()->GetDescription();
		D.Mapping = {{{ERawControlKind::PadButton, std::uint16_t(EPadButton::South)}, 3, 1}};
		auto Hub = std::make_shared<FRawAcquisitionJournal>(15);
		auto Reader = FControlActionReader::Create(FInputActionContract::Create(D), Hub,
			{Speed::Input::EProducerKind::Device, 7}, 15, {{3, EControlCommand::Pause}});
		Check(bool(Reader), "stalled game reader");
		const auto Pad = [](std::uint64_t Sequence, bool Held)
		{
			FAcquiredRawState R; R.DeviceId = 1; R.Kind = ERawDeviceKind::Gamepad; R.Generation = {1};
			R.Sequence = Sequence; R.TimestampMicroseconds = Sequence * 1000; R.FreshBaseline = Sequence == 1;
			for (std::uint16_t I = 0; I < std::uint16_t(EPadButton::Count); ++I)
				R.State.Values[R.State.Count++] = {{ERawControlKind::PadButton, I}, Held && I == std::uint16_t(EPadButton::South) ? 1.0f : 0.0f};
			for (std::uint16_t I = 0; I < std::uint16_t(EPadAxis::Count); ++I)
				R.State.Values[R.State.Count++] = {{ERawControlKind::PadAxis, I}, I < 4 ? float(Sequence % 100) / 100.0f : 0.0f};
			return R;
		};
		bool Published = Hub->Publish(Hub->BeginAcquisition(), Batch({Pad(1, false)})) && Reader->Read().Requests.empty();
		Speed::Input::FFrameNumber Step = 0;
		for (std::uint64_t I = 2; I <= Stall; ++I)
		{
			Published &= Hub->Publish(Hub->BeginAcquisition(), Batch({Pad(I, I >= 10 && I < 60)}));
			if (I % 8 == 0) Published &= Hub->Poll(Step++).has_value();
		}
		const auto Late = Reader->Read();
		Check(Published && Late.Status == EControlRead::Batch && Late.Requests.size() == 2
			&& Late.Requests[0].State == EStateAction::Started && Late.Requests[1].State == EStateAction::Completed,
			"a pause press survives a stalled game while the sticks move");
	}
	// The same sticks while the steps stop for 200 ms: every reading waits for the next step.
	{
		FRawAcquisitionJournal Hub(16);
		bool Published = true;
		for (std::uint64_t I = 1; I <= 201; ++I)
		{
			FAcquiredRawState R; R.DeviceId = 1; R.Kind = ERawDeviceKind::Gamepad; R.Generation = {1};
			R.Sequence = R.TimestampMicroseconds = I; R.FreshBaseline = I == 1;
			for (std::uint16_t A = 0; A < 4; ++A)
				R.State.Values[R.State.Count++] = {{ERawControlKind::PadAxis, A}, float(I % 100) / 100.0f};
			Published &= Hub.Publish(Hub.BeginAcquisition(), Batch({R}));
			if (I == 1) Published &= Hub.Poll(0).has_value();
		}
		const auto Raw = Hub.Poll(1);
		Check(Published && Raw && Raw->IsValid() && Raw->Changes.size() == 800, "moving sticks survive stalled steps");
	}
	constexpr unsigned Full = unsigned(FRawAcquisitionJournal::Capacity);
	static_assert(FRawAcquisitionJournal::Capacity == FRawInputSample::MaxChanges);
	for (unsigned Count : {Full - 1, Full, Full + 1})
	{
		FRawAcquisitionJournal Hub(2);
		Check(Hub.Publish(Hub.BeginAcquisition(), Batch({Reading(1, false, true)})) && bool(Hub.Poll(0)), "capacity baseline");
		bool Accepted = true;
		for (unsigned I = 0; I < Count; ++I)
			if (!Hub.Publish(Hub.BeginAcquisition(), Batch({Reading(I + 2, I % 2 == 0)}))) { Accepted = false; break; }
		Check(Accepted == (Count <= Full), "raw pending changes bound");
		if (Accepted)
		{
			const auto Raw = Hub.Poll(1); Check(Raw && Raw->Changes.size() == Count && Raw->IsValid(), "all pending changes delivered in order");
		}
		else
		{
			Hub.Invalidate();
			Check(!Hub.Poll(1), "overflow caller invalidates entire delivery before physical read");
			Check(Hub.ReadControlsSince({2, Full + 1}).Status == EAcquisitionRead::Gap, "failure is explicit even at latest control cursor");
			Check(Hub.Publish(Hub.BeginAcquisition(), Batch({Reading(Full + 2, true, true)})), "fresh overflow recovery");
			const auto Raw = Hub.Poll(1); Check(Raw && Raw->Status == ERawSampleStatus::Resync && Raw->Changes.empty(), "no overflow replay");
		}
		Check(Hub.ReadControlsSince({2, 0}).Status == (Count == Full - 1 ? EAcquisitionRead::Batch : EAcquisitionRead::Gap), "control ring exact capacity versus overflow");
	}
	{
		FRawAcquisitionJournal Hub(3);
		Check(Hub.Publish(Hub.BeginAcquisition(), Batch({Reading(1, false, true)})), "rollback fixture baseline");
		auto Bad = Batch({Reading(2, true), Reading(3, false)}); Bad.Readings[1].State.Values[0].Value = 0.5f;
		Check(!Hub.Publish(Hub.BeginAcquisition(), Bad), "invalid later reading rejects whole batch");
		Check(Hub.ReadControlsSince({3, 1}).Status == EAcquisitionRead::NoChange, "no control prefix on rejected batch");
		Check(Hub.Poll(0)->FinalState[0].Value == 0 && Hub.Poll(1)->Changes.empty(), "no physical prefix on rejected batch");
		Check(!Hub.Publish({4, 1}, Batch({Reading(2, true, true)})), "replacement session refuses stale acquisition ticket");
	}
	{
		FRawAcquisitionJournal Hub(4);
		Check(Hub.Publish(Hub.BeginAcquisition(), Batch({Reading(1, false, true)})) && bool(Hub.Poll(0))
			&& Hub.Publish(Hub.BeginAcquisition(), Batch({Reading(2, true), Reading(3, false)})), "changes waiting for a step");
		auto Bad = Batch({Reading(4, true, true), Reading(5, false)}); Bad.Readings[1].State.Values[0].Value = 0.5f;
		Check(!Hub.Publish(Hub.BeginAcquisition(), Bad), "a batch refused after its own baseline");
		const auto Kept = Hub.Poll(1);
		Check(Kept && Kept->Status == ERawSampleStatus::Valid && Kept->Changes.size() == 2, "a refused baseline leaves the waiting changes");
		Check(Hub.Publish(Hub.BeginAcquisition(), Batch({Reading(4, true), Reading(5, false, true), Reading(6, true)})), "baseline inside a batch");
		const auto Base = Hub.Poll(2), After = Hub.Poll(3);
		Check(Base && Base->Status == ERawSampleStatus::Resync && After && After->Changes.size() == 1, "a baseline drops only what came before it");
	}
	std::cout << "PASS RawAcquisitionProbe checks=" << Checks << " hardware=none gameplay=none\n";
}
