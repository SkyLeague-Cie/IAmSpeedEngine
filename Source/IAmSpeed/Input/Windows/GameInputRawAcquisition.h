#pragma once

#include "GameInputSelectedSource.h"
#include "GameInputCanonicalControls.h"
#include "../RawAcquisitionJournal.h"
#include "../InputAcquisitionWorker.h"
#if defined(IAMSPEED_SWITCHCAM_GAMEINPUT_TRACE) && IAMSPEED_SWITCHCAM_GAMEINPUT_TRACE
#include "../SwitchCamGameInputTrace.h"
#endif
#include <thread>

namespace Speed::Input::Windows
{
using ERawPumpResult = V2::EAcquisitionPumpResult;

// Platform acquisition owner, separate from the physical producer. The host
// schedules Pump on its acquisition lane even while physics is paused. Pump
// binds to the first caller thread; controller/physical consumers read Journal.
// Close serializes with any in-flight Pump and prevents further OS calls.
// This class does not itself create a thread or execute game/control callbacks.
class FGameInputRawAcquisition final : public V2::IInputAcquisition
{
public:
	enum class ENeutralizeCause : std::uint8_t { FreshResumeReadRejected, PollRawRejected };
	enum class ESinkReject : std::uint8_t
	{
		None, NoTicket, Disconnected, SequenceOverflow, GenerationOverflow,
		DeviceIndexUnavailable, Canonicalization, JournalPublish
	};
	struct FNeutralizeDiagnostic
	{
		ENeutralizeCause Cause;
		EPollStatus PollStatus;
		FGameInputSelectedSource::ERawPollReject RawPollReject;
		HRESULT RawError;
		ESinkReject SinkReject;
		std::uint64_t AcquisitionTick;
		V2::FAcquisitionInvalidation Barrier;
		std::optional<FGameInputSelectedSource::FRawReadGapDiagnostic> ReadGap;
		std::optional<FGameInputSelectedSource::FRawReadRejectDiagnostic> ReadReject;
	};
    FGameInputRawAcquisition(std::unique_ptr<FGameInputSelectedSource> InSource,
        std::shared_ptr<V2::FRawAcquisitionJournal> InJournal,bool InDesktop=false)
        :Source(std::move(InSource)),DesktopRequested(InDesktop),Journal(std::move(InJournal))
    {
        if(DesktopRequested&&Source&&Journal&&Source->EnableDesktopPolicy(Journal->BeginAcquisition().Session))
            Desktop=Source->CreateDesktopCompanion(Journal->BeginAcquisition().Session);
#if defined(IAMSPEED_SWITCHCAM_GAMEINPUT_TRACE) && IAMSPEED_SWITCHCAM_GAMEINPUT_TRACE
        if (Journal) Trace = V2::SwitchCamGameInputTrace::FindSession(Journal->BeginAcquisition().Session);
#endif
    }
	ERawPumpResult Pump() override
	{
		if (FPresentationInputScope::IsActive()) return ERawPumpResult::Rejected;
		std::lock_guard<std::mutex> Lock(Gate);
        if(Closed||!Source||!Journal)return ERawPumpResult::Closed;
        if(DesktopRequested&&!Desktop)return ERawPumpResult::Rejected;
		const auto Caller = std::this_thread::get_id();
		if (Owner && *Owner != Caller) return ERawPumpResult::Rejected;
		Owner = Caller;
		if (Tick == std::numeric_limits<std::uint64_t>::max()) return ERawPumpResult::Rejected;
		// Keep one acquisition admission transaction intact. In particular,
		// Invalidate and its fresh neutral baseline must not straddle a physical
		// Freeze/Produce/Close window.
		auto Admission = Journal->ReserveAcquisition();
		const auto Ticket = Journal->BeginAcquisition();
		if (Journal->NeedsFreshResume() && !Source->RequestFreshRawReading())
			return Neutralize(Ticket, ENeutralizeCause::FreshResumeReadRejected, ESinkReject::None);
        bool HadData=false,DesktopChosen=false,DesktopClaim=false,DesktopPress=false;
        FGameInputDesktopSource::FPreparation DesktopPrepared;
        if(Desktop)
        {
            DesktopPrepared=Desktop->Prepare(DesktopNeedsFresh||Journal->NeedsFreshResume(),Journal->KeyboardCaptured());
            auto Candidate=DesktopPrepared.Prepared?DesktopPrepared.Prepared->Inspect():LastDesktopPublication;
            if(DesktopPrepared.Status==FGameInputDesktopSource::EStatus::Unavailable
                ||DesktopPrepared.Status==FGameInputDesktopSource::EStatus::Rejected)Candidate.reset();
            if(!Source->SetDesktopCandidate(Candidate,DesktopPrepared.Prepared&&DesktopPrepared.Prepared->MouseActivity()))
                return Neutralize(Ticket,ENeutralizeCause::PollRawRejected,ESinkReject::Canonicalization);
        }
        ESinkReject SinkReject = ESinkReject::None;
		const bool Accepted = Source->PollRaw(++Tick, [&](const FGameInputSelectedSource::FSelectedRawBatch& Batch) noexcept
        {
            if(Batch.DesktopSelected)
            {DesktopChosen=true;DesktopClaim=Batch.SelectedByActivity;DesktopPress=Batch.SelectedByPress;return true;}
            if (!Batch.Ticket)
            {
				// Automatic selection can have no owner until activity or an
				// explicitly configured startup device supplies a real reading.
				// The first neutral baseline has no missing commands to invalidate.
				if (Neutral) return true;
				if (!LastTicket && !LastState)
				{
					// A pause/resume requested before the first poll still needs a
					// real current device reading; neutral cannot acknowledge it.
					if (Journal->NeedsFreshResume()) return true;
					if (!InstallNeutral(Ticket))
					{ SinkReject = ESinkReject::JournalPublish; return false; }
					HadData = true; return true;
				}
				SinkReject = ESinkReject::NoTicket; return false;
			}
			if (Batch.Status == EPollStatus::Disconnected) { SinkReject = ESinkReject::Disconnected; return false; }
			if (!Batch.Readings.Count) return true;
			if (Sequence > std::numeric_limits<std::uint64_t>::max() - Batch.Readings.Count)
			{ SinkReject = ESinkReject::SequenceOverflow; return false; }
			const bool Fresh = Batch.Readings.FreshBaseline || Neutral || !LastTicket
				|| !SameTicket(*LastTicket, *Batch.Ticket);
			if (Fresh && Generation == std::numeric_limits<std::uint64_t>::max())
			{ SinkReject = ESinkReject::GenerationOverflow; return false; }
			const auto NewGeneration = Generation + (Fresh ? 1 : 0);
			const auto Id = DeviceIndex(Batch.Ticket->Device.Id);
			if (!Id) { SinkReject = ESinkReject::DeviceIndexUnavailable; return false; }
			Prepared.Count = Batch.Readings.Count;
			for (std::size_t I = 0; I < Prepared.Count; ++I)
			{
				auto& R = Prepared.Readings[I]; R = {};
				R.DeviceId = Id; R.Generation = {NewGeneration}; R.Sequence = Sequence + I + 1;
				R.Kind = Batch.Ticket->Kind == EDeviceKind::Keyboard ? V2::ERawDeviceKind::Keyboard : V2::ERawDeviceKind::Gamepad;
				R.TimestampMicroseconds = Batch.Readings.States[I].TimestampMicroseconds;
                R.PadFamily=R.Kind==V2::ERawDeviceKind::Gamepad
                    ?V2::RawPadFamilyFromVendor(Batch.VendorId):V2::ERawPadFamily::Unknown;
				R.FreshBaseline = Fresh && I == 0;
                // One receipt per selected batch, after its actual ordered
                // readings. Do not duplicate activity when replaying history.
                R.SelectedByActivity = Batch.SelectedByActivity && I + 1 == Prepared.Count;
                R.SelectedByPress = Batch.SelectedByPress && I == 0;
				if (!Canonicalize(Batch.Readings.States[I], R.Kind, R.State))
				{ SinkReject = ESinkReject::Canonicalization; return false; }
			}
			if (!Journal->Publish(Ticket, Prepared))
			{ SinkReject = ESinkReject::JournalPublish; return false; }
#if defined(IAMSPEED_SWITCHCAM_GAMEINPUT_TRACE) && IAMSPEED_SWITCHCAM_GAMEINPUT_TRACE
            if (Trace && Prepared.Readings[0].Kind == V2::ERawDeviceKind::Gamepad)
                ObserveSwitchCamBatch(Batch.Readings);
#endif
			Sequence += Prepared.Count; Generation = NewGeneration; LastTicket = Batch.Ticket;
			LastState = Prepared.Readings[Prepared.Count - 1]; Neutral = false; HadData = true;
			return true;
		});
        if(!Accepted)return Neutralize(Ticket,ENeutralizeCause::PollRawRejected,SinkReject);
        const bool DesktopHandover=DesktopChosen&&(Neutral||!LastState
            ||LastState->Kind!=V2::ERawDeviceKind::Desktop||Journal->NeedsFreshResume());
        if(DesktopHandover&&(!DesktopPrepared.Prepared||!DesktopPrepared.Prepared->Inspect()->RequiresLifecycleEnvelope))
        {
            // The private collector may have warmed behind a pad. Its Poll
            // publication proves activity, but is not a fresh public baseline.
            // Fetch real current SDK states after selection; never relabel it.
            const auto Decision=DesktopPrepared.Prepared?DesktopPrepared.Prepared->Inspect():LastDesktopPublication;
            DesktopPrepared=Desktop->Prepare(true);
            if(!DesktopPrepared.Prepared||!DesktopPrepared.Prepared->Inspect()->RequiresLifecycleEnvelope)
            {
                DesktopNeedsFresh=true;Source->SetDesktopCandidate({},false);
                return Neutralize(Ticket,ENeutralizeCause::FreshResumeReadRejected,ESinkReject::Canonicalization);
            }
            const auto Fresh=DesktopPrepared.Prepared->Inspect();
            if(Decision&&!(Decision->Baseline.Members==Fresh->Baseline.Members))
            {
                // A hotplug changed the participant after the activity claim.
                // Consume the new inventory privately; its next policy decision
                // must select this exact lifetime before public installation.
                if(Desktop->Commit(*DesktopPrepared.Prepared,[]() noexcept{return true;}))
                {LastDesktopPublication=Fresh;DesktopNeedsFresh=false;Source->SetDesktopCandidate(Fresh,false);}
                else {DesktopNeedsFresh=true;Source->SetDesktopCandidate({},false);}
                return HadData?ERawPumpResult::Installed:ERawPumpResult::NoChange;
            }
            if(!Source->SetDesktopCandidate(Fresh,false))
                return Neutralize(Ticket,ENeutralizeCause::FreshResumeReadRejected,ESinkReject::Canonicalization);
        }
        // Collector.Commit owns the catalogue fence. Never call it inside
        // Source.PollRaw's CommitRaw callback, which owns that same mailbox.
        if(DesktopPrepared.Prepared)
        {
            const auto Publication=DesktopPrepared.Prepared->Inspect();
            if(DesktopChosen)
            {
                const bool Fresh=Neutral||!LastState||LastState->Kind!=V2::ERawDeviceKind::Desktop
                    ||Publication->RequiresLifecycleEnvelope||Journal->NeedsFreshResume();
                if(Sequence==UINT64_MAX||(Fresh&&Generation==UINT64_MAX))return ERawPumpResult::Rejected;
                auto State=V2::MakeDesktopAcquiredState(Publication,Sequence+1,{Generation+(Fresh?1:0)},Fresh);
                if(!State)return Neutralize(Ticket,ENeutralizeCause::PollRawRejected,ESinkReject::Canonicalization);
                State->SelectedByActivity=DesktopClaim;State->SelectedByPress=DesktopPress;
                V2::FRawAcquisitionBatch Batch;Batch.Count=1;Batch.Readings[0]=*State;
                if(!Desktop->Commit(*DesktopPrepared.Prepared,[&]() noexcept{return Journal->Publish(Ticket,Batch);}))
                    return Neutralize(Ticket,ENeutralizeCause::PollRawRejected,ESinkReject::JournalPublish);
                Sequence=State->Sequence;Generation=State->Generation.Value;LastState=*State;
                LastTicket.reset();Neutral=false;HadData=true;DesktopNeedsFresh=false;LastDesktopPublication=Publication;
            }
            else if(Desktop->Commit(*DesktopPrepared.Prepared,[]() noexcept{return true;}))
            {
                // Real desktop observations remain private while the pad owns
                // gameplay. Consuming a suppressed claim prevents later replay.
                LastDesktopPublication=Publication;DesktopNeedsFresh=false;
            }
            else {DesktopNeedsFresh=true;Source->SetDesktopCandidate({},false);}
        }
        else if(DesktopChosen&&(Neutral||!LastState||LastState->Kind!=V2::ERawDeviceKind::Desktop||Journal->NeedsFreshResume()))
            DesktopNeedsFresh=true; // Next Pump must obtain a genuinely fresh OS snapshot.
        return HadData?ERawPumpResult::Installed:ERawPumpResult::NoChange;
	}
	std::optional<FNeutralizeDiagnostic> TakeNeutralizeDiagnostic()
	{
		std::lock_guard<std::mutex> Lock(Gate);
		auto Result = LastNeutralizeDiagnostic;
		LastNeutralizeDiagnostic.reset();
		return Result;
	}
	std::optional<FGameInputSelectedSource::FSelectedRawDeviceDiagnostic> ReadSelectedRawDeviceDiagnostic()
	{
		std::lock_guard<std::mutex> Lock(Gate);
		if (!Source) return {};
		return Source->ReadSelectedRawDeviceDiagnostic();
	}
	// The raw journal uses stable, one-based indices. Expose their opaque IDs
	// only to the supervised diagnostic; this does not select or poll a device.
	std::optional<FDeviceId> ReadIndexedRawDeviceIdDiagnostic(std::uint64_t Index)
	{
		if (FPresentationInputScope::IsActive()) return {};
		std::lock_guard<std::mutex> Lock(Gate);
		if (!Index || Index > DeviceCount) return {};
		return Devices[static_cast<std::size_t>(Index - 1)];
	}
	struct FCommittedRawDiagnostic
	{
		std::uint64_t DeviceIndex = 0, Generation = 0, Sequence = 0;
	};
	std::optional<FCommittedRawDiagnostic> ReadLastCommittedRawDiagnostic()
	{
		if (FPresentationInputScope::IsActive()) return {};
		std::lock_guard<std::mutex> Lock(Gate);
		if (!LastState) return {};
		return FCommittedRawDiagnostic{LastState->DeviceId,
			LastState->Generation.Value, LastState->Sequence};
	}
    FGameInputFailureDiagnostics ReadFailureDiagnostics()
    {
        std::lock_guard<std::mutex> Lock(Gate);
        return Source ? Source->ReadFailureDiagnostics() : FGameInputFailureDiagnostics{};
    }
    std::optional<V2::FNativeInputAvailability> ReadNativeAvailabilityDiagnostic() override
    {
        std::lock_guard<std::mutex> Lock(Gate);
        return Source ? std::optional<V2::FNativeInputAvailability>(Source->ReadNativeAvailabilityDiagnostic()) : std::nullopt;
    }
	bool Close() override
	{
		std::lock_guard<std::mutex> Lock(Gate);
        Closed=true;Journal->Close();
        if(Desktop&&!Desktop->Close())return false;
        Desktop.reset();
        return !Source||Source->Shutdown();
	}
private:
	bool InstallNeutral(V2::FAcquisitionTicket Ticket) noexcept
	{
		if (Sequence == std::numeric_limits<std::uint64_t>::max()
			|| Generation == std::numeric_limits<std::uint64_t>::max()) return false;
		Prepared.Count = 1; auto& R = Prepared.Readings[0]; R = LastState.value_or(V2::FAcquiredRawState{});
		R.DeviceId = FDeviceDiscovery::Capacity + 1; // Reserved neutral source, never a real registry index.
        R.PadFamily=V2::ERawPadFamily::Unknown; // No real selected device owns this neutral source.
        R.HasSelectedDevice=false;
        R.SelectedByActivity=R.SelectedByPress=false;
		R.Generation = {Generation + 1}; R.Sequence = Sequence + 1; R.FreshBaseline = true;
		if (!R.State.Count)
		{
			R.Kind = V2::ERawDeviceKind::Gamepad;
			if (!Canonicalize({}, R.Kind, R.State)) return false;
		}
		for (std::size_t I = 0; I < R.State.Count; ++I) R.State.Values[I].Value = 0;
		if (!Journal->Publish(Ticket, Prepared)) return false;
		++Sequence; ++Generation; Neutral = true; LastTicket.reset();
		return true;
	}
	ERawPumpResult Neutralize(V2::FAcquisitionTicket Ticket, ENeutralizeCause Cause, ESinkReject SinkReject)
	{
		if (Neutral && !Journal->NeedsFreshResume()) return ERawPumpResult::Neutralized;
		LastNeutralizeDiagnostic = FNeutralizeDiagnostic{Cause, Source->GetLastPollStatus(),
			Cause == ENeutralizeCause::PollRawRejected ? Source->GetLastRawPollReject()
				: FGameInputSelectedSource::ERawPollReject::None,
			Source->GetLastError(),
			SinkReject, Tick,
			Journal->Invalidate(), Source->TakeRawReadGapDiagnostic(),
			Cause == ENeutralizeCause::PollRawRejected ? Source->TakeRawReadRejectDiagnostic()
				: std::optional<FGameInputSelectedSource::FRawReadRejectDiagnostic>{}};
        if(LastState&&LastState->Kind==V2::ERawDeviceKind::Desktop)
        {
            // Invalidate already fenced the old held state. A typed Desktop
            // cannot be cloned into a no-owner report with stale provenance.
            Neutral=true;LastTicket.reset();DesktopNeedsFresh=true;
            return ERawPumpResult::Neutralized;
        }
        return InstallNeutral(Ticket)?ERawPumpResult::Neutralized:ERawPumpResult::Rejected;
	}
#if defined(IAMSPEED_SWITCHCAM_GAMEINPUT_TRACE) && IAMSPEED_SWITCHCAM_GAMEINPUT_TRACE
    void ObserveSwitchCamBatch(const FRawDeviceReadBatch& Batch) noexcept
    {
        const auto PadButtonCount = std::size_t(V2::EPadButton::Count);
        for (std::size_t I = 0; I < Prepared.Count; ++I)
        {
            const auto& Reading = Prepared.Readings[I];
            const bool Fresh = Reading.FreshBaseline || Trace->LastDevice != Reading.DeviceId ||
                Trace->LastGeneration != Reading.Generation.Value;
            Trace->LastDevice = Reading.DeviceId;
            Trace->LastGeneration = Reading.Generation.Value;
            for (std::size_t J = 0; J < Trace->ControlCount; ++J)
            {
                const auto Control = Trace->Controls[J];
                const auto Index = Control.Kind == V2::ERawControlKind::PadButton ?
                    Control.Code : PadButtonCount + Control.Code;
                if (Index >= Reading.State.Count || !(Reading.State.Values[Index].Control == Control))
                {
                    Trace->Raw.RecordDrop();
                    continue;
                }
                std::uint32_t SdkCode = 0;
                const float Before = SampleSdkPadControl(Batch.States[I], Control, SdkCode);
                const float After = Reading.State.Values[Index].Value;
                auto& Last = Trace->Held[J];
                if (Fresh || Before != Last.Before || After != Last.After)
                    Trace->Raw.Push({Reading.DeviceId, Reading.Generation.Value, Reading.Sequence,
                        Reading.TimestampMicroseconds, Control, SdkCode, Before, After, Fresh});
                Last = {Before, After};
            }
        }
    }

    V2::SwitchCamGameInputTrace::FSession* Trace = nullptr;
#endif
	std::uint64_t DeviceIndex(const FDeviceId& Id) noexcept
	{
		for (std::size_t I = 0; I < DeviceCount; ++I) if (Devices[I] == Id) return I + 1;
		if (DeviceCount == Devices.size()) return 0;
		Devices[DeviceCount++] = Id; return DeviceCount;
	}
	static bool SameTicket(const FDeviceSelection& A, const FDeviceSelection& B) noexcept
	{ return A.Device.Id == B.Device.Id && A.Device.Revision == B.Device.Revision && A.Kind == B.Kind && A.Generation == B.Generation; }
	std::mutex Gate;
    std::unique_ptr<FGameInputSelectedSource> Source;
    std::unique_ptr<FGameInputDesktopSource> Desktop;
    std::shared_ptr<const V2::FDesktopPublication> LastDesktopPublication;
    bool DesktopRequested=false,DesktopNeedsFresh=true;
	std::shared_ptr<V2::FRawAcquisitionJournal> Journal;
	std::optional<std::thread::id> Owner;
	V2::FRawAcquisitionBatch Prepared;
	std::array<FDeviceId, FDeviceDiscovery::Capacity> Devices{};
	std::size_t DeviceCount = 0;
	std::optional<FDeviceSelection> LastTicket;
	std::optional<V2::FAcquiredRawState> LastState;
	std::optional<FNeutralizeDiagnostic> LastNeutralizeDiagnostic;
	std::uint64_t Tick = 0, Sequence = 0, Generation = 0;
	bool Closed = false, Neutral = false;
};
}
