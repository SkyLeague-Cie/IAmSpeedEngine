#pragma once

#include "InputProducerV2.h"
#include "DesktopPublicationValidation.h"
#include <mutex>
#include <atomic>
#include <memory>
#include <limits>
#include <thread>
#include <exception>

namespace Speed::Input::V2
{
// Values-only display metadata. It never participates in raw-state
// admission, device selection, physical mapping, frame values or hashes.
enum class ERawPadFamily : std::uint8_t { Unknown, PlayStation, Xbox };
constexpr ERawPadFamily RawPadFamilyFromVendor(std::uint16_t VendorId) noexcept
{
    return VendorId==0x054c?ERawPadFamily::PlayStation
        :(VendorId==0x045e?ERawPadFamily::Xbox:ERawPadFamily::Unknown);
}
// Acquisition order is independent of simulation and presentation clocks.
// DeviceId is a collision-free registry index owned by the platform session.
struct FAcquiredRawState
{
	std::uint64_t DeviceId = 0, Sequence = 0, TimestampMicroseconds = 0;
	FDeviceGeneration Generation;
	ERawDeviceKind Kind = ERawDeviceKind::Keyboard;
	bool FreshBaseline = false;
	FCanonicalRawState State;
    ERawPadFamily PadFamily=ERawPadFamily::Unknown; // Not copied into a physical FRawInputSample.
    bool HasSelectedDevice=true; // UI admission provenance only; never copied into FRawInputSample/ACK.
    // Exact acquisition observation receipt, consumed only by a composing
    // backend's arbiter. Never a physical edge or a fresh-resume acknowledgement.
    bool SelectedByActivity=false;
    // First reading of a batch whose device was chosen because a button was just
    // pressed. On a fresh baseline, tells that press from a button already held.
    // For control consumers only; never a physical edge.
    bool SelectedByPress=false;
    std::shared_ptr<const FDesktopPublication> DesktopPublication;
};

inline bool HasValidDesktopProvenance(const FAcquiredRawState& R)
{
    if(R.Kind!=ERawDeviceKind::Desktop||!R.DesktopPublication
        ||!ValidateDesktopPublication(*R.DesktopPublication))return false;
    const auto& P=*R.DesktopPublication;
    if(R.State.Count!=P.Sample.FinalState.size()||R.State.Count>R.State.Values.size())return false;
    for(std::size_t I=0;I<R.State.Count;++I)
        if(!(R.State.Values[I].Control==P.Sample.FinalState[I].Control)
            ||R.State.Values[I].Value!=P.Sample.FinalState[I].Value)return false;
    return R.HasSelectedDevice==!P.Baseline.Members.empty();
}
inline std::optional<FAcquiredRawState> MakeDesktopAcquiredState(
    std::shared_ptr<const FDesktopPublication> Publication,std::uint64_t Sequence,
    FDeviceGeneration Generation,bool FreshBaseline)
{
    if(!Publication||!ValidateDesktopPublication(*Publication)||!Sequence||!Generation.Value)return {};
    FAcquiredRawState R;R.Kind=ERawDeviceKind::Desktop;R.DesktopPublication=std::move(Publication);
    R.DeviceId=R.DesktopPublication->Baseline.ProducerId;R.Sequence=Sequence;R.Generation=Generation;
    R.FreshBaseline=FreshBaseline;R.HasSelectedDevice=!R.DesktopPublication->Baseline.Members.empty();
    R.State.Count=R.DesktopPublication->Sample.FinalState.size();
    std::copy(R.DesktopPublication->Sample.FinalState.begin(),R.DesktopPublication->Sample.FinalState.end(),R.State.Values.begin());
    return HasValidDesktopProvenance(R)?std::optional<FAcquiredRawState>(std::move(R)):std::nullopt;
}

struct FRawAcquisitionBatch
{
	std::array<FAcquiredRawState, 64> Readings{};
	std::size_t Count = 0;
};
struct FAcquisitionCursor { std::uint64_t Session = 0, Serial = 0; };
struct FAcquisitionTicket { std::uint64_t Session = 0, PhysicalFence = 0; };
enum class EAcquisitionRead { NoChange, Batch, Gap, Closed, InvalidCursor };
struct FAcquisitionHistory
{
	EAcquisitionRead Status = EAcquisitionRead::NoChange;
	FAcquisitionCursor Next;
	std::vector<FAcquiredRawState> Readings;
	std::uint64_t ControlBarrier = 0; // Diagnostic only; read under the journal gate.
};
struct FAcquisitionBaseline { FAcquisitionCursor Cursor; FAcquiredRawState State; };
struct FAcquisitionInvalidation
{
	std::uint64_t Session = 0, Serial = 0, BarrierBefore = 0, BarrierAfter = 0;
};

// One acquisition owner publishes; one physical owner polls; the control lane
// reads independently, including during physical pause. No OS/UObject calls.
// The host must quiesce physical reservations BEFORE lifecycle operations here.
// A separate acquisition lifetime fence joins the pump before Close/destruction.
// Read-only admission snapshot. Raw acquisition reports may already exist;
// only PHYSICAL consumption/lifecycle history makes an initial owner stale.
struct FRawInitialOwnerAdmission
{
    std::uint64_t Session = 0, DeliverySequence = 0, PhysicalFence = 0, Serial = 0, ControlBarrier = 0, PhysicalChanges = 0;
    FFrameNumber NextFrame = 0;
    bool Closed = false, PhysicalClosed = false, Paused = false, ResumeRequested = false, ResumeReady = false,
        Exhausted = false, HasFrozenCutoff = false, FrozenInvalid = false, RequiresFresh = false,
        HasAcquired = false, HasPhysicalBaseline = false, HasPhysicalLatest = false;
    bool CanAdmit(std::uint64_t Epoch, FFrameNumber First) const noexcept
    {
        // RequiresFresh=true is the legitimate pre-first-report initial state.
        // Invalidation is independently fenced by FrozenInvalid/ControlBarrier.
        const bool FirstReportPending = !HasAcquired && !HasPhysicalBaseline && !HasPhysicalLatest && PhysicalChanges == 0;
        return Session == Epoch && NextFrame == First && DeliverySequence == 0 && PhysicalFence == 1
            && !Closed && !PhysicalClosed && !Paused && !ResumeRequested && !ResumeReady && !Exhausted
            && !HasFrozenCutoff && !FrozenInvalid && ControlBarrier == 0 && (!RequiresFresh || FirstReportPending);
    }
};
class FRawAcquisitionJournal final : public IRawInputSource, public IInputProducerPollFence
{
public:
	IInputProducerPollFence* PollFence() noexcept override { return this; }
	// A display that stops for a second loses no press, even while a stick moves
	// at every reading and the device is read every millisecond.
	static constexpr std::size_t Capacity = 1024;
	// Shared by the native collector and its optional transport wrapper only.
    // No widget, UObject or game-thread callback crosses into acquisition.
    using FKeyboardFocus = std::shared_ptr<std::atomic<bool>>;
    const FKeyboardFocus& KeyboardFocus() const noexcept { return TextEntry; }
    void CaptureKeyboard(bool Capture) const noexcept { TextEntry->store(Capture,std::memory_order_release); }
    bool KeyboardCaptured() const noexcept { return TextEntry->load(std::memory_order_acquire); }
    explicit FRawAcquisitionJournal(std::uint64_t Session, FFrameNumber FirstFrame = 0,
        FKeyboardFocus Focus={})
        : TextEntry(Focus ? std::move(Focus) : std::make_shared<std::atomic<bool>>(false)), SessionId(Session), NextFrame(FirstFrame) { Closed = !Session; }
	~FRawAcquisitionJournal() override
	{
		// A live physical reservation cannot be released on a destructor's
		// foreign thread. Teardown must join the physical owner first.
		if (FrozenLease.owns_lock()) std::terminate();
	}

	FRawInitialOwnerAdmission ReadInitialOwnerAdmission() const
	{
		std::lock_guard<std::mutex> Lock(Gate);
		FRawInitialOwnerAdmission S;
		S.Session = SessionId; S.NextFrame = NextFrame; S.DeliverySequence = DeliverySequence;
		S.PhysicalFence = PhysicalFence; S.Serial = Serial; S.ControlBarrier = ControlBarrier;
		S.Closed = Closed; S.PhysicalClosed = PhysicalClosed; S.Paused = Paused;
		S.ResumeRequested = ResumeRequested; S.ResumeReady = ResumeReady; S.Exhausted = Exhausted;
		S.HasFrozenCutoff = bool(Frozen); S.FrozenInvalid = FrozenInvalid; S.RequiresFresh = RequiresFresh;
		S.HasAcquired = bool(LastAcquired); S.HasPhysicalBaseline = bool(Physical.Baseline);
		S.HasPhysicalLatest = bool(Physical.Latest); S.PhysicalChanges = Physical.Changes.size();
		return S; // Gate is released BEFORE Bind/Pause reacquires journal locks.
	}

	// Atomic bounded install, suitable as a selected-device admission sink.
	// All validation/capacity checks happen before either lane is changed.
	FAcquisitionTicket BeginAcquisition() const
	{ std::lock_guard<std::mutex> Lock(Gate); return {SessionId, PhysicalFence}; }
	// The acquisition owner holds this for one complete Pump, including a
	// possible Invalidate + neutral baseline. A physical cutoff cannot begin
	// halfway through that recovery transaction.
	std::unique_lock<std::recursive_mutex> ReserveAcquisition()
	{ return std::unique_lock<std::recursive_mutex>(PollWindowGate); }
	bool Publish(FAcquisitionTicket Ticket, const FRawAcquisitionBatch& Batch) noexcept
	{
		try
		{
			std::lock_guard<std::recursive_mutex> Window(PollWindowGate);
			std::lock_guard<std::mutex> Lock(Gate);
			if (Closed || Ticket.Session != SessionId || !Batch.Count || Batch.Count > Batch.Readings.size()
				|| (RequiresFresh && !Batch.Readings[0].FreshBaseline)) { FrozenInvalid = true; return false; }
			// Only this batch is prepared aside: the changes already waiting are never copied.
			auto Baseline = Physical.Baseline, Latest = Physical.Latest;
			bool Replaced = false;
			std::vector<FRawChange> Changes;
			std::vector<std::shared_ptr<const FDesktopPublication>> Publications;
			auto Previous = LastAcquired;
			bool Ready = ResumeReady;
			for (std::size_t I = 0; I < Batch.Count; ++I)
			{
				const auto& R = Batch.Readings[I];
				// Desktop needs its atomic provenance + lifecycle envelope; the old
				// readings-only journal must not silently strip those fields.
				if ((R.Kind==ERawDeviceKind::Desktop?!HasValidDesktopProvenance(R):bool(R.DesktopPublication))
                    || !R.DeviceId || !R.Generation.Value || !R.Sequence
                    || (R.Kind!=ERawDeviceKind::Desktop&&!R.State.IsValid(R.Kind))
					|| (Previous && (Previous->Sequence == std::numeric_limits<std::uint64_t>::max()
						|| R.Sequence != Previous->Sequence + 1))) { FrozenInvalid = true; return false; }
				const bool Same = Previous && SameDevice(*Previous, R);
				if ((!Same && !R.FreshBaseline) || (Same && !SameControls(Previous->State, R.State))
					|| (Same && R.TimestampMicroseconds < Previous->TimestampMicroseconds)) { FrozenInvalid = true; return false; }
				if (!PhysicalClosed && Ticket.PhysicalFence == PhysicalFence
					&& (!Paused || Ready || (ResumeRequested && R.FreshBaseline)))
				{
					if (R.FreshBaseline)
					{
						Replaced = true; Changes.clear(); Publications.clear();
						Baseline = R; Latest = R;
						if (ResumeRequested) Ready = true;
					}
					else
					{
						if (!Latest || !SameDevice(*Latest, R)) { FrozenInvalid = true; return false; }
                        if(R.Kind==ERawDeviceKind::Desktop)
                        {
                            if((Replaced?0:Physical.DesktopPublications.size())+Publications.size()==FDesktopFrameIngress::MaxPublications){FrozenInvalid=true;return false;}
                            Publications.push_back(R.DesktopPublication);
                            Changes.insert(Changes.end(),R.DesktopPublication->Sample.Changes.begin(),R.DesktopPublication->Sample.Changes.end());
                        }
                        else for (std::size_t J = 0; J < R.State.Count; ++J)
                            if (Latest->State.Values[J].Value != R.State.Values[J].Value)
                                Changes.push_back({R.State.Values[J], {}, R.Sequence});
						if ((Replaced ? 0 : Physical.Changes.size()) + Changes.size() > FRawInputSample::MaxChanges)
						{ FrozenInvalid = true; return false; }
                        Latest = R;
					}
				}
				Previous = R;
			}
			if (Serial > std::numeric_limits<std::uint64_t>::max() - Batch.Count) { FrozenInvalid = true; return false; }
			if (Frozen)
				for (std::size_t I = 0; I < Batch.Count; ++I)
					if (Batch.Readings[I].FreshBaseline) FrozenInvalid = true;
			// Nothing below can fail: both lists were reserved at their limits.
			if (Replaced) Physical.Clear();
			Physical.Baseline = Baseline; Physical.Latest = Latest;
			Physical.Changes.insert(Physical.Changes.end(), Changes.begin(), Changes.end());
			Physical.DesktopPublications.insert(Physical.DesktopPublications.end(), Publications.begin(), Publications.end());
			LastAcquired = Previous; ResumeReady = Ready; RequiresFresh = false;
			for (std::size_t I = 0; I < Batch.Count; ++I) History[(++Serial) % Capacity] = Batch.Readings[I];
			return true;
		}
		catch (...) { return false; } // Lock failure happens before installation.
	}

	std::optional<FInputPollCutoff> FreezeForOwner(FFrameNumber Frame) override
	{
		if (FPresentationInputScope::IsActive()) return {};
		std::unique_lock<std::recursive_mutex> Window(PollWindowGate);
		std::lock_guard<std::mutex> Lock(Gate);
		if (Frozen) { FrozenInvalid = true; return {}; }
		auto Sample = PollLocked(Frame);
		if (!Sample) return {};
		Frozen = std::move(Sample); FrozenFrame = Frame;
		FrozenFence = PhysicalFence; FrozenDelivered = FrozenInvalid = false;
		FrozenOwner = std::this_thread::get_id();
		FrozenLease = std::move(Window);
		return FInputPollCutoff{Frozen->Sequence, Frozen->Generation.Value, FrozenFence};
	}
	bool CloseFrozenCutoff(const FInputPollCutoff& Cutoff) noexcept override
	{
		try
		{
			std::lock_guard<std::mutex> Lock(Gate);
			if (!FrozenLease.owns_lock() || FrozenOwner != std::this_thread::get_id()) return false;
			const bool Valid = Frozen && FrozenDelivered && !FrozenInvalid && !Closed && !PhysicalClosed && !Paused
				&& PhysicalFence == FrozenFence && Cutoff.LifecycleFence == FrozenFence
				&& Cutoff.Sequence == Frozen->Sequence && Cutoff.Generation == Frozen->Generation.Value;
			Frozen.reset(); FrozenDelivered = false;
			FrozenOwner = {};
			FrozenLease.unlock();
			return Valid;
		}
		catch (...) { return false; }
	}
	std::optional<FRawInputSample> Poll(FFrameNumber Frame) override
	{
		if (FPresentationInputScope::IsActive()) return {};
		std::lock_guard<std::mutex> Lock(Gate);
		if (Frozen)
		{
			if (FrozenInvalid || FrozenDelivered || Frame != FrozenFrame) { FrozenInvalid = true; return {}; }
			FrozenDelivered = true; return Frozen;
		}
		return PollLocked(Frame);
	}
private:
	std::optional<FRawInputSample> PollLocked(FFrameNumber Frame)
	{
		if (Closed || PhysicalClosed || Paused || Frame != NextFrame || Exhausted || !Physical.Latest
			|| DeliverySequence == std::numeric_limits<std::uint64_t>::max()) return {};
		const auto& R = Physical.Baseline ? *Physical.Baseline : *Physical.Latest;
		FRawInputSample Result;
		Result.DeviceId = R.DeviceId; Result.Generation = R.Generation; Result.Kind = R.Kind;
		Result.Sequence = DeliverySequence + 1;
		Result.Status = Physical.Baseline ? ERawSampleStatus::Resync : ERawSampleStatus::Valid;
        Result.FinalState.assign(R.State.Values.begin(), R.State.Values.begin() + R.State.Count);
        if(R.Kind==ERawDeviceKind::Desktop)
        {
            if(!HasValidDesktopProvenance(R))return {};
            auto Ingress=std::make_shared<FDesktopFrameIngress>();Ingress->Latest=R.DesktopPublication;
            if(Physical.Baseline)Ingress->Publications.push_back(R.DesktopPublication);
            else Ingress->Publications=Physical.DesktopPublications;
            Result.DesktopIngress=std::move(Ingress);
        }
		if (!Physical.Baseline)
		{
			Result.Changes.reserve(Physical.Changes.size());
			for (std::size_t I = 0; I < Physical.Changes.size(); ++I)
			{
				auto Change = Physical.Changes[I]; Change.Order = {Result.Sequence, static_cast<std::uint32_t>(I)};
				Result.Changes.push_back(Change);
			}
		}
        if (!Result.IsValid()&&!(Result.Kind==ERawDeviceKind::Desktop&&Result.Status==ERawSampleStatus::Resync
            &&Result.DesktopIngress&&Result.DesktopIngress->Latest->RequiresLifecycleEnvelope&&Result.FinalState.empty()))return {};
		// Do not discard edges after a baseline: Reset cannot contain transitions,
		// so those real later readings belong to the next physical consumption.
		if (Physical.Baseline) Physical.Baseline.reset(); else {Physical.Changes.clear();Physical.DesktopPublications.clear();}
		++DeliverySequence; Exhausted = Frame == std::numeric_limits<FFrameNumber>::max();
		if (!Exhausted) ++NextFrame;
		return Result;
	}

public:
	ELifecycleResult SetLifecyclePaused(bool Value) override
	{
		if (FPresentationInputScope::IsActive()) return ELifecycleResult::Rejected;
		std::lock_guard<std::recursive_mutex> Window(PollWindowGate);
		std::lock_guard<std::mutex> Lock(Gate);
		if (Closed || PhysicalClosed) return ELifecycleResult::Rejected;
		if (Value)
		{
			if (PhysicalFence == std::numeric_limits<std::uint64_t>::max()) return ELifecycleResult::Rejected;
			++PhysicalFence;
			Paused = true; ResumeRequested = ResumeReady = false; Physical.Clear();
			return ELifecycleResult::Applied;
		}
		if (!Paused) return ELifecycleResult::Unaffected;
		if (!ResumeReady) return ELifecycleResult::Rejected;
		Paused = false; ResumeRequested = ResumeReady = false;
		return ELifecycleResult::Applied;
	}
	// Request from the quiescent host authorizes logical resume at the first
	// NEW current reading acquired with the new fence. IsResumeReady acknowledges
	// that exact boundary: later edges are post-resume and must be retained even
	// if waking the physical worker is delayed. SetLifecyclePaused(false) only
	// releases consumption; it is NOT a second discard boundary.
	// Before requesting this, the host must have resolved every other pause gate.
	// Merely resubmitting a cached state is forbidden.
	bool RequestFreshResume()
	{
		if (FPresentationInputScope::IsActive()) return false;
		std::lock_guard<std::recursive_mutex> Window(PollWindowGate);
		std::lock_guard<std::mutex> Lock(Gate);
		if (Closed || PhysicalClosed || !Paused || PhysicalFence == std::numeric_limits<std::uint64_t>::max()) return false;
		++PhysicalFence;
		ResumeRequested = true; ResumeReady = false; Physical.Clear(); return true;
	}
	bool NeedsFreshResume() const
	{ std::lock_guard<std::mutex> Lock(Gate); return ResumeRequested && !ResumeReady; }
	bool IsResumeReady() const
	{ std::lock_guard<std::mutex> Lock(Gate); return ResumeRequested && ResumeReady; }
	ELifecycleResult CancelLifecycle() override
	{
		if (FPresentationInputScope::IsActive()) return ELifecycleResult::Rejected;
		std::lock_guard<std::recursive_mutex> Window(PollWindowGate);
		std::lock_guard<std::mutex> Lock(Gate);
		PhysicalClosed = true; Physical.Clear(); ResumeRequested = ResumeReady = false;
		return ELifecycleResult::Applied; // Control acquisition has a separate owner.
	}
	FAcquisitionHistory ReadControlsSince(FAcquisitionCursor Cursor) const
	{
		std::lock_guard<std::mutex> Lock(Gate);
		FAcquisitionHistory Out; Out.Next = {SessionId, Serial}; Out.ControlBarrier = ControlBarrier;
		if (Closed) { Out.Status = EAcquisitionRead::Closed; return Out; }
		if (Cursor.Session != SessionId || Cursor.Serial > Serial)
		{ Out.Status = EAcquisitionRead::InvalidCursor; return Out; }
		if (Serial - Cursor.Serial > Capacity || Cursor.Serial < ControlBarrier)
		{ Out.Status = EAcquisitionRead::Gap; return Out; }
		if (Cursor.Serial == Serial) return Out;
		Out.Readings.reserve(static_cast<std::size_t>(Serial - Cursor.Serial));
		for (auto S = Cursor.Serial; S < Serial; ) Out.Readings.push_back(History[(++S) % Capacity]);
		Out.Status = EAcquisitionRead::Batch; return Out;
	}
	std::optional<FAcquisitionBaseline> ReadControlBaseline() const
	{
		std::lock_guard<std::mutex> Lock(Gate);
		if (Closed || RequiresFresh || !LastAcquired) return {};
		return FAcquisitionBaseline{{SessionId, Serial}, *LastAcquired};
	}
	// An acquisition failure is explicit on both lanes; there is no partial
	// suffix or cached held state to use. Recovery requires a fresh baseline.
	FAcquisitionInvalidation Invalidate()
	{
		std::lock_guard<std::recursive_mutex> Window(PollWindowGate);
		std::lock_guard<std::mutex> Lock(Gate);
		const auto Before = ControlBarrier;
		FrozenInvalid = true; Physical.Clear(); RequiresFresh = true;
		if (Serial == std::numeric_limits<std::uint64_t>::max()) Closed = true;
		else ControlBarrier = Serial + 1;
		ResumeReady = false;
		return {SessionId, Serial, Before, ControlBarrier};
	}
	void Close()
	{ std::lock_guard<std::recursive_mutex> Window(PollWindowGate); std::lock_guard<std::mutex> Lock(Gate); Closed = true; Physical.Clear(); }
private:
	static bool SameDevice(const FAcquiredRawState& A, const FAcquiredRawState& B) noexcept
	{ return A.DeviceId == B.DeviceId && A.Generation.Value == B.Generation.Value && A.Kind == B.Kind; }
	static bool SameControls(const FCanonicalRawState& A, const FCanonicalRawState& B) noexcept
	{
		if (A.Count != B.Count) return false;
		for (std::size_t I = 0; I < A.Count; ++I) if (!(A.Values[I].Control == B.Values[I].Control)) return false;
		return true;
	}
	struct FPhysicalBuffer
	{
		std::optional<FAcquiredRawState> Baseline, Latest;
		std::vector<FRawChange> Changes;
        std::vector<std::shared_ptr<const FDesktopPublication>> DesktopPublications;
		FPhysicalBuffer()
		{ Changes.reserve(FRawInputSample::MaxChanges); DesktopPublications.reserve(FDesktopFrameIngress::MaxPublications); }
		void Clear() noexcept
		{ Baseline.reset(); Latest.reset(); Changes.clear(); DesktopPublications.clear(); }
	};
	mutable std::mutex Gate;
	std::recursive_mutex PollWindowGate;
	std::unique_lock<std::recursive_mutex> FrozenLease;
	std::thread::id FrozenOwner;
	const FKeyboardFocus TextEntry;
	const std::uint64_t SessionId;
	std::vector<FAcquiredRawState> History = std::vector<FAcquiredRawState>(Capacity); // Two megabytes, never on a stack.
	std::optional<FAcquiredRawState> LastAcquired;
	FPhysicalBuffer Physical;
	std::optional<FRawInputSample> Frozen;
	FFrameNumber FrozenFrame = 0;
	std::uint64_t FrozenFence = 0;
	bool FrozenDelivered = false, FrozenInvalid = false;
	std::uint64_t Serial = 0, DeliverySequence = 0, ControlBarrier = 0;
	std::uint64_t PhysicalFence = 1;
	FFrameNumber NextFrame = 0;
	bool Closed = false, PhysicalClosed = false, Paused = false, ResumeRequested = false, ResumeReady = false, Exhausted = false;
	bool RequiresFresh = true;
};
}
