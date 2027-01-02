#pragma once

#include "DeviceDiscovery.h"
#include <cmath>

namespace Speed::Input
{
struct FActivityThresholds { float Enter, Exit, Delta; };
// No numeric defaults. These govern source activity, not gameplay axis mapping.
struct FActivityConfig
{
	FActivityThresholds Stick, Trigger;
	FFrameNumber MinimumResidenceFrames;
	std::size_t MaximumDevices;
	EDeviceKind HybridDeviceKind;
	// Optional startup owner. A device must have supplied a real reading first.
	// No fallback is made after an owner disconnects or while a lock is set.
	std::optional<EDeviceKind> StartupPreferredKind;
	// One local player retains a healthy gamepad owner when an emulator
	// mirrors its activity as another GameInput gamepad.
	bool RetainSameKindOwner = false;
    // Product preference at startup/fallback and simultaneous claims. A real
    // newer keyboard command remains eligible while a pad is connected.
    bool GamepadPriority = false;
};
struct FActivityState
{
	std::array<bool, 256> Buttons{};
	std::array<float, 6> Axes{}; // LT, RT [0,1]; LX,LY,RX,RY [-1,1].
};
struct FActivityChoice { FDeviceId Id; EDeviceKind Kind; };

/** Acquisition-owner-only values policy; caller serializes lifecycle/Observe/
 * Decide. It neither produces frames nor writes a session. Raw reports use one
 * comparable backend timestamp domain. Decisions run at forward frame boundaries.
 */
class FDeviceActivityPolicy
{
public:
	explicit FDeviceActivityPolicy(FActivityConfig InConfig) : Config(InConfig), Failed(!ValidConfig(InConfig)) {}
	static bool ValidConfig(const FActivityConfig& C)
	{
		const auto Valid = [](FActivityThresholds T)
		{
			return std::isfinite(T.Enter) && std::isfinite(T.Exit) && std::isfinite(T.Delta)
				&& T.Exit >= 0 && T.Exit < T.Enter && T.Enter <= 1 && T.Delta > 0 && T.Delta <= 1;
		};
		return Valid(C.Stick) && Valid(C.Trigger) && C.MaximumDevices > 0
			&& C.MaximumDevices <= FDeviceDiscovery::Capacity
			&& (C.HybridDeviceKind == EDeviceKind::Keyboard || C.HybridDeviceKind == EDeviceKind::Gamepad)
			&& (!C.StartupPreferredKind || *C.StartupPreferredKind == EDeviceKind::Keyboard
				|| *C.StartupPreferredKind == EDeviceKind::Gamepad);
	}
	bool Sync(const std::vector<FDiscoveredDevice>& Devices)
	{
		if (Failed) return false;
		std::map<FDeviceId, FTracker> Next;
		for (const auto& D : Devices)
		{
			if (!D.Connected || !(D.SupportedKinds & 3)) continue;
			if (Next.size() == Config.MaximumDevices || Next.count(D.Id)) { Failed = true; return false; }
			const auto Kind = (D.SupportedKinds & 3) == 3 ? Config.HybridDeviceKind
				: (D.SupportedKinds & 1) ? EDeviceKind::Keyboard : EDeviceKind::Gamepad;
			const auto Old = Trackers.find(D.Id);
			if (Old != Trackers.end() && Old->second.Device.Revision == D.Revision && Old->second.Kind == Kind)
				Next.emplace(D.Id, Old->second);
			else { FTracker T{}; T.Device = D; T.Kind = Kind; Next.emplace(D.Id, T); }
		}
		Trackers = std::move(Next); return true;
	}
	std::optional<EDeviceKind> Kind(const FDeviceId& Id) const
	{
		const auto It = Trackers.find(Id); return It == Trackers.end() ? std::nullopt : std::optional<EDeviceKind>(It->second.Kind);
	}
	void ResetDevice(const FDeviceId& Id)
	{
		const auto It = Trackers.find(Id);
		if (It != Trackers.end()) { auto& T = It->second; T.HasBaseline = false; T.Pending.reset(); T.PendingPress = false; T.Timestamp.reset(); }
	}
	void SetPaused(bool Value)
	{
		Paused = Value;
		for (auto& Item : Trackers) ResetDevice(Item.first);
	}
	void SetLock(std::optional<FDeviceId> Id) { Locked = Id; }
	bool Observe(const FDeviceId& Id, std::uint64_t Revision, std::uint64_t Timestamp, const FActivityState& State,
        bool SelectedByUpstreamActivity = false)
	{
		if (Failed || Paused) return false;
		const auto It = Trackers.find(Id);
		if (It == Trackers.end() || It->second.Device.Revision != Revision) return false;
		auto& T = It->second;
		for (std::size_t I = 0; I < State.Axes.size(); ++I)
			if (!std::isfinite(State.Axes[I]) || State.Axes[I] > 1 || State.Axes[I] < (I < 2 ? 0 : -1))
			{ ResetDevice(Id); return false; }
		if (T.Timestamp && Timestamp < *T.Timestamp) { ResetDevice(Id); return false; }
        // A composed backend may relay its exact selected-device activity
        // receipt in THIS observation. Baseline/readability alone never sets it.
		bool Press = false;
		if (T.HasBaseline)
			for (std::size_t I = 0; I < State.Buttons.size(); ++I)
				Press = Press || (State.Buttons[I] && !T.Previous.Buttons[I]); // Releases never reclaim ownership.
		bool Activity = SelectedByUpstreamActivity || Press;
		for (std::size_t I = 0; I < 4; ++I)
		{
			const float X = I < 2 ? State.Axes[I] : State.Axes[2 + (I - 2) * 2];
			const float Y = I < 2 ? 0 : State.Axes[3 + (I - 2) * 2];
			const float Magnitude = std::sqrt(X * X + Y * Y);
			const auto Threshold = I < 2 ? Config.Trigger : Config.Stick;
			auto& A = T.Analog[I];
			if (!T.HasBaseline) { A = {Magnitude >= Threshold.Enter, X, Y}; continue; }
			if (Magnitude <= Threshold.Exit) { A = {false, X, Y}; continue; }
			if (Magnitude < Threshold.Enter) continue; // Hysteresis band never claims activity.
			const auto DX = X - A.X, DY = Y - A.Y;
			if (!A.Active || DX * DX + DY * DY >= Threshold.Delta * Threshold.Delta)
			{
				Activity = true; A = {true, X, Y};
			}
		}
		T.Previous = State; T.HasBaseline = true; T.Timestamp = Timestamp;
		if (Activity) { T.Pending = Timestamp; T.PendingPress = T.PendingPress || Press; }
		return true;
	}
	// nullopt means neutral; all pending activity is consumed even when residence
	// or lock suppresses it. Stale suppressed activity cannot trigger a later switch.
	std::optional<FActivityChoice> Decide(FFrameNumber Frame)
	{
		if (Failed) return std::nullopt;
		if (LastFrame && Frame == *LastFrame) return LastChoice;
		if (LastFrame && (Frame < *LastFrame || *LastFrame == std::numeric_limits<FFrameNumber>::max() || Frame != *LastFrame + 1))
		{ Failed = true; return std::nullopt; }
		std::optional<FDeviceId> Winner;
		bool StartupChoice = false;
		if (!Paused)
		{
			if (Locked) { if (Trackers.count(*Locked)) Winner = Locked; }
			else
			{
				if (Remembered && Trackers.count(*Remembered)) Winner = Remembered;
				// Accepted time remains a global floor even if its device disappeared.
				std::optional<std::uint64_t> Best = LastClaimTimestamp;
				for (const auto& Item : Trackers)
				{
					const auto Stamp = Item.second.Pending;
					if (!Stamp) continue;
                    const bool DifferentKinds = Winner && Trackers.at(*Winner).Kind != Item.second.Kind;
                    const bool PreferredTie = Config.GamepadPriority && DifferentKinds
                        ? Item.second.Kind == EDeviceKind::Gamepad
                        : (!Winner || (Remembered && Item.first == *Remembered));
					if (!Best || *Stamp > *Best || (*Stamp == *Best && PreferredTie))
					{ Best = Stamp; Winner = Item.first; }
				}
				if (Winner && Remembered && *Winner != *Remembered && Trackers.count(*Remembered)
					&& LastSwitch && Frame - *LastSwitch < Config.MinimumResidenceFrames
					&& (!Config.GamepadPriority || Trackers.at(*Remembered).HasClaimedOwnership)) Winner = Remembered;
				// A startup fallback is readable, but has not earned ownership through activity.
				// Let the first real pad command replace it before suppressing mirrored pads.
				if (Winner && Remembered && *Winner != *Remembered && LastClaimTimestamp && Config.RetainSameKindOwner)
				{
					const auto Owner = Trackers.find(*Remembered);
					if (Owner != Trackers.end() && Owner->second.HasBaseline
						&& (!Config.GamepadPriority || Owner->second.HasClaimedOwnership)
						&& Owner->second.Kind == EDeviceKind::Gamepad
						&& Owner->second.Kind == Trackers.at(*Winner).Kind) Winner = Remembered;
				}
				if (!Winner && !Remembered && Config.StartupPreferredKind)
				{
					// Stable ID order within the preferred kind. A connected device with
					// no readable OS state cannot acknowledge a fresh resume.
                    const auto Preferred = Config.GamepadPriority ? EDeviceKind::Gamepad : *Config.StartupPreferredKind;
					for (const auto Kind : {Preferred,
						Preferred == EDeviceKind::Keyboard ? EDeviceKind::Gamepad : EDeviceKind::Keyboard})
					{
						for (const auto& Item : Trackers)
							if (Item.second.Kind == Kind && Item.second.HasBaseline)
							{ Winner = Item.first; StartupChoice = true; break; }
						if (Winner) break;
					}
				}
			}
		}
        if (!Paused && !Locked && Config.GamepadPriority)
        {
            // Readability grants a startup/removal fallback, never a permanent
            // veto over a keyboard selected by real newer activity. Preserve a
            // healthy current owner; after removal prefer a readable pad.
            const auto Pick=[&](EDeviceKind Kind)->std::optional<FDeviceId>
            {
                if (Remembered)
                    if (const auto I=Trackers.find(*Remembered); I!=Trackers.end()
                        && I->second.Kind==Kind && I->second.HasBaseline) return I->first;
                for (const auto& I:Trackers)
                    if (I.second.Kind==Kind && I.second.HasBaseline) return I.first;
                return {};
            };
            if (!Winner || !Trackers.at(*Winner).HasBaseline)
            {
                Winner=Pick(EDeviceKind::Gamepad);
                if (!Winner) Winner=Pick(EDeviceKind::Keyboard);
            }
        }
        LastChoiceByActivity = !Paused && Winner && Trackers.at(*Winner).Pending
            && (!LastClaimTimestamp || *Trackers.at(*Winner).Pending >= *LastClaimTimestamp);
        LastChoiceByPress = LastChoiceByActivity && Trackers.at(*Winner).PendingPress;
		if (Winner && Trackers.at(*Winner).Pending
			&& (!LastClaimTimestamp || *Trackers.at(*Winner).Pending >= *LastClaimTimestamp))
			Trackers.at(*Winner).HasClaimedOwnership = true;
		if (Winner && !StartupChoice && (!Remembered || *Winner != *Remembered)
			&& (!Config.GamepadPriority || Trackers.at(*Winner).HasClaimedOwnership)) LastSwitch = Frame;
		if (Winner && Trackers.at(*Winner).Pending
			&& (!LastClaimTimestamp || *Trackers.at(*Winner).Pending > *LastClaimTimestamp)) LastClaimTimestamp = Trackers.at(*Winner).Pending;
		if (Winner) Remembered = Winner;
		for (auto& Item : Trackers) { Item.second.Pending.reset(); Item.second.PendingPress = false; }
		LastChoice.reset();
		if (Winner) LastChoice = FActivityChoice{*Winner, Trackers.at(*Winner).Kind};
		LastFrame = Frame; return LastChoice;
	}
    // Receipt for the exact latest Decide. No held baseline, suppressed losing
    // device, or old lifetime claim can turn into a new claim through this API.
    bool SelectedByActivity() const { return LastChoiceByActivity; }
    // Same receipt, true only when that activity includes a button that was
    // released in the previous observation. An axis or a relayed claim is not a press.
    bool SelectedByPress() const { return LastChoiceByPress; }
    std::pair<std::size_t, std::size_t> ReadableDeviceCounts() const
    {
        std::pair<std::size_t, std::size_t> Counts{};
        for (const auto& Item : Trackers) if (Item.second.HasBaseline)
            Item.second.Kind == EDeviceKind::Keyboard ? ++Counts.first : ++Counts.second;
        return Counts; // Values already admitted by Observe; no device read.
    }
	bool IsFailed() const { return Failed; }
private:
	struct FAnalog { bool Active = false; float X = 0, Y = 0; };
	struct FTracker
	{
		FDiscoveredDevice Device{};
		EDeviceKind Kind = EDeviceKind::Keyboard;
		FActivityState Previous{};
		std::array<FAnalog, 4> Analog{};
		std::optional<std::uint64_t> Timestamp, Pending;
		bool HasBaseline = false, PendingPress = false;
		// A selected real command in this lifecycle revision. Pause/rearm keeps
		// the claim; Sync starts a new tracker when the revision changes.
		bool HasClaimedOwnership = false;
	};
	const FActivityConfig Config;
	std::map<FDeviceId, FTracker> Trackers;
	std::optional<FDeviceId> Remembered, Locked;
	std::optional<FFrameNumber> LastFrame, LastSwitch;
	std::optional<std::uint64_t> LastClaimTimestamp;
	std::optional<FActivityChoice> LastChoice;
	bool Failed = false, Paused = false, LastChoiceByActivity = false, LastChoiceByPress = false;
};
}
