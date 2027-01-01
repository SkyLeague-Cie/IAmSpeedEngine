#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>
#include <array>
#include <memory>

namespace Speed::Input::V2
{
struct FDesktopFrameIngress;
// These clocks are deliberately different types. None is a render frame.
struct FStreamEpoch { std::uint64_t Value = 0; };
struct FMappingRevision { std::uint64_t Value = 0; };
struct FDeviceGeneration { std::uint64_t Value = 0; };
enum class ERawDeviceKind : std::uint8_t { Keyboard, Gamepad, Desktop };
enum class ERawControlKind : std::uint8_t { KeyboardUsage, PadButton, PadAxis, MouseButton };
enum class EMouseButton : std::uint16_t { Left, Right, Middle, Count };
inline bool IsControlKindForDevice(ERawControlKind Control, ERawDeviceKind Device)
{
	switch (Device)
	{
	case ERawDeviceKind::Keyboard: return Control == ERawControlKind::KeyboardUsage;
	case ERawDeviceKind::Gamepad: return Control == ERawControlKind::PadButton || Control == ERawControlKind::PadAxis;
	case ERawDeviceKind::Desktop: return Control == ERawControlKind::KeyboardUsage || Control == ERawControlKind::MouseButton;
	default: return false;
	}
}
enum class EPadButton : std::uint16_t
{
	South, East, West, North, DPadUp, DPadDown, DPadLeft, DPadRight,
	LeftShoulder, RightShoulder, LeftStick, RightStick, Menu, View, Count
};
enum class EPadAxis : std::uint16_t { LeftX, LeftY, RightX, RightY, LeftTrigger, RightTrigger, Count };
struct FRawControl
{
	ERawControlKind Kind = ERawControlKind::KeyboardUsage;
	std::uint16_t Code = 0;
	bool IsValid() const
	{
		switch (Kind)
		{
		case ERawControlKind::KeyboardUsage:
			// HID usage page 0x07; reserved/error/vendor usages are unsupported.
			return (Code >= 4 && Code <= 0xA4) || (Code >= 0xE0 && Code <= 0xE7);
		case ERawControlKind::PadButton: return Code < static_cast<std::uint16_t>(EPadButton::Count);
		case ERawControlKind::PadAxis: return Code < static_cast<std::uint16_t>(EPadAxis::Count);
		case ERawControlKind::MouseButton: return Code < static_cast<std::uint16_t>(EMouseButton::Count);
		default: return false;
		}
	}
	bool Accepts(float Value) const
	{
		if (!IsValid() || !std::isfinite(Value)) return false;
		if (Kind != ERawControlKind::PadAxis) return Value == 0.0f || Value == 1.0f;
		return Value <= 1.0f && Value >= (Code < 4 ? -1.0f : 0.0f);
	}
};
inline bool operator==(FRawControl A, FRawControl B) { return A.Kind == B.Kind && A.Code == B.Code; }
inline bool operator<(FRawControl A, FRawControl B)
{ return A.Kind < B.Kind || (A.Kind == B.Kind && A.Code < B.Code); }
struct FSourceOrder
{
	std::uint64_t Sequence = 0;
	std::uint32_t WithinSequence = 0;
};
inline bool operator<(FSourceOrder A, FSourceOrder B)
{ return A.Sequence < B.Sequence || (A.Sequence == B.Sequence && A.WithinSequence < B.WithinSequence); }
struct FRawValue { FRawControl Control; float Value = 0; };
struct FRawChange
{
	FRawValue State; FSourceOrder Order;
	// Nonzero identifies one atomic full-state observation. Evaluate actions
	// after its last changed control, never after an arbitrary intermediate diff.
	// Zero preserves individually ordered changes supplied by event backends.
	std::uint64_t AtomicGroup = 0;
};
struct FCanonicalRawState
{
	std::array<FRawValue, 256> Values{};
	std::size_t Count = 0;
	bool IsValid(ERawDeviceKind Kind) const noexcept
	{
		if (!Count || Count > Values.size() || Kind > ERawDeviceKind::Desktop) return false;
		for (std::size_t I = 0; I < Count; ++I)
			if (!Values[I].Control.Accepts(Values[I].Value)
				|| (I && !(Values[I - 1].Control < Values[I].Control))
				|| !IsControlKindForDevice(Values[I].Control.Kind, Kind)) return false;
		return true;
	}
};
enum class ERawSampleStatus : std::uint8_t { Valid, Resync, Overflow, Unsupported };

// An acquisition DTO, copied/validated by the future mapper. FinalState lists
// EVERY supported control (including neutral values), in canonical order; this
// is also the capability list. Desktop union DTOs may contain keyboard and
// mouse controls, but need their versioned provenance/lifecycle envelope before
// production admission. Raw structural validity alone does not authorize them.
struct FRawInputSample
{
	static constexpr std::size_t MaxControls = 256;
	// Changes that may wait for one physical step: about a quarter of a second of
	// two moving sticks read every millisecond.
	static constexpr std::size_t MaxChanges = 1024;
	std::uint64_t DeviceId = 0;
	FDeviceGeneration Generation;
	ERawDeviceKind Kind = ERawDeviceKind::Keyboard;
	std::uint64_t Sequence = 0;
	ERawSampleStatus Status = ERawSampleStatus::Unsupported;
	std::vector<FRawValue> FinalState;
	std::vector<FRawChange> Changes;
    std::shared_ptr<const FDesktopFrameIngress> DesktopIngress;
	bool IsValid() const
	{
		if (!DeviceId || !Generation.Value || !Sequence || Kind > ERawDeviceKind::Desktop
			|| Status > ERawSampleStatus::Resync || FinalState.empty()
			|| FinalState.size() > MaxControls || Changes.size() > MaxChanges
			|| (Status == ERawSampleStatus::Resync && !Changes.empty())) return false;
		for (std::size_t I = 0; I < FinalState.size(); ++I)
		{
			const auto& S = FinalState[I];
			if (!S.Control.Accepts(S.Value) || (I && !(FinalState[I - 1].Control < S.Control))
				|| !IsControlKindForDevice(S.Control.Kind, Kind)) return false;
		}
		std::uint64_t LastGroup = 0;
		for (std::size_t I = 0; I < Changes.size(); ++I)
		{
			const auto& C = Changes[I];
			if (!C.State.Control.Accepts(C.State.Value) || !C.Order.Sequence || C.Order.Sequence > Sequence
				|| (I && !(Changes[I - 1].Order < C.Order))) return false;
			if (C.AtomicGroup)
			{
				if (!I || Changes[I - 1].AtomicGroup != C.AtomicGroup)
				{ if (C.AtomicGroup <= LastGroup) return false; LastGroup = C.AtomicGroup; }
				else if (C.Order.Sequence != Changes[I - 1].Order.Sequence) return false;
				for (std::size_t J = I; J && Changes[J - 1].AtomicGroup == C.AtomicGroup; --J)
					if (Changes[J - 1].State.Control == C.State.Control) return false;
			}
			const FRawValue* Final = nullptr;
			for (const auto& S : FinalState) if (S.Control == C.State.Control) Final = &S;
			if (!Final) return false;
			bool Last = true;
			for (std::size_t J = I + 1; J < Changes.size(); ++J)
				if (Changes[J].State.Control == C.State.Control) Last = false;
			if (Last && Final->Value != C.State.Value) return false;
		}
		return true;
	}
};
}
