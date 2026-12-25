#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <type_traits>
#include <utility>

namespace Speed::Netcode
{
// A value observed at one frame. Packet authentication and edge delivery
// belong to the caller. A predicted value carries no packet or device identity.
struct FNetworkInputState
{
    static constexpr std::size_t ActionCount = 32;
    std::uint64_t Frame = 0;
    std::array<std::int16_t, ActionCount> Values{};
    std::uint32_t ActiveMask = 0;
    bool Reset = false;
};

struct FNetworkInputAxisRange
{
    std::int16_t Min = 0, Max = 0;
};

using FNetworkInputAxisRanges = std::array<FNetworkInputAxisRange, FNetworkInputState::ActionCount>;

struct FNetworkAxisExtrapolationLimits
{
    // Zero disables look-back for extrapolation. Limits never affect the
    // treatment of digital actions or the confirmation of originals.
    std::uint8_t HorizonFrames = 0;
    std::uint16_t MaxSlopePermilleOfAxisRange = 0;
    std::uint16_t MaxSlopeVariationUnits = 0;

    bool Valid(std::uint64_t HistoryFrames) const noexcept
    {
        if (!HorizonFrames) return !MaxSlopePermilleOfAxisRange && !MaxSlopeVariationUnits;
        return HorizonFrames <= HistoryFrames && MaxSlopePermilleOfAxisRange > 0
            && MaxSlopePermilleOfAxisRange <= 1000;
    }
};

struct FNetworkInputPredictionContext
{
    std::uint64_t Frame;
    const FNetworkInputState& Earlier;
    const FNetworkInputState* Later = nullptr;
    std::uint32_t ContinuousAxes = 0;
    const FNetworkInputState* Previous = nullptr;
    const FNetworkInputState* BeforePrevious = nullptr;
    const FNetworkInputAxisRanges* Ranges = nullptr;
};

struct FNetworkInputPredictionPolicy
{
    static constexpr std::size_t Window = 64;
    using FFunction = FNetworkInputState (*)(const FNetworkInputPredictionContext&) noexcept;
    FFunction Predict = nullptr;
    FNetworkAxisExtrapolationLimits Extrapolation;

    static FNetworkInputState Hold(const FNetworkInputPredictionContext& Context) noexcept
    {
        return {Context.Frame, Context.Earlier.Values, Context.Earlier.ActiveMask};
    }

    // A bracket is optional. Live prediction can always proceed with Hold.
    // No digital transition or interpolation over a reset.
    static FNetworkInputState InterpolateAxes(const FNetworkInputPredictionContext& Context) noexcept
    {
        auto Result = Hold(Context);
        const auto* Later = Context.Later;
        if (!Later || Context.Earlier.Reset || Later->Reset
            || Context.Frame <= Context.Earlier.Frame || Context.Frame >= Later->Frame
            || Later->Frame - Context.Earlier.Frame >= Window)
            return Result;
        const auto Span = static_cast<std::int32_t>(Later->Frame - Context.Earlier.Frame);
        const auto Offset = static_cast<std::int32_t>(Context.Frame - Context.Earlier.Frame);
        for (std::size_t Index = 0; Index < FNetworkInputState::ActionCount; ++Index)
        {
            const auto Bit = std::uint32_t{1} << Index;
            if (!(Context.ContinuousAxes & Bit)) continue;
            const auto Start = std::int32_t(Context.Earlier.Values[Index]);
            const auto End = std::int32_t(Later->Values[Index]);
            const auto Weighted = Start * (Span - Offset) + End * Offset;
            Result.Values[Index] = static_cast<std::int16_t>(
                (Weighted + (Weighted < 0 ? -Span / 2 : Span / 2)) / Span);
            if (Result.Values[Index] || ((Context.Earlier.ActiveMask & Later->ActiveMask) & Bit))
                Result.ActiveMask |= Bit;
            else Result.ActiveMask &= ~Bit;
        }
        return Result;
    }

    FNetworkInputState ExtrapolateUnconfirmedAxes(const FNetworkInputPredictionContext& Context,
        FNetworkInputState Result) const noexcept
    {
        const auto* Previous = Context.Previous;
        const auto* BeforePrevious = Context.BeforePrevious;
        if (!Extrapolation.HorizonFrames || Context.Later || !Context.Ranges || !Previous || !BeforePrevious
            || Context.Earlier.Reset || Previous->Reset || BeforePrevious->Reset
            || Context.Frame <= Context.Earlier.Frame || Context.Earlier.Frame <= Previous->Frame
            || Previous->Frame <= BeforePrevious->Frame || Context.Earlier.Frame - Previous->Frame != 1
            || Previous->Frame - BeforePrevious->Frame != 1) return Result;

        const auto Frames = static_cast<std::int32_t>(
            std::min<std::uint64_t>(Context.Frame - Context.Earlier.Frame, Extrapolation.HorizonFrames));
        for (std::size_t Index = 0; Index < FNetworkInputState::ActionCount; ++Index)
        {
            const auto Bit = std::uint32_t{1} << Index;
            if (!(Context.ContinuousAxes & Bit)) continue;
            const auto [Min, Max] = (*Context.Ranges)[Index];
            const auto Last = std::int32_t(Context.Earlier.Values[Index]);
            const auto Slope = Last - Previous->Values[Index];
            const auto PriorSlope = std::int32_t(Previous->Values[Index]) - BeforePrevious->Values[Index];
            const auto MaxSlope = std::int32_t(Max - Min) * Extrapolation.MaxSlopePermilleOfAxisRange / 1000;
            if (Min >= Max || Slope == 0 || (Slope > 0) != (PriorSlope > 0)
                || PriorSlope == 0 || Slope > MaxSlope || Slope < -MaxSlope
                || Slope - PriorSlope > Extrapolation.MaxSlopeVariationUnits
                || PriorSlope - Slope > Extrapolation.MaxSlopeVariationUnits) continue;
            const auto Value = std::clamp(Last + Slope * Frames, std::int32_t(Min), std::int32_t(Max));
            Result.Values[Index] = static_cast<std::int16_t>(Value);
            if (Value || ((Context.Earlier.ActiveMask & Previous->ActiveMask) & Bit)) Result.ActiveMask |= Bit;
            else Result.ActiveMask &= ~Bit;
        }
        return Result;
    }

    FNetworkInputState Evaluate(const FNetworkInputPredictionContext& Context) const noexcept
    {
        auto Result = Predict ? Predict(Context) : Hold(Context);
        Result.Frame = Context.Frame;
        Result.Reset = false;
        return ExtrapolateUnconfirmedAxes(Context, std::move(Result));
    }
};

// A game supplies the value type and the comparison. The frame and actor
// identity check is shared and runs before any game callback.
enum class EPhysicsPredictionMatch : std::uint8_t { Unavailable, WithinLimits, Divergent };

template<class TPhysicsState>
struct TNetworkPhysicsState
{
    std::uint64_t Frame = 0;
    std::uint64_t Actor = 0;
    std::uint64_t Incarnation = 0;
    TPhysicsState State;
};

template<class TPhysicsState>
struct TNetworkPhysicsPredictionPolicy
{
    using FSample = TNetworkPhysicsState<TPhysicsState>;
    using FExtrapolate = std::optional<TPhysicsState> (*)(const TPhysicsState&, std::uint64_t Frames) noexcept;
    using FCompare = EPhysicsPredictionMatch (*)(const TPhysicsState&, const TPhysicsState&) noexcept;
    FCompare Compare = nullptr;
    FExtrapolate Extrapolate = nullptr;

    std::optional<FSample> Predict(const FSample& Earlier, std::uint64_t TargetFrame, std::uint64_t MaxFrames) const noexcept
    {
        if (!Extrapolate || !Earlier.Frame || !Earlier.Actor || !Earlier.Incarnation
            || TargetFrame <= Earlier.Frame || TargetFrame - Earlier.Frame > MaxFrames)
            return {};
        auto State = Extrapolate(Earlier.State, TargetFrame - Earlier.Frame);
        if (!State) return {};
        return FSample{TargetFrame, Earlier.Actor, Earlier.Incarnation, std::move(*State)};
    }

    // A game may pass a callback capturing its immutable per-world limits.
    // The policy calls it synchronously and retains neither callback nor context.
    template<class FComparison>
    EPhysicsPredictionMatch CompareSameFrame(const FSample& Authority, const FSample& Predicted,
        FComparison&& CompareState) const noexcept
    {
        static_assert(std::is_nothrow_invocable_r_v<EPhysicsPredictionMatch, FComparison,
            const TPhysicsState&, const TPhysicsState&>,
            "A physics comparison must return a match and be noexcept");
        if (!Authority.Frame || !Authority.Actor || !Authority.Incarnation
            || Authority.Frame != Predicted.Frame || Authority.Actor != Predicted.Actor
            || Authority.Incarnation != Predicted.Incarnation)
            return EPhysicsPredictionMatch::Unavailable;
        return std::forward<FComparison>(CompareState)(Authority.State, Predicted.State);
    }

    EPhysicsPredictionMatch CompareSameFrame(const FSample& Authority, const FSample& Predicted) const noexcept
    {
        if (!Compare)
            return EPhysicsPredictionMatch::Unavailable;
        return CompareSameFrame(Authority, Predicted, Compare);
    }
};
}
