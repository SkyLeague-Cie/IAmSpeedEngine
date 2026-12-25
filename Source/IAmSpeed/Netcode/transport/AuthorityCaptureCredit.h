#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>

namespace Speed::Netcode
{
// The caller supplies the cursor of a verified, committed authority stream.
// This only releases capture credit for frames that the producer has already
// created. It is not proof that the authority used any original in that prefix.
inline std::optional<std::uint64_t> AdvanceAuthorityCaptureCredit(
    std::uint64_t CommittedFrame, std::uint64_t NextCapturedFrame, std::uint64_t CurrentCredit) noexcept
{
    if (!NextCapturedFrame || CommittedFrame == std::numeric_limits<std::uint64_t>::max()) return {};
    const auto Through = std::min(CommittedFrame, NextCapturedFrame - 1);
    return Through > CurrentCredit ? std::optional<std::uint64_t>(Through) : std::nullopt;
}

// Frames that the authority closed, as seen by one input producer. A producer
// that stalled may find its next frame already closed. Such a frame can no
// longer be used, so it is produced without pacing until the usual lead over
// the authority is back. Sequences stay contiguous and nothing is confirmed.
struct FAuthorityCaptureProgress
{
    // Ten minutes at 120 Hz. A larger step is not a stall.
    static constexpr std::uint64_t MaxSkip = 72000;

    std::optional<std::uint64_t> ClosedThrough;
    bool CatchingUp = false;

    bool Observe(std::uint64_t CommittedFrame, std::uint64_t NextFrame) noexcept
    {
        if (CommittedFrame == std::numeric_limits<std::uint64_t>::max()
            || (CommittedFrame > NextFrame && CommittedFrame - NextFrame > MaxSkip)) return false;
        if (!ClosedThrough || CommittedFrame > *ClosedThrough) ClosedThrough = CommittedFrame;
        CatchingUp = CatchingUp || NextFrame <= *ClosedThrough;
        return true;
    }

    bool IsClosed(std::uint64_t Frame) const noexcept { return ClosedThrough && Frame <= *ClosedThrough; }

    std::uint64_t Credit(std::uint64_t Processed) const noexcept
    { return ClosedThrough ? std::max(Processed, *ClosedThrough) : Processed; }
};

// The input batches carry only confirmed originals. When every player misses a
// frame there is no batch, so the authority reports its cursor on its own.
// The owning reliable channel orders both kinds of message.
struct FAuthorityInputProgress
{
    static constexpr std::size_t Bytes = 28;
    static constexpr std::uint32_t Magic = 0x31504952; // RIP1
    using FWire = std::array<std::uint8_t, Bytes>;

    std::uint64_t Session = 0, StreamEpoch = 0, Frame = 0;

    FWire Encode() const noexcept
    {
        FWire Out{};
        std::size_t At = 0;
        const auto Put = [&](std::uint64_t Value, unsigned Width)
        { for (unsigned I = 0; I < Width; ++I) Out[At++] = std::uint8_t(Value >> (8 * I)); };
        Put(Magic, 4); Put(Session, 8); Put(StreamEpoch, 8); Put(Frame, 8);
        return Out;
    }

    static std::optional<FAuthorityInputProgress> Decode(const std::uint8_t* Data, std::size_t Size) noexcept
    {
        if (!Data || Size != Bytes) return {};
        std::size_t At = 0;
        const auto Get = [&](unsigned Width)
        {
            std::uint64_t Value = 0;
            for (unsigned I = 0; I < Width; ++I) Value |= std::uint64_t(Data[At++]) << (8 * I);
            return Value;
        };
        if (Get(4) != Magic) return {};
        FAuthorityInputProgress Out;
        Out.Session = Get(8); Out.StreamEpoch = Get(8); Out.Frame = Get(8);
        if (!Out.Session || !Out.StreamEpoch || Out.Frame == std::numeric_limits<std::uint64_t>::max()) return {};
        return Out;
    }
};
}
