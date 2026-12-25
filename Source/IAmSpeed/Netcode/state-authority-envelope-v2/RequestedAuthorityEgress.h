#pragma once

#include "StateFragmentsV2.h"
#include <thread>

namespace Speed::Netcode::StateAuthorityV2
{
// The connection owner supplies the authenticated recipient identity. It
// schedules polls and attempts; this service keeps one exact transfer alive.
class FRequestedAuthorityEgress final
{
public:
    FRequestedAuthorityEgress(FStreamBinding InBinding, U64 RegistryGeneration, U64 RecipientPeer, U64 FirstSequence)
        : Binding(std::move(InBinding)), Generation(RegistryGeneration), Recipient(RecipientPeer),
          Owner(std::this_thread::get_id()), Next(FirstSequence ? std::optional<U64>(FirstSequence) : std::nullopt) {}
    FRequestedAuthorityEgress(const FRequestedAuthorityEgress&) = delete;
    FRequestedAuthorityEgress& operator=(const FRequestedAuthorityEgress&) = delete;

    const FStreamBinding& BoundStream() const noexcept { return Binding; }
    U64 BoundRegistryGeneration() const noexcept { return Generation; }
    std::optional<U64> NextSequenceForNewTransfer() const noexcept
    { return OnOwner() && !Live ? Next : std::nullopt; }

    EResult Start(std::shared_ptr<const FValidatedOriginSnapshot> Origin)
    {
        if (!OnOwner() || !Origin || !Binding.Valid() || !Generation || !Recipient) return EResult::Invalid;
        const auto& Address = Origin->Source().Address;
        const auto Sequence = Origin->Source().State.Sequence;
        if (!Binding.Matches(Address) || Address.RegistryGeneration != Generation) return EResult::WrongStream;
        if (!Next) return EResult::Exhausted;
        if (Sequence < *Next) return EResult::Stale;
        if (Sequence > *Next) return EResult::TooFar;
        if (Live) return EResult::Full;
        if (LastAck && (Address.PublicationSerial <= LastAck->Address.PublicationSerial || Address.Frame < LastAck->Address.Frame))
            return EResult::Stale;

        const auto& Bytes = Origin->CanonicalBytes();
        static_assert((MaxEnvelopeBytes + ChunkBytes - 1) / ChunkBytes <= std::numeric_limits<std::uint16_t>::max());
        if (Bytes.size() < HeaderBytes || Bytes.size() > MaxEnvelopeBytes) return EResult::Invalid;
        FFragment Metadata{Address, Binding.Session, Binding.StreamEpoch, Sequence, std::uint32_t(Bytes.size()),
            StateCrc(Bytes), 0, std::uint16_t((Bytes.size() + ChunkBytes - 1) / ChunkBytes), true, {}};
        Live.emplace(FLiveTransfer{std::move(Origin), std::move(Metadata)});
        return EResult::Accepted;
    }

    // Visit each fragment before looping, so a dropped fragment can arrive on
    // a later pass without retransmitting the whole transfer in a single tick.
    std::optional<FFragment> PollFragment()
    {
        if (!OnOwner() || !Live) return {};
        const auto& Bytes = Live->Origin->CanonicalBytes();
        FFragment Fragment = Live->Metadata;
        Fragment.Ack = false;
        Fragment.Index = Live->Index;
        const auto Begin = std::size_t(Fragment.Index) * ChunkBytes;
        const auto End = std::min(Begin + ChunkBytes, Bytes.size());
        Fragment.Bytes.assign(Bytes.begin() + Begin, Bytes.begin() + End);
        if (++Live->Index == Fragment.Count)
        {
            Live->Index = 0;
            Live->PolledFullCycle = true;
        }
        return Fragment;
    }

    EResult Acknowledge(U64 TrustedRecipient, const FFragment& Ack)
    {
        if (!OnOwner() || !ValidFragment(Ack) || !Ack.Ack) return EResult::Invalid;
        if (!Recipient || TrustedRecipient != Recipient) return EResult::WrongPeer;
        if (Ack.Session != Binding.Session || Ack.StreamEpoch != Binding.StreamEpoch
            || !Binding.Matches(Ack.Address) || Ack.Address.RegistryGeneration != Generation) return EResult::WrongStream;
        if (LastAck && SameTransfer(Ack, *LastAck)) return EResult::Duplicate;
        if (!Live) return EResult::Missing;
        if (!SameTransfer(Ack, Live->Metadata)) return EResult::Conflict;
        if (!Live->PolledFullCycle) return EResult::TooFar;

        LastAck = std::move(Live->Metadata);
        Next = Ack.Sequence == std::numeric_limits<U64>::max() ? std::nullopt : std::optional<U64>(Ack.Sequence + 1);
        Live.reset();
        return EResult::Accepted;
    }

private:
    struct FLiveTransfer
    {
        std::shared_ptr<const FValidatedOriginSnapshot> Origin;
        FFragment Metadata;
        std::uint16_t Index = 0;
        bool PolledFullCycle = false;
    };
    bool OnOwner() const noexcept { return std::this_thread::get_id() == Owner; }
    const FStreamBinding Binding;
    const U64 Generation, Recipient;
    const std::thread::id Owner;
    std::optional<U64> Next;
    std::optional<FLiveTransfer> Live;
    std::optional<FFragment> LastAck;
};
// A reassembly ACK grants transport credit only. It reports no local restore,
// replay or simulation publication on the receiving client.
}
