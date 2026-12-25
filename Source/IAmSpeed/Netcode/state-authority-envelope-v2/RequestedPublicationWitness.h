#pragma once

#include "StateFragmentsV2.h"

namespace Speed::Netcode::StateAuthorityV2
{
inline constexpr std::size_t PublicationWitnessBytes = 188;

// Dedicated control message, carried on the admitted owning connection.
// It identifies canonical bytes from the completed authority publication.
// Decoding this value does not authenticate the connection or the snapshot.
struct FRequestedPublicationWitness
{
    FAddress Address;
    U64 Session = 0, StreamEpoch = 0, Sequence = 0, InputJournalHash = 0;
    std::uint32_t EnvelopeBytes = 0;
    std::array<std::uint8_t, 32> Digest{};

    bool Valid() const noexcept
    {
        return Address.Valid() && Session && StreamEpoch && Sequence && InputJournalHash
            && EnvelopeBytes >= HeaderBytes && EnvelopeBytes <= MaxEnvelopeBytes
            && std::any_of(Digest.begin(), Digest.end(), [](auto Byte) { return Byte != 0; });
    }

    bool Matches(const FStreamBinding& Binding, U64 RegistryGeneration) const noexcept
    {
        return Valid() && Binding.Valid() && Session == Binding.Session && StreamEpoch == Binding.StreamEpoch
            && Binding.Matches(Address) && Address.RegistryGeneration == RegistryGeneration;
    }

    bool ConfirmsBytes(const FEnvelope& Envelope, const FTrustedSnapshot& Context, std::size_t Size,
        const std::array<std::uint8_t, 32>& BytesDigest) const noexcept
    {
        return Valid() && Address == Context.Address && Address == Envelope.Address && Sequence == Envelope.State.Sequence
            && Size == EnvelopeBytes && BytesDigest == Digest;
    }
};

inline std::optional<std::vector<std::uint8_t>> EncodePublicationWitness(const FRequestedPublicationWitness& Witness)
{
    if (!Witness.Valid()) return {};
    const auto& A = Witness.Address;
    std::vector<std::uint8_t> B;
    B.reserve(PublicationWitnessBytes);
    Wire::Put(B, 0x32575349, 4); // ISW2
    Wire::Put(B, 2, 2);
    Wire::Put(B, 0, 2);
    for (auto Value : {A.World.Id, A.World.Incarnation, A.AuthorityPeer, A.AuthorityEpoch, A.AuthorityTimelineRevision,
            A.BeforeWorldPublication, A.PublicationSerial, A.WorldStateHash, A.Frame, A.RegistryGeneration}) Wire::Put(B, Value, 8);
    B.insert(B.end(), A.StateSchema.begin(), A.StateSchema.end());
    for (auto Value : {Witness.Session, Witness.StreamEpoch, Witness.Sequence, Witness.InputJournalHash}) Wire::Put(B, Value, 8);
    Wire::Put(B, Witness.EnvelopeBytes, 4);
    B.insert(B.end(), Witness.Digest.begin(), Witness.Digest.end());
    return B;
}

inline std::optional<FRequestedPublicationWitness> DecodePublicationWitness(const std::vector<std::uint8_t>& Bytes)
{
    if (Bytes.size() != PublicationWitnessBytes) return {};
    Wire::FReader R{Bytes.data(), Bytes.size()};
    if (R.Get(4) != 0x32575349 || R.Get(2) != 2 || R.Get(2)) return {};
    FRequestedPublicationWitness Witness;
    auto& A = Witness.Address;
    A.World = {R.Get(8), R.Get(8)};
    A.AuthorityPeer = R.Get(8); A.AuthorityEpoch = R.Get(8); A.AuthorityTimelineRevision = R.Get(8);
    A.BeforeWorldPublication = R.Get(8); A.PublicationSerial = R.Get(8); A.WorldStateHash = R.Get(8);
    A.Frame = R.Get(8); A.RegistryGeneration = R.Get(8);
    for (auto& Byte : A.StateSchema) Byte = std::uint8_t(R.Get(1));
    Witness.Session = R.Get(8); Witness.StreamEpoch = R.Get(8); Witness.Sequence = R.Get(8);
    Witness.InputJournalHash = R.Get(8); Witness.EnvelopeBytes = std::uint32_t(R.Get(4));
    for (auto& Byte : Witness.Digest) Byte = std::uint8_t(R.Get(1));
    if (!R.Good || R.At != Bytes.size() || !Witness.Valid()) return {};
    return Witness;
}

// The reliable owner message carries dynamic filter predecessors for this
// publication. Roster, identities, policy and contracts remain local admissions.
struct FRequestedPublicationInputWitness
{
    std::array<U64, 4> Input{};
    std::optional<std::array<std::int16_t, ActionCount>> Before;
};

struct FRequestedPublicationControl
{
    FRequestedPublicationWitness Publication;
    std::vector<FRequestedPublicationInputWitness> Inputs;
};

inline constexpr std::size_t PublicationControlHeaderBytes = 10 + PublicationWitnessBytes;
inline constexpr std::size_t MaxPublicationControlBytes = PublicationControlHeaderBytes + C::MaxTargets * (33 + 2 * ActionCount);

inline bool ValidPublicationInputs(const std::vector<FRequestedPublicationInputWitness>& Inputs) noexcept
{
    if (Inputs.empty() || Inputs.size() > C::MaxTargets) return false;
    std::array<U64,4> Previous{};
    for (const auto& Row : Inputs)
    {
        if (Row.Input <= Previous || std::any_of(Row.Input.begin(), Row.Input.end(), [](auto Value) { return !Value; })) return false;
        Previous = Row.Input;
    }
    return true;
}

inline std::optional<std::vector<std::uint8_t>> EncodePublicationControl(const FRequestedPublicationControl& Control)
{
    const auto Witness = EncodePublicationWitness(Control.Publication);
    if (!Witness || !ValidPublicationInputs(Control.Inputs)) return {};
    std::vector<std::uint8_t> B;
    B.reserve(PublicationControlHeaderBytes + Control.Inputs.size() * (33 + 2 * ActionCount));
    Wire::Put(B, 0x32504349, 4); // ICP2
    Wire::Put(B, 2, 2);
    Wire::Put(B, 0, 2);
    B.insert(B.end(), Witness->begin(), Witness->end());
    Wire::Put(B, Control.Inputs.size(), 2);
    for (const auto& Row : Control.Inputs)
    {
        for (auto Value : Row.Input) Wire::Put(B, Value, 8);
        Wire::Put(B, Row.Before.has_value(), 1);
        if (Row.Before) for (auto Axis : *Row.Before) Wire::Put(B, std::uint16_t(Axis), 2);
    }
    return B;
}

inline std::optional<FRequestedPublicationControl> DecodePublicationControl(const std::vector<std::uint8_t>& Bytes)
{
    if (Bytes.size() < PublicationControlHeaderBytes || Bytes.size() > MaxPublicationControlBytes) return {};
    Wire::FReader R{Bytes.data(), Bytes.size()};
    if (R.Get(4) != 0x32504349 || R.Get(2) != 2 || R.Get(2)) return {};
    const std::vector<std::uint8_t> WitnessBytes(Bytes.begin() + R.At, Bytes.begin() + R.At + PublicationWitnessBytes);
    const auto Witness = DecodePublicationWitness(WitnessBytes);
    if (!Witness) return {};
    R.At += PublicationWitnessBytes;
    const auto Count = R.Get(2);
    if (!Count || Count > C::MaxTargets) return {};
    FRequestedPublicationControl Control{*Witness, {}};
    Control.Inputs.reserve(std::size_t(Count));
    for (U64 I = 0; I < Count; ++I)
    {
        FRequestedPublicationInputWitness Row;
        for (auto& Value : Row.Input) Value = R.Get(8);
        const auto Before = R.Get(1);
        if (Before > 1 || !R.Good) return {};
        if (Before)
        {
            Row.Before.emplace();
            for (auto& Axis : *Row.Before)
            {
                const auto Value = R.Get(2);
                Axis = static_cast<std::int16_t>(Value < 32768 ? int(Value) : int(Value) - 65536);
            }
        }
        Control.Inputs.push_back(std::move(Row));
    }
    if (!R.Good || R.At != Bytes.size() || !ValidPublicationInputs(Control.Inputs)) return {};
    return Control;
}
}
