#pragma once
#include "../transport/CanonicalActorState.h"
#include "../transport/NetStateTransport.h"

// Authored values, not a physics state. The payload schemas belong to the host
// game, so these bytes only have to travel unchanged.
namespace Speed::Netcode::WorldFixture
{
enum EActorType : std::uint32_t { Vehicle = 1, Prop = 2, Sensor = 3 };

inline std::vector<std::uint8_t> Payload(std::size_t Size, U64 Actor, U64 Sequence)
{
    std::vector<std::uint8_t> Bytes(Size);
    for (std::size_t I = 0; I < Size; ++I) Bytes[I] = std::uint8_t(Actor + 31 * Sequence + 7 * I);
    return Bytes;
}

inline FWorldState Snapshot(U64 Sequence)
{
    FWorldState S; S.Sequence = Sequence; S.Frame = 37 + Sequence; S.RegistryGeneration = 9;
    S.WorldPayload.assign(1001, 0x5a); // deliberately spans more than one fragment
    for (const U64 Id : {100, 200})
    {
        FCanonicalActorState A;
        A.Kinematic[0] = double(Id) + double(Sequence); A.Kinematic[3] = -0.0; A.Kinematic[12] = 1;
        A.MechanicalSchema = std::uint32_t(Id + 1); A.GameplaySchema = std::uint32_t(Id + 2);
        A.Mechanical = Payload(Id == 100 ? 480 : 128, Id, Sequence);
        A.Gameplay = Payload(Id == 100 ? 96 : 64, Id + 1, Sequence);
        S.Actors.push_back({Id, 1, std::uint32_t(Id == 100 ? Vehicle : Prop), 1, ELifecycle::Alive, *EncodeCanonicalActor(A)});
    }
    FCanonicalActorState Trigger; Trigger.HasBody = false;
    Trigger.MechanicalSchema = Trigger.GameplaySchema = 301;
    Trigger.Mechanical = Trigger.Gameplay = {42, 0, 255, 255};
    S.Actors.push_back({300, 1, Sensor, 1, ELifecycle::Alive, *EncodeCanonicalActor(Trigger)});
    return S;
}
}
