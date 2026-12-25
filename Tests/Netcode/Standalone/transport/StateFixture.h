#pragma once
#include "NetStateTransport.h"
#include "CanonicalActorState.h"

namespace Speed::Netcode::StateFixture
{
inline FStateBinding Binding()
{ FStateBinding B; B.Session = 11; B.Epoch = 7; B.ServerPeer = 1; B.Schema[0] = 84; return B; }
inline FWorldState Snapshot(U64 Sequence)
{
    FWorldState S; S.Sequence = Sequence; S.Frame = 30 + Sequence; S.RegistryGeneration = Sequence;
    S.WorldPayload = {1, 2, 3, 4};
    // Synthetic values: the payload schemas belong to the host game.
    FCanonicalActorState Vehicle; Vehicle.Kinematic[0] = 123.125 + double(Sequence);
    Vehicle.Kinematic[3] = -8000; Vehicle.Kinematic[12] = 1; Vehicle.Kinematic[13] = -0.25;
    Vehicle.MechanicalSchema = 1; Vehicle.GameplaySchema = 1; Vehicle.Mechanical.assign(1800, std::uint8_t(Sequence));
    Vehicle.Gameplay = {1, 0, 4};
    auto Prop = Vehicle; Prop.Mechanical.clear(); Prop.Gameplay = {0}; Prop.Kinematic[0] = -321.5; Prop.Kinematic[3] = 4200.125;
    FCanonicalActorState Sensor; Sensor.HasBody = false; Sensor.MechanicalSchema = 1; Sensor.GameplaySchema = 1; Sensor.Gameplay = {1, 0, 42};
    S.Actors = {{10, 1, 1, 1, ELifecycle::Alive, *EncodeCanonicalActor(Vehicle)},
        {20, 1, 2, 1, ELifecycle::Alive, *EncodeCanonicalActor(Prop)},
        {30, 1, 3, 1, Sequence == 1 ? ELifecycle::Alive : ELifecycle::Destroyed,
            Sequence == 1 ? *EncodeCanonicalActor(Sensor) : std::vector<std::uint8_t>{}}};
    if (Sequence == 3) { Sensor.Gameplay = {0, 1, 99}; S.Actors.push_back({30, 2, 3, 1, ELifecycle::Alive, *EncodeCanonicalActor(Sensor)}); }
    return S;
}
inline bool ValidateActor(const FActorState& A)
{ return A.Type >= 1 && A.Type <= 3 && A.SchemaVersion == 1
    && (A.Lifecycle == ELifecycle::Destroyed || bool(DecodeCanonicalActor(A.Payload))); }
}
