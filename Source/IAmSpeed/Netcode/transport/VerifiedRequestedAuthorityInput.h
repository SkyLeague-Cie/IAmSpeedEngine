#pragma once

#include "NetInputTransport.h"

namespace Speed::Netcode
{
namespace Consumed { class FPublishedRequestedInput; }
namespace StateAuthorityV2 { class FValidatedOriginSnapshot; }

// Carries the authority's original request and packet sequence. Only a
// validated publication can mint this value. It grants no world restore.
class FVerifiedRequestedAuthorityInput final
{
public:
    const FPacket& Original() const noexcept { return Packet; }
    U64 AuthorityPeer() const noexcept { return Peer; }

private:
    friend class Consumed::FPublishedRequestedInput;
    friend class StateAuthorityV2::FValidatedOriginSnapshot;
    FVerifiedRequestedAuthorityInput(FPacket Input, U64 Authority)
        : Packet(std::move(Input)), Peer(Authority) {}
    const FPacket Packet;
    const U64 Peer;
};
}
