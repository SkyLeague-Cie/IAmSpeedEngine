#pragma once

#include "StateFragmentsV2.h"
#include <mutex>

namespace Speed::Netcode::StateAuthorityV2
{
// This window belongs to one worker and one immutable stream/registry. Each
// entry owns complete validated authority bytes. An incoming ACK or a failed
// local preparation never advances the applied publication floor.
class FRequestedAuthorityWindow final
{
public:
    static constexpr std::size_t Capacity = 8;

    FRequestedAuthorityWindow(FStreamBinding InBinding, U64 InRegistryGeneration)
        : Binding(std::move(InBinding)), RegistryGeneration(InRegistryGeneration) {}
    FRequestedAuthorityWindow(const FRequestedAuthorityWindow&) = delete;
    FRequestedAuthorityWindow& operator=(const FRequestedAuthorityWindow&) = delete;

    EResult Offer(const FVerifiedStateTransfer& Transfer)
    {
        if (Committing) return EResult::TooFar;
        const auto Admission = ValidateTransfer(Transfer);
        return Admission == EResult::Accepted ? OfferOrigin(Transfer.Snapshot()) : Admission;
    }

    // Read on the owner lane, where TryCommit advances this floor.
    U64 LastAppliedPublication() const noexcept { return Applied ? Applied->PublicationSerial : 0; }

    // The ingress owner submits only validated, immutable snapshots. A full
    // queue leaves the transfer with that owner for retry at the next cutoff.
    EResult EnqueueVerified(const FVerifiedStateTransfer& Transfer)
    {
        const auto Admission = ValidateTransfer(Transfer);
        if (Admission != EResult::Accepted) return Admission;
        std::lock_guard<std::mutex> Lock(IngressMutex);
        const auto& Origin = Transfer.Snapshot();
        if (IngressCount)
        {
            const auto Order = CheckOrder(Origin, Ingress[IngressCount - 1]);
            if (Order != EResult::Accepted) return Order;
        }
        if (IngressCount == Capacity) return EResult::Full;
        Ingress[IngressCount++] = Origin;
        return EResult::Accepted;
    }

    // The canonical owner transfers one bounded batch per frozen frame.
    // Ingress during either selection or correction belongs to the next frame.
    bool DrainIngressAtCutoff(U64 NextFrame)
    {
        if (Committing) return false;
        if (LastIngressCutoff && NextFrame <= *LastIngressCutoff)
            return NextFrame == *LastIngressCutoff;

        std::array<std::shared_ptr<const FValidatedOriginSnapshot>, Capacity> Batch{};
        std::size_t BatchCount = 0;
        {
            std::lock_guard<std::mutex> Lock(IngressMutex);
            LastIngressCutoff = NextFrame;
            BatchCount = IngressCount;
            IngressCount = 0;
            Batch.swap(Ingress);
        }
        for (std::size_t I = 0; I < BatchCount; ++I)
            OfferOrigin(Batch[I]);
        return true;
    }

    std::shared_ptr<const FValidatedOriginSnapshot> LatestEligible(U64 OldestRetained, U64 LiveNext,
        std::optional<U64> BeforePublication = {}) const noexcept
    {
        for (auto Index = Count; Index > 0; --Index)
        {
            const auto& Entry = Entries[Index - 1];
            const auto& Address = Entry->Source().Address;
            if (Address.Frame < OldestRetained) break;
            if (Address.Frame < LiveNext && (!BeforePublication || Address.PublicationSerial < *BeforePublication))
                return Entry;
        }
        return {};
    }

    // Keep the selected object in the window through the worker's transaction.
    // Reject reentrant changes until it has reported a successful commit.
    template <class FCommit>
    bool TryCommit(std::shared_ptr<const FValidatedOriginSnapshot> Origin, FCommit&& Commit)
    {
        if (Committing || !Origin) return false;
        const auto End = Entries.begin() + Count;
        const auto Chosen = std::find(Entries.begin(), End, Origin);
        if (Chosen == End) return false;
        struct FCommitScope
        {
            bool& Active;
            ~FCommitScope() { Active = false; }
        } Scope{Committing};
        Committing = true;
        if (!std::forward<FCommit>(Commit)(Origin)) return false;
        Applied = Origin->Source().Address;
        const auto NewEnd = std::move(Chosen + 1, End, Entries.begin());
        std::fill(NewEnd, End, nullptr);
        Count = static_cast<std::size_t>(NewEnd - Entries.begin());
        return true;
    }

    // This callback may refuse only before making any change. An older
    // equivalent anchor can then advance the floor without losing the newer
    // correction. Never use this scan for a replay that can partially mutate.
    template <class FCommit>
    bool TryCommitLatestEquivalent(U64 OldestRetained, U64 LiveNext, FCommit&& Commit)
    {
        if (Committing) return false;
        std::optional<U64> Before;
        while (auto Candidate = LatestEligible(OldestRetained, LiveNext, Before))
        {
            Before = Candidate->Source().Address.PublicationSerial;
            if (TryCommit(std::move(Candidate), Commit)) return true;
        }
        return false;
    }

private:
    EResult ValidateTransfer(const FVerifiedStateTransfer& Transfer) const
    {
        const auto& Origin = Transfer.Snapshot();
        if (!Origin || !Binding.Valid() || !RegistryGeneration) return EResult::Invalid;
        if (!(Transfer.Stream() == Binding) || Origin->Source().Address.RegistryGeneration != RegistryGeneration)
            return EResult::WrongStream;
        return EResult::Accepted;
    }

    static EResult CheckOrder(const std::shared_ptr<const FValidatedOriginSnapshot>& Origin,
        const std::shared_ptr<const FValidatedOriginSnapshot>& Previous)
    {
        const auto& Address = Origin->Source().Address;
        const auto& Tail = Previous->Source().Address;
        if (Address.PublicationSerial < Tail.PublicationSerial) return EResult::Stale;
        if (Address.PublicationSerial == Tail.PublicationSerial)
            return Origin->CanonicalBytes() == Previous->CanonicalBytes() ? EResult::Duplicate : EResult::Conflict;
        return Address.Frame < Tail.Frame ? EResult::Conflict : EResult::Accepted;
    }

    EResult OfferOrigin(const std::shared_ptr<const FValidatedOriginSnapshot>& Origin)
    {
        const auto& Address = Origin->Source().Address;
        if (Applied && Address.PublicationSerial <= Applied->PublicationSerial) return EResult::Stale;
        if (Count)
        {
            const auto& Previous = Entries[Count - 1];
            const auto Order = CheckOrder(Origin, Previous);
            if (Order != EResult::Accepted) return Order;
        }
        else if (Applied && Address.Frame < Applied->Frame) return EResult::Conflict;
        if (Count == Capacity)
        {
            std::move(Entries.begin() + 1, Entries.end(), Entries.begin());
            --Count;
        }
        Entries[Count++] = Origin;
        return EResult::Accepted;
    }

    const FStreamBinding Binding;
    const U64 RegistryGeneration;
    std::mutex IngressMutex;
    std::array<std::shared_ptr<const FValidatedOriginSnapshot>, Capacity> Ingress{};
    std::size_t IngressCount = 0;
    std::optional<U64> LastIngressCutoff;
    std::optional<FAddress> Applied;
    std::array<std::shared_ptr<const FValidatedOriginSnapshot>, Capacity> Entries{};
    std::size_t Count = 0;
    bool Committing = false;
};
}
