#pragma once

#include "RequestedAuthorityWindow.h"
#include <atomic>
#include <thread>

namespace Speed::Netcode::StateAuthorityV2
{
// Created by the authenticated connection owner for one accepted stream.
// That owner reassembles fragments and supplies independent publication proof.
// The canonical worker alone selects and commits from the output window.
class FRequestedAuthorityIngress final
{
public:
    FRequestedAuthorityIngress(FStreamBinding InBinding, U64 RegistryGeneration, U64 FirstSequence)
        : Binding(std::move(InBinding)), Generation(RegistryGeneration), Receiver(Binding, FirstSequence),
          Window(Binding, Generation), IngressOwner(std::this_thread::get_id()) {}

    EResult Receive(U64 TrustedSender, const FFragment& Fragment)
    {
        if (!OnIngressOwner() || !IsOpen() || !Generation || !Binding.Valid() || !ValidFragment(Fragment) || Fragment.Ack) return EResult::Invalid;
        if (TrustedSender != Binding.AuthorityPeer) return EResult::WrongPeer;
        if (Fragment.Session != Binding.Session || Fragment.StreamEpoch != Binding.StreamEpoch
            || !Binding.Matches(Fragment.Address) || Fragment.Address.RegistryGeneration != Generation)
            return EResult::WrongStream;
        // The last transfer can still be retransmitted for its transport ACK.
        // A later sequence waits while the single verified slot has backpressure.
        if (Pending && Fragment.Sequence != Pending->Snapshot()->Source().State.Sequence) return EResult::Full;
        return Receiver.Receive(TrustedSender, Fragment);
    }

    std::optional<FAddress> PendingVerificationAddress() const noexcept
    { return OnIngressOwner() && IsOpen() ? Receiver.PendingVerificationAddress() : std::nullopt; }

    std::optional<FFragment> Acknowledgement() const
    { return OnIngressOwner() && IsOpen() ? Receiver.Acknowledgement() : std::nullopt; }

    EResult VerifyPending(const FTrustedSnapshot& Context, const IFullSnapshotEvidence& Evidence)
    {
        if (!OnIngressOwner() || !IsOpen()) return EResult::Invalid;
        if (Pending) return EResult::Full;
        const auto Address = Receiver.PendingVerificationAddress();
        if (!Address) return EResult::Missing;
        // An unrelated ledger receipt cannot consume the transfer that is waiting.
        if (!(*Address == Context.Address)) return EResult::WrongStream;
        Pending = Receiver.TakeVerified(Context, Evidence);
        return Pending ? FlushVerified() : EResult::Invalid;
    }

    EResult FlushVerified()
    {
        if (!OnIngressOwner() || !IsOpen()) return EResult::Invalid;
        if (!Pending) return EResult::Missing;
        const auto Result = Window.EnqueueVerified(*Pending);
        if (Result != EResult::Full) Pending.reset();
        return Result;
    }

    bool IsOpen() const noexcept { return Open.load(std::memory_order_acquire); }

    // The connection owner publishes closure before retiring its handles.
    // The worker never holds this lock while preparing or stepping a replay.
    bool Close()
    {
        if (!OnIngressOwner()) return false;
        std::lock_guard<std::mutex> Lock(PublicationGate);
        return Open.exchange(false, std::memory_order_acq_rel);
    }

    template <class FCommit>
    bool TryCommitWhileOpen(FCommit&& Commit)
    {
        if (OnIngressOwner()) return false;
        std::lock_guard<std::mutex> Lock(PublicationGate);
        return IsOpen() && std::forward<FCommit>(Commit)();
    }

    // Keep this service live until both owners have stopped using it.
    const FStreamBinding& BoundStream() const noexcept { return Binding; }
    U64 BoundRegistryGeneration() const noexcept { return Generation; }
    FRequestedAuthorityWindow& WorkerWindow() noexcept { return Window; }

private:
    bool OnIngressOwner() const noexcept { return std::this_thread::get_id() == IngressOwner; }
    const FStreamBinding Binding;
    const U64 Generation;
    FReceiver Receiver;
    FRequestedAuthorityWindow Window;
    const std::thread::id IngressOwner;
    std::optional<FVerifiedStateTransfer> Pending;
    std::atomic<bool> Open{true};
    std::mutex PublicationGate;
};
}
