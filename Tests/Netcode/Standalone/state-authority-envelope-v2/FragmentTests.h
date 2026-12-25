#pragma once
#include "StateFragmentsV2.h"
#include "RequestedAuthorityWindow.h"
#include "RequestedAuthorityIngress.h"
#include "RequestedAuthorityEgress.h"
#include "RequestedPublicationWitness.h"
#include <thread>
static S::FStreamBinding Stream(const FFixture& F)
{
    S::FStreamBinding B;B.Session=19;B.StreamEpoch=4;const auto& A=F.Envelope.Address;
    B.World=A.World;B.AuthorityPeer=A.AuthorityPeer;B.AuthorityEpoch=A.AuthorityEpoch;
    B.AuthorityTimelineRevision=A.AuthorityTimelineRevision;B.StateSchema=A.StateSchema;return B;
}
static S::FFragment PacketCopy(const S::FFragment& F)
{
    const auto B=S::EncodeFragmentV2(F);CHECK(B && B->size()<=S::FragmentHeaderBytes+S::ChunkBytes);
    auto P=S::DecodeFragmentV2(*B);CHECK(P);return *P;
}
static void FragmentOwnerRemoteAndContradictoryDuplicates()
{
    FFixture F;const auto Binding=Stream(F);const auto Parts=S::Fragment(F.Envelope,Binding);CHECK(Parts && Parts->size()==3);
    S::FReceiver Owner(Binding,1),Remote(Binding,1);
    CHECK(Owner.Receive(999,Parts->front())==N::EResult::WrongPeer);
    auto Bad=Parts->front();++Bad.Address.World.Incarnation;CHECK(Owner.Receive(20,Bad)==N::EResult::WrongStream);
    Bad=Parts->front();++Bad.Address.AuthorityTimelineRevision;CHECK(Owner.Receive(20,Bad)==N::EResult::WrongStream);
    Bad=Parts->front();++Bad.StreamEpoch;CHECK(Owner.Receive(20,Bad)==N::EResult::WrongStream);
    Bad=Parts->front();++Bad.Sequence;CHECK(Owner.Receive(20,Bad)==N::EResult::TooFar);
    for(auto* R:{&Owner,&Remote})
    {
        CHECK(R->Receive(20,PacketCopy((*Parts)[2]))==N::EResult::Accepted);
        Bad=(*Parts)[0];++Bad.Address.Frame;CHECK(R->Receive(20,Bad)==N::EResult::Conflict);
        CHECK(R->Receive(20,PacketCopy((*Parts)[0]))==N::EResult::Accepted);
        CHECK(R->Receive(20,PacketCopy((*Parts)[0]))==N::EResult::Duplicate);
        CHECK(!R->TakeReady() && !R->Acknowledgement());
        CHECK(R->Receive(20,PacketCopy((*Parts)[1]))==N::EResult::Accepted);
        auto Ready=R->TakeReady();CHECK(Ready && S::Encode(*Ready)==F.Ledger.Exact);
        S::IFullSnapshotEvidence Default;CHECK(!S::Accept(20,*Ready,F.Trusted,Default));
        const auto Accepted=S::Accept(20,*Ready,F.Trusted,F.Ledger);CHECK(Accepted && Accepted->CanonicalBytes()==F.Ledger.Exact);
        const auto Ack=R->Acknowledgement();CHECK(Ack && PacketCopy(*Ack).Ack);
        CHECK(R->Receive(20,PacketCopy((*Parts)[1]))==N::EResult::Duplicate);CHECK(!R->TakeReady());
        Bad=(*Parts)[1];Bad.Bytes[0]^=1;CHECK(R->Receive(20,Bad)==N::EResult::Conflict);CHECK(!R->TakeReady());
        Bad=(*Parts)[1];++Bad.Address.PublicationSerial;CHECK(R->Receive(20,Bad)==N::EResult::Conflict);
        CHECK(R->Receive(20,*Ack)==N::EResult::Invalid);
    }
    const auto Bytes=S::EncodeFragmentV2(Parts->front());CHECK(Bytes);
    for(std::size_t N=0;N<Bytes->size();++N)CHECK(!S::DecodeFragmentV2(std::vector<std::uint8_t>(Bytes->begin(),Bytes->begin()+N)));
    auto Wire=*Bytes;Wire[4]=1;CHECK(!S::DecodeFragmentV2(Wire));
    Wire=*Bytes;Wire[6]=2;CHECK(!S::DecodeFragmentV2(Wire));
    Wire=*Bytes;Wire[7]=1;CHECK(!S::DecodeFragmentV2(Wire));
    Wire=*Bytes;for(std::size_t I=144;I<148;++I)Wire[I]=255;CHECK(!S::DecodeFragmentV2(Wire));
    Wire=*Bytes;Wire[154]=0;Wire[155]=0;CHECK(!S::DecodeFragmentV2(Wire));
    Wire=*Bytes;Wire.push_back(0);CHECK(!S::DecodeFragmentV2(Wire));
    // A corrupt complete attempt is discarded without advancing transport.
    S::FReceiver Corrupt(Binding,1);auto CorruptParts=*Parts;CorruptParts[1].Bytes[0]^=1;
    for(const auto& P:CorruptParts)
    {
        const auto Result=Corrupt.Receive(20,P);
        CHECK(Result==(P.Index==2?N::EResult::Invalid:N::EResult::Accepted));
    }
    CHECK(!Corrupt.TakeReady() && !Corrupt.Acknowledgement());
    for(const auto& P:*Parts)CHECK(Corrupt.Receive(20,P)==N::EResult::Accepted);
    CHECK(Corrupt.TakeReady() && Corrupt.Acknowledgement());
    // A coherent CRC still cannot substitute packet headers for body identity.
    S::FReceiver Header(Binding,1);auto HeaderParts=*Parts;for(auto& P:HeaderParts)++P.Address.Frame;
    for(const auto& P:HeaderParts)
    {const auto Result=Header.Receive(20,P);CHECK(Result==(P.Index==2?N::EResult::Invalid:N::EResult::Accepted));}
    CHECK(!Header.TakeReady() && !Header.Acknowledgement());
}
static void FragmentNoSequenceWrap()
{
    FFixture F;const auto Binding=Stream(F);F.Envelope.State.Sequence=std::numeric_limits<N::U64>::max();
    const auto Parts=S::Fragment(F.Envelope,Binding);CHECK(Parts);
    S::FReceiver R(Binding,std::numeric_limits<N::U64>::max());
    for(const auto& P:*Parts)CHECK(R.Receive(20,P)==N::EResult::Accepted);
    CHECK(R.TakeReady() && R.Acknowledgement());CHECK(R.Receive(20,Parts->front())==N::EResult::Duplicate);
    auto P=Parts->front();P.Sequence=1;CHECK(R.Receive(20,P)==N::EResult::Exhausted);
}
static void FragmentAllocationRetry()
{
    FFixture F;const auto Binding=Stream(F);const auto Parts=S::Fragment(F.Envelope,Binding);CHECK(Parts);
    for(bool FinalChunk:{false,true})
    {
        S::FReceiver Probe(Binding,1);
        if(FinalChunk){CHECK(Probe.Receive(20,(*Parts)[0])==N::EResult::Accepted);CHECK(Probe.Receive(20,(*Parts)[1])==N::EResult::Accepted);}
        const auto Index=FinalChunk?2U:0U;const auto Start=Allocations;CHECK(Probe.Receive(20,(*Parts)[Index])==N::EResult::Accepted);
        const auto Count=Allocations-Start;CHECK(Count>0);
        for(std::size_t Budget=1;Budget<=Count;++Budget)
        {
            S::FReceiver R(Binding,1);
            if(FinalChunk){CHECK(R.Receive(20,(*Parts)[0])==N::EResult::Accepted);CHECK(R.Receive(20,(*Parts)[1])==N::EResult::Accepted);}
            bool Threw=false;FailAt=Allocations+Budget;
            try{(void)R.Receive(20,(*Parts)[Index]);}catch(const std::bad_alloc&){Threw=true;}
            FailAt=0;CHECK(Threw);CHECK(!R.TakeReady() && !R.Acknowledgement());
            // Exact retry works even when the failed attempt had already
            // retained the final chunk but had not produced a completed ACK.
            CHECK(R.Receive(20,(*Parts)[Index])==N::EResult::Accepted);
            if(!FinalChunk){CHECK(R.Receive(20,(*Parts)[1])==N::EResult::Accepted);CHECK(R.Receive(20,(*Parts)[2])==N::EResult::Accepted);}
            auto Ready=R.TakeReady();CHECK(Ready && S::Encode(*Ready)==F.Ledger.Exact && R.Acknowledgement());
        }
        std::printf("FRAGMENT_ALLOCATIONS phase%s positions%zu; exact retry preserves no partial publication\n",FinalChunk?"last":"first",Count);
    }
}
static void FragmentProgressionAndRetainedOrigin()
{
    FFixture F;const auto Binding=Stream(F);S::FReceiver Owner(Binding,1),Remote(Binding,1);
    for(N::U64 Sequence=1;Sequence<=3;++Sequence)
    {
        if(Sequence>1)
        {
            F.Envelope.State=N::WorldFixture::Snapshot(Sequence);
            F.Envelope.Address.Frame=F.Envelope.State.Frame;
            ++F.Envelope.Address.BeforeWorldPublication;++F.Envelope.Address.PublicationSerial;++F.Envelope.Address.WorldStateHash;
            auto& Context=F.Trusted.Inputs[0];Context.Frame=F.Envelope.Address.Frame;
            Context.BeforeWorldPublication=F.Envelope.Address.BeforeWorldPublication;Context.Processing.Before=F.Envelope.Decisions[0].Applied;
            auto Request=F.Envelope.Decisions[0].Original;Request.Frame=Context.Frame;++Request.Sequence;++Request.Input.SourceSequence;
            auto D=C::Propose(Request,Context);CHECK(D);
            D->Stage=C::EStage::Published;const auto& A=F.Envelope.Address;
            D->Publication={A.AuthorityPeer,A.AuthorityEpoch,A.PublicationSerial,A.WorldStateHash};F.Envelope.Decisions[0]=std::move(*D);
            F.Trusted.Address=A;F.Ledger.Exact=*S::Encode(F.Envelope);
            // Component fields are authored source fixtures regenerated for
            // this frame; this is not a native physical continuity proof.
        }
        const auto Parts=S::Fragment(F.Envelope,Binding);CHECK(Parts);
        for(auto* R:{&Owner,&Remote})
        {
            for(const auto& P:*Parts)CHECK(R->Receive(20,PacketCopy(P))==N::EResult::Accepted);
            auto Ready=R->TakeReady();CHECK(Ready);
            const auto Accepted=S::Accept(20,*Ready,F.Trusted,F.Ledger);CHECK(Accepted);
            CHECK(Accepted->Source().Decisions[0].Applied[0]==64+10*Sequence);
        }
    }
    std::printf("FRAGMENT_SOURCE_OWNER_REMOTE snapshots3; inputRequested255 applied74/84/94; world bodies and origin evidence authored SYNTHETIC; no native restore or local completion\n");
}

static void VerifiedIngressWaitsForProofAndWorkerDrain()
{
    FFixture F;
    const auto Binding=Stream(F);
    const auto Generation=F.Envelope.Address.RegistryGeneration;
    S::FRequestedAuthorityIngress Ingress(Binding,Generation,1);
    const auto Build=[&](N::U64 Sequence)
    {
        F.Envelope.Decisions.clear();
        F.Trusted.Inputs.clear();
        F.Envelope.State.Sequence=Sequence;
        F.Envelope.State.Frame=F.Envelope.Address.Frame=100+Sequence;
        F.Envelope.Address.PublicationSerial=20+Sequence;
        F.Envelope.Address.BeforeWorldPublication=19+Sequence;
        F.Trusted.Address=F.Envelope.Address;
        F.Ledger.Exact=*S::Encode(F.Envelope);
        auto Parts=S::Fragment(F.Envelope,Binding);
        CHECK(Parts);
        return *Parts;
    };
    const auto Feed=[&](const auto& Parts)
    {
        for(const auto& Part:Parts)CHECK(Ingress.Receive(Binding.AuthorityPeer,PacketCopy(Part))==N::EResult::Accepted);
    };

    const auto First=Build(1);
    auto WrongRegistry=First.front();
    ++WrongRegistry.Address.RegistryGeneration;
    CHECK(Ingress.Receive(Binding.AuthorityPeer,WrongRegistry)==N::EResult::WrongStream);
    CHECK(Ingress.Receive(Binding.AuthorityPeer+1,First.front())==N::EResult::WrongPeer);
    CHECK(Ingress.VerifyPending(F.Trusted,F.Ledger)==N::EResult::Missing);
    Feed(First);
    CHECK(Ingress.Acknowledgement()&&Ingress.Acknowledgement()->Ack);
    CHECK(!Ingress.WorkerWindow().LatestEligible(0,200));
    auto Other=F.Trusted; ++Other.Address.Frame;
    CHECK(Ingress.VerifyPending(Other,F.Ledger)==N::EResult::WrongStream);
    CHECK(Ingress.PendingVerificationAddress()==std::optional<S::FAddress>(F.Trusted.Address));
    N::EResult Foreign=N::EResult::Accepted;
    std::thread NonOwner([&]{ Foreign=Ingress.VerifyPending(F.Trusted,F.Ledger); });
    NonOwner.join();
    CHECK(Foreign==N::EResult::Invalid);
    CHECK(Ingress.VerifyPending(F.Trusted,F.Ledger)==N::EResult::Accepted);
    CHECK(!Ingress.WorkerWindow().LatestEligible(0,200));
    for (N::U64 Sequence=2;Sequence<=S::FRequestedAuthorityWindow::Capacity;++Sequence)
    {
        Feed(Build(Sequence));
        CHECK(Ingress.VerifyPending(F.Trusted,F.Ledger)==N::EResult::Accepted);
    }
    const auto Overflow=Build(S::FRequestedAuthorityWindow::Capacity+1);
    Feed(Overflow);
    CHECK(Ingress.VerifyPending(F.Trusted,F.Ledger)==N::EResult::Full);
    CHECK(!Ingress.PendingVerificationAddress()&&Ingress.FlushVerified()==N::EResult::Full);
    CHECK(Ingress.Receive(Binding.AuthorityPeer,Overflow.front())==N::EResult::Duplicate);
    const auto Later=Build(S::FRequestedAuthorityWindow::Capacity+2);
    CHECK(Ingress.Receive(Binding.AuthorityPeer,Later.front())==N::EResult::Full);

    std::thread Cutoff([&]{ CHECK(Ingress.WorkerWindow().DrainIngressAtCutoff(200)); });
    Cutoff.join();
    CHECK(Ingress.FlushVerified()==N::EResult::Accepted);
    CHECK(Ingress.FlushVerified()==N::EResult::Missing);
    CHECK(Ingress.WorkerWindow().DrainIngressAtCutoff(200));
    CHECK(Ingress.WorkerWindow().LatestEligible(0,200)->Source().State.Sequence==S::FRequestedAuthorityWindow::Capacity);
    CHECK(Ingress.WorkerWindow().DrainIngressAtCutoff(201));
    CHECK(Ingress.WorkerWindow().LatestEligible(0,201)->Source().State.Sequence==S::FRequestedAuthorityWindow::Capacity+1);

    Feed(Later);
    S::IFullSnapshotEvidence Unproven;
    CHECK(Ingress.VerifyPending(F.Trusted,Unproven)==N::EResult::Invalid);
    CHECK(Ingress.FlushVerified()==N::EResult::Missing);
    CHECK(Ingress.WorkerWindow().DrainIngressAtCutoff(202));
    CHECK(Ingress.WorkerWindow().LatestEligible(0,202)->Source().State.Sequence==S::FRequestedAuthorityWindow::Capacity+1);
}

static void EgressRetainsExactAuthorityUntilOwningRecipientAck()
{
    FFixture F;
    const auto Binding=Stream(F);
    const auto Generation=F.Envelope.Address.RegistryGeneration;
    constexpr N::U64 Client=87;
    S::FRequestedAuthorityEgress Egress(Binding,Generation,Client,1);
    S::FReceiver Receiver(Binding,1);
    const auto Origin=S::Accept(Binding.AuthorityPeer,F.Envelope,F.Trusted,F.Ledger);
    S::IFullSnapshotEvidence Unproven;
    CHECK(Egress.Start(S::Accept(Binding.AuthorityPeer,F.Envelope,F.Trusted,Unproven))==N::EResult::Invalid);
    S::FRequestedAuthorityEgress WrongGeneration(Binding,Generation+1,Client,1);
    CHECK(WrongGeneration.Start(Origin)==N::EResult::WrongStream);
    CHECK(!Egress.PollFragment()&&Egress.Start(Origin)==N::EResult::Accepted);
    CHECK(Egress.Start(Origin)==N::EResult::Full);
    bool ForeignPolled=true;
    std::thread Foreign([&]{ ForeignPolled=Egress.PollFragment().has_value(); });
    Foreign.join();
    CHECK(!ForeignPolled);

    const auto First=Egress.PollFragment();
    CHECK(First&&First->Count==3&&First->Index==0);
    auto GuessedAck=*First;
    GuessedAck.Ack=true;
    GuessedAck.Bytes.clear();
    CHECK(Egress.Acknowledge(Client,GuessedAck)==N::EResult::TooFar);
    CHECK(Receiver.Receive(Binding.AuthorityPeer,PacketCopy(*First))==N::EResult::Accepted);
    const auto Lost=Egress.PollFragment();
    const auto Third=Egress.PollFragment();
    CHECK(Lost&&Lost->Index==1&&Third&&Third->Index==2);
    CHECK(Receiver.Receive(Binding.AuthorityPeer,PacketCopy(*Third))==N::EResult::Accepted);
    CHECK(!Receiver.Acknowledgement());
    const auto FirstAgain=Egress.PollFragment();
    const auto Recovered=Egress.PollFragment();
    CHECK(FirstAgain&&S::EncodeFragmentV2(*FirstAgain)==S::EncodeFragmentV2(*First));
    CHECK(Recovered&&S::EncodeFragmentV2(*Recovered)==S::EncodeFragmentV2(*Lost));
    CHECK(Receiver.Receive(Binding.AuthorityPeer,PacketCopy(*Recovered))==N::EResult::Accepted);
    const auto Ack=Receiver.Acknowledgement();
    CHECK(Ack&&Egress.Acknowledge(Client+1,PacketCopy(*Ack))==N::EResult::WrongPeer);
    auto Wrong=*Ack;
    ++Wrong.StreamEpoch;
    CHECK(Egress.Acknowledge(Client,Wrong)==N::EResult::WrongStream);
    Wrong=*Ack;
    ++Wrong.Crc;
    CHECK(Egress.Acknowledge(Client,Wrong)==N::EResult::Conflict);
    CHECK(Egress.Acknowledge(Client,PacketCopy(*Ack))==N::EResult::Accepted);
    CHECK(Egress.Acknowledge(Client,PacketCopy(*Ack))==N::EResult::Duplicate);
    CHECK(!Egress.PollFragment()&&Egress.Start(Origin)==N::EResult::Stale);
    const auto Verified=Receiver.TakeVerified(F.Trusted,F.Ledger);
    CHECK(Verified&&Verified->Snapshot()->CanonicalBytes()==Origin->CanonicalBytes());

    F.Envelope.State.Sequence=2;
    F.Ledger.Exact=*S::Encode(F.Envelope);
    CHECK(Egress.Start(S::Accept(Binding.AuthorityPeer,F.Envelope,F.Trusted,F.Ledger))==N::EResult::Stale);
    ++F.Envelope.Address.PublicationSerial;
    for (auto& Decision : F.Envelope.Decisions) Decision.Publication.Serial=F.Envelope.Address.PublicationSerial;
    F.Trusted.Address=F.Envelope.Address;
    F.Ledger.Exact=*S::Encode(F.Envelope);
    CHECK(Egress.Start(S::Accept(Binding.AuthorityPeer,F.Envelope,F.Trusted,F.Ledger))==N::EResult::Accepted);
    CHECK(Egress.Acknowledge(Client,PacketCopy(*Ack))==N::EResult::Duplicate);
    CHECK(Egress.PollFragment()->Sequence==2);
}

static void PublicationWitnessIsExactAndSeparateFromFragmentAck()
{
    FFixture F;
    const auto StreamBinding=Stream(F);
    const auto& Address=F.Envelope.Address;
    S::FRequestedPublicationWitness Witness{Address,StreamBinding.Session,StreamBinding.StreamEpoch,
        F.Envelope.State.Sequence,45,std::uint32_t(F.Ledger.Exact.size()),{1,2,3}};
    const auto Encoded=S::EncodePublicationWitness(Witness);
    CHECK(Encoded&&Encoded->size()==S::PublicationWitnessBytes);
    const auto Decoded=S::DecodePublicationWitness(*Encoded);
    CHECK(Decoded&&S::EncodePublicationWitness(*Decoded)==Encoded);
    CHECK(Decoded->InputJournalHash==45&&Decoded->Matches(StreamBinding,Address.RegistryGeneration));
    CHECK(Decoded->ConfirmsBytes(F.Envelope,F.Trusted,F.Ledger.Exact.size(),Witness.Digest));
    CHECK(!Decoded->Matches(StreamBinding,Address.RegistryGeneration+1));
    struct FOwningPublicationEvidence final : S::IFullSnapshotEvidence
    {
        const S::FRequestedPublicationWitness& Witness;
        const std::array<std::uint8_t,32> Digest;
        FOwningPublicationEvidence(const S::FRequestedPublicationWitness& W,std::array<std::uint8_t,32> D)
            : Witness(W), Digest(D) {}
        bool Confirms(const S::FEnvelope& Packet,const S::FTrustedSnapshot& Context,
            const std::vector<std::uint8_t>& Bytes) const noexcept override
        { return Witness.ConfirmsBytes(Packet,Context,Bytes.size(),Digest); }
        N::U64 VerifiedInputJournalHash() const noexcept override { return Witness.InputJournalHash; }
    } Evidence(*Decoded,Witness.Digest);
    const auto Verified=S::Accept(StreamBinding.AuthorityPeer,F.Envelope,F.Trusted,Evidence);
    CHECK(Verified&&Verified->InputJournalHash()==45);
    auto Unrelated=*Decoded;
    ++Unrelated.Sequence;
    CHECK(!S::Accept(StreamBinding.AuthorityPeer,F.Envelope,F.Trusted,FOwningPublicationEvidence(Unrelated,Witness.Digest)));
    auto SpoofedDigest=Witness.Digest;
    ++SpoofedDigest[0];
    CHECK(!S::Accept(StreamBinding.AuthorityPeer,F.Envelope,F.Trusted,FOwningPublicationEvidence(*Decoded,SpoofedDigest)));
    CHECK(S::Accept(StreamBinding.AuthorityPeer,F.Envelope,F.Trusted,F.Ledger)->InputJournalHash()==0);
    auto OtherBinding=StreamBinding;
    ++OtherBinding.StreamEpoch;
    CHECK(!Decoded->Matches(OtherBinding,Address.RegistryGeneration));
    auto OtherContext=F.Trusted;
    ++OtherContext.Address.Frame;
    CHECK(!Decoded->ConfirmsBytes(F.Envelope,OtherContext,F.Ledger.Exact.size(),Witness.Digest));
    auto OtherEnvelope=F.Envelope;
    ++OtherEnvelope.State.Sequence;
    CHECK(!Decoded->ConfirmsBytes(OtherEnvelope,F.Trusted,F.Ledger.Exact.size(),Witness.Digest));
    auto OtherDigest=Witness.Digest;
    ++OtherDigest[0];
    CHECK(!Decoded->ConfirmsBytes(F.Envelope,F.Trusted,F.Ledger.Exact.size(),OtherDigest));
    CHECK(!Decoded->ConfirmsBytes(F.Envelope,F.Trusted,F.Ledger.Exact.size()+1,Witness.Digest));
    auto Damaged=*Encoded;
    Damaged[6]=1;
    CHECK(!S::DecodePublicationWitness(Damaged));
    Damaged=*Encoded;
    Damaged.pop_back();
    CHECK(!S::DecodePublicationWitness(Damaged));
    Damaged=*Encoded;
    Damaged.push_back(0);
    CHECK(!S::DecodePublicationWitness(Damaged));
    auto Zero=Witness;
    Zero.InputJournalHash=0;
    CHECK(!S::EncodePublicationWitness(Zero));
    Zero=Witness;
    Zero.Digest={};
    CHECK(!S::EncodePublicationWitness(Zero));
    CHECK(!S::DecodeFragmentV2(*Encoded));
    auto Ack=S::Fragment(F.Envelope,StreamBinding)->front();
    Ack.Ack=true;
    Ack.Bytes.clear();
    CHECK(!S::DecodePublicationWitness(*S::EncodeFragmentV2(Ack)));
}

static void RetiredIngressRefusesPreparedPublication()
{
    FFixture F;
    const auto Binding=Stream(F);
    S::FRequestedAuthorityIngress Ingress(Binding,F.Envelope.Address.RegistryGeneration,1);
    const auto Parts=S::Fragment(F.Envelope,Binding);
    CHECK(Parts && Ingress.IsOpen());
    for (const auto& Part:*Parts) CHECK(Ingress.Receive(Binding.AuthorityPeer,PacketCopy(Part))==N::EResult::Accepted);
    CHECK(Ingress.VerifyPending(F.Trusted,F.Ledger)==N::EResult::Accepted);
    bool LiveCommit=false;
    bool ForeignClosed=false;
    std::thread Live([&]{
        ForeignClosed=Ingress.Close();
        LiveCommit=Ingress.TryCommitWhileOpen([]{return true;});
    });
    Live.join();
    CHECK(!ForeignClosed && LiveCommit && Ingress.IsOpen());
    CHECK(!Ingress.TryCommitWhileOpen([]{return true;}));
    CHECK(Ingress.Close() && !Ingress.Close() && !Ingress.IsOpen());
    bool Called=false;
    bool AfterClose=true;
    std::thread Retired([&]{
        AfterClose=Ingress.TryCommitWhileOpen([&]{Called=true;return true;});
    });
    Retired.join();
    CHECK(!AfterClose && !Called);
    CHECK(!Ingress.Acknowledgement() && !Ingress.PendingVerificationAddress());
    CHECK(Ingress.Receive(Binding.AuthorityPeer,Parts->front())==N::EResult::Invalid);
    CHECK(Ingress.FlushVerified()==N::EResult::Invalid);
}

static void SelectLatestVerifiedAnchor()
{
    FFixture F;
    const auto Binding=Stream(F);
    const auto Generation=F.Envelope.Address.RegistryGeneration;
    S::FReceiver Receiver(Binding,1);
    S::FRequestedAuthorityWindow Window(Binding,Generation);
    CHECK(!Receiver.PendingVerificationAddress()&&!Window.LatestEligible(0,200));

    const auto Feed=[&](S::FReceiver& R,const S::FStreamBinding& StreamBinding,
        N::U64 Sequence,N::U64 Frame,N::U64 Serial,N::U64 Registry)
    {
        F.Envelope.Decisions.clear();
        F.Trusted.Inputs.clear();
        F.Envelope.State.Sequence=Sequence;
        F.Envelope.Address.Frame=F.Envelope.State.Frame=Frame;
        F.Envelope.Address.RegistryGeneration=F.Envelope.State.RegistryGeneration=Registry;
        F.Envelope.Address.BeforeWorldPublication=Serial-1;
        F.Envelope.Address.PublicationSerial=Serial;
        F.Trusted.Address=F.Envelope.Address;
        F.Ledger.Exact=*S::Encode(F.Envelope);
        const auto Parts=S::Fragment(F.Envelope,StreamBinding);
        CHECK(Parts);
        for(std::size_t Index=0;Index<Parts->size();++Index)
        {
            CHECK(R.Receive(StreamBinding.AuthorityPeer,PacketCopy((*Parts)[Index]))==N::EResult::Accepted);
            if(Index+1<Parts->size())CHECK(!R.PendingVerificationAddress());
        }
        CHECK(R.PendingVerificationAddress()==std::optional<S::FAddress>(F.Trusted.Address));
    };
    const auto Verify=[&](S::FReceiver& R)
    {
        auto Verified=R.TakeVerified(F.Trusted,F.Ledger);
        CHECK(Verified && Verified->Snapshot()->CanonicalBytes()==F.Ledger.Exact);
        CHECK(!R.PendingVerificationAddress()&&!R.TakeReady()&&R.Acknowledgement());
        return *Verified;
    };

    Feed(Receiver,Binding,1,100,20,Generation);
    // Neither receipt of the last packet nor its transport ACK is an anchor.
    CHECK(Receiver.Acknowledgement()&&!Window.LatestEligible(90,105));
    // The independently trusted ledger may arrive after transport reassembly.
    // Looking for its exact address leaves the transfer waiting and ineligible.
    const auto WaitingAddress=Receiver.PendingVerificationAddress();
    CHECK(WaitingAddress&&*WaitingAddress==F.Trusted.Address);
    CHECK(Receiver.PendingVerificationAddress()==WaitingAddress&&!Window.LatestEligible(90,105));
    const auto First=Verify(Receiver);
    CHECK(Window.Offer(First)==N::EResult::Accepted);
    CHECK(Window.Offer(First)==N::EResult::Duplicate);
    Feed(Receiver,Binding,2,104,21,Generation);
    const auto Middle=Verify(Receiver);
    CHECK(Window.Offer(Middle)==N::EResult::Accepted);
    Feed(Receiver,Binding,3,121,22,Generation);
    struct FReentrantLedger final:S::IFullSnapshotEvidence
    {
        S::FReceiver* Receiver=nullptr;
        bool Confirms(const S::FEnvelope&,const S::FTrustedSnapshot& Context,const std::vector<std::uint8_t>&)const noexcept override
        {
            CHECK(Receiver&&!Receiver->PendingVerificationAddress()&&!Receiver->TakeReady()&&!Receiver->TakeVerified(Context,*this));
            return true;
        }
    } Ledger;
    Ledger.Receiver=&Receiver;
    const auto Latest=Receiver.TakeVerified(F.Trusted,Ledger);
    CHECK(Latest && Window.Offer(*Latest)==N::EResult::Accepted);

    S::FRequestedAuthorityWindow Ingress(Binding,Generation);
    N::EResult Enqueued=N::EResult::Invalid;
    std::thread Producer([&] { Enqueued=Ingress.EnqueueVerified(First); });
    Producer.join();
    CHECK(Enqueued==N::EResult::Accepted&&!Ingress.LatestEligible(90,105));
    CHECK(Ingress.EnqueueVerified(First)==N::EResult::Duplicate);
    CHECK(Ingress.DrainIngressAtCutoff(105)&&Ingress.LatestEligible(90,105)==First.Snapshot());
    CHECK(!Ingress.TryCommit(First.Snapshot(),[&](const auto&)
    {
        CHECK(Ingress.EnqueueVerified(Middle)==N::EResult::Accepted);
        CHECK(!Ingress.DrainIngressAtCutoff(106));
        return false;
    }));
    CHECK(Ingress.DrainIngressAtCutoff(105)&&Ingress.LatestEligible(90,105)==First.Snapshot());
    CHECK(!Ingress.DrainIngressAtCutoff(104));
    CHECK(Ingress.DrainIngressAtCutoff(106)&&Ingress.LatestEligible(90,106)==Middle.Snapshot());
    CHECK(Ingress.EnqueueVerified(*Latest)==N::EResult::Accepted);
    CHECK(Ingress.DrainIngressAtCutoff(107)&&Ingress.LatestEligible(90,107)==Middle.Snapshot());
    CHECK(Ingress.DrainIngressAtCutoff(122)&&Ingress.LatestEligible(90,122)==Latest->Snapshot());

    S::FRequestedAuthorityWindow IdleCutoff(Binding,Generation);
    CHECK(IdleCutoff.DrainIngressAtCutoff(105)&&!IdleCutoff.LatestEligible(90,105));
    CHECK(IdleCutoff.EnqueueVerified(First)==N::EResult::Accepted);
    CHECK(IdleCutoff.DrainIngressAtCutoff(105)&&!IdleCutoff.LatestEligible(90,105));
    CHECK(IdleCutoff.DrainIngressAtCutoff(106)&&IdleCutoff.LatestEligible(90,106)==First.Snapshot());

    S::FRequestedAuthorityWindow Equivalent(Binding,Generation);
    CHECK(Equivalent.Offer(First)==N::EResult::Accepted);
    CHECK(Equivalent.Offer(Middle)==N::EResult::Accepted);
    CHECK(Equivalent.Offer(*Latest)==N::EResult::Accepted);
    std::vector<std::uint64_t> Attempts;
    CHECK(!Equivalent.TryCommitLatestEquivalent(90,105,[&](const auto& Selected)
    {
        Attempts.push_back(Selected->Source().Address.PublicationSerial);
        return false;
    }));
    CHECK(Attempts == std::vector<std::uint64_t>({21,20}));
    CHECK(Equivalent.LatestEligible(90,105)==Middle.Snapshot());
    Attempts.clear();
    CHECK(Equivalent.TryCommitLatestEquivalent(90,105,[&](const auto& Selected)
    {
        Attempts.push_back(Selected->Source().Address.PublicationSerial);
        CHECK(!Equivalent.TryCommitLatestEquivalent(90,105,[&](const auto&) { CHECK(false); return true; }));
        return Selected==First.Snapshot();
    }));
    CHECK(Attempts == std::vector<std::uint64_t>({21,20}));
    CHECK(Equivalent.Offer(First)==N::EResult::Stale);
    CHECK(Equivalent.LatestEligible(90,105)==Middle.Snapshot());
    CHECK(Equivalent.LatestEligible(90,122)==Latest->Snapshot());
    CHECK(!Equivalent.TryCommitLatestEquivalent(105,121,[&](const auto&) { CHECK(false); return true; }));
    CHECK(Equivalent.TryCommitLatestEquivalent(105,122,[&](const auto& Selected) { return Selected==Latest->Snapshot(); }));
    CHECK(!Equivalent.LatestEligible(90,122));

    CHECK(Window.LatestEligible(90,105)==Middle.Snapshot());
    CHECK(Window.LatestEligible(90,105,21)==First.Snapshot());
    CHECK(!Window.LatestEligible(105,121));
    CHECK(Window.LatestEligible(105,122)==Latest->Snapshot());
    const auto Applied=[&](const auto&) { return true; };
    CHECK(!Window.TryCommit(Middle.Snapshot(),[&](const auto& Selected)
    {
        CHECK(Selected==Middle.Snapshot() && Window.LatestEligible(90,105)==Selected);
        CHECK(Window.Offer(*Latest)==N::EResult::TooFar);
        CHECK(!Window.TryCommit(Selected,[&](const auto&) { CHECK(false); return true; }));
        return false;
    }));
    CHECK(Window.LatestEligible(90,105)==Middle.Snapshot());
    try
    {
        Window.TryCommit(Middle.Snapshot(),[&](const auto&) -> bool { throw std::bad_alloc(); });
        CHECK(false);
    }
    catch(const std::bad_alloc&) {}
    CHECK(Window.LatestEligible(90,105)==Middle.Snapshot());
    CHECK(Window.TryCommit(Middle.Snapshot(),Applied));
    CHECK(!Window.TryCommit(First.Snapshot(),Applied)&&!Window.LatestEligible(90,105));
    CHECK(Window.Offer(Middle)==N::EResult::Stale);
    CHECK(Window.LatestEligible(90,122)==Latest->Snapshot());

    Feed(Receiver,Binding,4,110,23,Generation);
    CHECK(Window.Offer(Verify(Receiver))==N::EResult::Conflict); // frame regresses on the same timeline
    Feed(Receiver,Binding,5,129,24,Generation+1);
    CHECK(Window.Offer(Verify(Receiver))==N::EResult::WrongStream);
    auto Reconnect=Binding;
    ++Reconnect.StreamEpoch;
    S::FReceiver NewStream(Reconnect,1);
    Feed(NewStream,Reconnect,1,130,25,Generation);
    const auto Reconnected=Verify(NewStream);
    CHECK(Window.Offer(Reconnected)==N::EResult::WrongStream);
    CHECK(Ingress.EnqueueVerified(Reconnected)==N::EResult::WrongStream);
    Feed(Receiver,Binding,6,131,26,Generation);
    S::IFullSnapshotEvidence Denied;
    CHECK(!Receiver.TakeVerified(F.Trusted,Denied)&&Receiver.Acknowledgement());
    CHECK(!Receiver.PendingVerificationAddress()&&!Receiver.TakeReady()&&Window.LatestEligible(90,200)==Latest->Snapshot());

    for(N::U64 I=0;I<S::FRequestedAuthorityWindow::Capacity;++I)
    {
        Feed(Receiver,Binding,7+I,140+I,27+I,Generation);
        const auto Next=Verify(Receiver);
        CHECK(Window.Offer(Next)==N::EResult::Accepted);
        CHECK(Ingress.EnqueueVerified(Next)==N::EResult::Accepted);
    }
    const auto OverflowOffset=S::FRequestedAuthorityWindow::Capacity;
    Feed(Receiver,Binding,7+OverflowOffset,140+OverflowOffset,27+OverflowOffset,Generation);
    const auto Overflow=Verify(Receiver);
    CHECK(Ingress.EnqueueVerified(Overflow)==N::EResult::Full);
    CHECK(Ingress.DrainIngressAtCutoff(190));
    CHECK(Ingress.EnqueueVerified(Overflow)==N::EResult::Accepted);
    CHECK(Ingress.DrainIngressAtCutoff(190)&&Ingress.LatestEligible(150,200)==nullptr);
    CHECK(Ingress.DrainIngressAtCutoff(191)&&Ingress.LatestEligible(140,200)==Overflow.Snapshot());
    CHECK(!Window.LatestEligible(90,140)); // the oldest slot was evicted
    const auto Within=Window.LatestEligible(140,200);
    CHECK(Within && Within->Source().Address.Frame==140+S::FRequestedAuthorityWindow::Capacity-1);
    CHECK(Window.TryCommit(Within,Applied)&&!Window.LatestEligible(0,200));
}
