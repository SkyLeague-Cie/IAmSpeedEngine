#include "SpeedPrescribedComponent.h"
#include "IAmSpeed/SubBodies/Solid/SolidSubBody.h"
#include "IAmSpeed/World/Simulation/CanonicalFrameContext.h"
#include "IAmSpeed/World/Simulation/CanonicalFrameDriver.h"
#include "Engine/World.h"
#include "Serialization/MemoryReader.h"
#include "Serialization/MemoryWriter.h"
#include <stdexcept>
#include <limits>
namespace
{
constexpr double AuthorHz = 300.;
constexpr double RateTolerance = 1.e-8;
constexpr double AuthorTickRounding = 4. * std::numeric_limits<float>::epsilon();

double AuthorTicksPerFrame(double Delta)
{
    if (FMath::Abs(Delta - 1. / AuthorHz) <= RateTolerance) return 1.;
    if (FMath::Abs(Delta - 1. / 120.) <= RateTolerance) return 2.5;
    return 0.;
}

struct FPrescribedSavedState
{
    uint8 Version=2,Flags=0;
    uint64 ActiveFrames=0,LastFrame=0,FrameStartActiveFrames=0,Episode=0;
    uint32 CurrentFrame=0;
    double Elapsed=0.,Delta=1./300.;
    int32 Stage=INDEX_NONE;
    void Serialize(FArchive& A){A<<Version<<Flags<<ActiveFrames<<LastFrame<<FrameStartActiveFrames<<Episode<<CurrentFrame<<Elapsed<<Delta<<Stage;}
};
bool ReadPrescribedState(TConstArrayView<uint8> Payload,int32 Stage,FPrescribedSavedState& S)
{
    if(Payload.Num()!=58)return false;
    TArray<uint8> Bytes;Bytes.Append(Payload.GetData(),Payload.Num());FMemoryReader R(Bytes);S.Serialize(R);
    const double AuthorStep = AuthorTicksPerFrame(S.Delta);
    // Version 2 preserves the historical 300 Hz bytes. Version 3 admits the
    // same numeric shape with active frames addressed at 120 Hz.
    const bool bSupportedRate = (S.Version == 2 && AuthorStep == 1.) || (S.Version == 3 && AuthorStep == 2.5);
    if (R.IsError() || R.Tell() != Bytes.Num() || !bSupportedRate || (S.Flags & ~7) || S.Stage != Stage ||
        !FMath::IsFinite(S.Elapsed) || S.Elapsed < 0. || S.Elapsed > S.Delta + RateTolerance)
        return false;
    if (S.ActiveFrames > std::numeric_limits<uint32>::max() ||
        double(S.ActiveFrames) * AuthorStep > std::numeric_limits<uint32>::max() ||
        S.FrameStartActiveFrames > S.ActiveFrames)
        return false;
    if (S.ActiveFrames - S.FrameStartActiveFrames != ((S.Flags & 4) ? 1u : 0u)) return false;
    return true;
}
}
USpeedPrescribedComponent::USpeedPrescribedComponent(const FObjectInitializer& I):Super(I)
{
    PhysMass=0.f;bEnableGravity=false;CenterOfMass=FVector::ZeroVector;
    PrimaryComponentTick.bCanEverTick=false;
}
bool USpeedPrescribedComponent::Configure(USolidSubBody* Body,const SubBodyConfig& Config,
    const Speed::Motion::FPrescribedMotionTrack& Motion,const FTransform& Anchor,int32 Stage,
    std::shared_ptr<const Speed::Motion::FActivation> Activation)
{
    if(bAdmitted||!Body||Body->GetOwner()!=GetOwner()||!Config.bValid||Config.Mass!=0.f||Config.bEnableFakePhysics||!Motion.IsConfigured()||!Activation||Stage<0||Stage>=128||Anchor.ContainsNaN()||!Anchor.GetScale3D().Equals(FVector::OneVector,1.e-12))return false;
    // The authored 300 Hz grid supplies exact addresses for velocity keys.
    // The solver can stop at these addresses within a 120 Hz step.
    if(!Motion.HasCanonicalKeyTimes())return false;
    ShapeConfig=Config;Track=Motion;AnchorPose=Anchor;StageIndex=Stage;Gate=MoveTemp(Activation);SetSubBodies({Body});bConfigured=true;return true;
}
void USpeedPrescribedComponent::BeginPlay()
{
    if(!bConfigured)throw std::runtime_error("Unconfigured prescribed solid");
    if(!GetWorld()||GetWorld()->GetNetMode()!=NM_Standalone||!Speed::CanonicalFrameDriver::IsEnabled())throw std::runtime_error("Prescribed obstacles require standalone canonical simulation");
    Super::BeginPlay();SetAsyncPhysicsTickEnabled(false);bAdmitted=true;InstallPose(0.,false);UpdateSubBodiesKinematics();
}
void USpeedPrescribedComponent::OnCreatePhysicsState(){UMovementComponent::OnCreatePhysicsState();}
bool USpeedPrescribedComponent::ValidateSimulationBindings(FString& Reason) const
{
    if(!bConfigured||!bAdmitted||!Gate||!GetWorld()||GetWorld()->GetNetMode()!=NM_Standalone||GetSubBodies().Num()!=1||!GetSubBodies()[0]||GetSubBodies()[0]->GetParentComponent()!=this||GetSubBodies()[0]->IsSimulatingPhysics()||PhysMass!=0.f||bEnableGravity||!CenterOfMass.IsZero())
    {Reason=TEXT("Prescribed solid requires an admitted standalone canonical body, immutable track, zero COM/mass and no Chaos/gravity.");return false;}
    return true;
}
void USpeedPrescribedComponent::SetKinematicState(const SKinematic& State)
{
    // Generic forces, impulses, corrections and quantizers cannot overwrite a
    // prescribed trajectory. Only InstallPose writes after canonical admission.
    if(!bAdmitted)Super::SetKinematicState(State);
}
double USpeedPrescribedComponent::GetAuthorTicks() const
{
    const double AuthorStep = AuthorTicksPerFrame(FrameDelta);
    const double Start = double(FrameStartActiveFrames) * AuthorStep;
    if (!bMovingThisFrame) return Start;

    const double Fraction = FMath::Clamp(FrameElapsed / FrameDelta, 0., 1.);
    if (AuthorStep == 1.) return Start + Fraction;

    const double Advance = Fraction * AuthorStep;
    if (AuthorStep - Advance <= AuthorTickRounding) return Start + AuthorStep;
    const double Ticks = Start + Advance;
    const double Key = FMath::RoundToDouble(Ticks);
    // At 120 Hz a float solver interval can land just below an authored key.
    // Use the new segment at that boundary, including after snapshot restore.
    return FMath::Abs(Ticks - Key) <= AuthorTickRounding ? Key : Ticks;
}

void USpeedPrescribedComponent::InstallPose(double AuthorTicks, bool bMoving)
{
    Speed::Motion::FPrescribedMotionSample S;if(!Track.EvaluateCanonicalTicks(AuthorTicks,S))throw std::runtime_error("Invalid prescribed trajectory sample");
    SKinematic K;K.Location=AnchorPose.TransformPosition(S.Translation);K.Rotation=AnchorPose.GetRotation()*S.Rotation;
    if(bMoving)
    {
        // Match the exact authored displacement over the solver's float step.
        const double Rate = (AuthorTicksPerFrame(FrameDelta) / AuthorHz) / FrameDelta;
        K.Velocity=AnchorPose.TransformVectorNoScale(S.Velocity)*Rate;
        K.AngularVelocity=AnchorPose.TransformVectorNoScale(S.AngularVelocity)*Rate;
    }
    USpeedMovementComponent::SetKinematicState(K);
}
void USpeedPrescribedComponent::PrepareCanonicalFrame(const FCanonicalFrameContext& Context)
{
    const double AuthorStep = AuthorTicksPerFrame(Context.PhysicalDeltaTime);
    if (Context.NumFrame >= std::numeric_limits<uint32>::max() || AuthorStep == 0. ||
        (Clock.bHasFrame && AuthorStep != AuthorTicksPerFrame(FrameDelta)))
        throw std::runtime_error("Prescribed course motion requires a stable canonical 120 or 300 Hz address");
    if(Gate&&Gate->Episode!=LastEpisode)
    {
        if(Gate->Episode<LastEpisode)throw std::runtime_error("Prescribed episode rewound without snapshot restore");
        LastEpisode=Gate->Episode;Clock.ActiveTicks=0;
    }
    bMovingThisFrame=Gate&&Gate->Stage==StageIndex&&Gate->bInside&&!IsFrozen();
    if(!Clock.Advance(Context.NumFrame,Gate&&Gate->Stage==StageIndex&&Gate->bInside,IsFrozen()))throw std::runtime_error("Duplicate or discontinuous prescribed canonical frame");
    if (double(Clock.ActiveTicks) * AuthorStep > std::numeric_limits<uint32>::max())
        throw std::runtime_error("Prescribed course motion exceeded its author time address");
    CurrentFrame = uint32(Context.NumFrame + 1);
    FrameStartActiveFrames = Clock.ActiveTicks - (bMovingThisFrame ? 1 : 0);
    FrameElapsed = 0.;
    FrameDelta = Context.PhysicalDeltaTime;
    InstallPose(GetAuthorTicks(), bMovingThisFrame);
    UpdateSubBodiesKinematics();
}
float USpeedPrescribedComponent::GetMaximumCanonicalSupportInterval(float Remaining) const
{
    const double AuthorStep = AuthorTicksPerFrame(FrameDelta);
    if (!bMovingThisFrame || AuthorStep == 1.) return Remaining;

    Speed::Motion::FPrescribedMotionSample Sample;
    if (!Track.EvaluateCanonicalTicks(GetAuthorTicks(), Sample))
        throw std::runtime_error("Invalid prescribed trajectory horizon");
    const double SecondsToKey = Sample.SecondsToBoundary * (FrameDelta / (AuthorStep / AuthorHz));
    if (SecondsToKey >= Remaining) return Remaining;
    // The same global CCD horizon caps both this owner and ordinary bodies.
    return static_cast<float>(SecondsToKey);
}

void USpeedPrescribedComponent::PostIntegrateKinematics(const float& Delta)
{
    FrameElapsed+=double(Delta);
    if(FrameElapsed>FrameDelta+1.e-7)throw std::runtime_error("Prescribed trajectory integrated beyond canonical frame");
    InstallPose(GetAuthorTicks(), bMovingThisFrame);
    UpdateSubBodiesKinematics();
}
void USpeedPrescribedComponent::AppendSimulationSnapshot(TArray<uint8>& Payload) const
{
    FPrescribedSavedState S;
    S.Version = AuthorTicksPerFrame(FrameDelta) == 1. ? 2 : 3;
    S.Flags = (Clock.bHasFrame ? 1 : 0) | (Clock.bInside ? 2 : 0) | (bMovingThisFrame ? 4 : 0);
    S.ActiveFrames = Clock.ActiveTicks;
    S.LastFrame = Clock.LastFrame;
    S.FrameStartActiveFrames = FrameStartActiveFrames;
    S.Episode = LastEpisode;
    S.CurrentFrame = CurrentFrame;
    S.Elapsed = FrameElapsed;
    S.Delta = FrameDelta;
    S.Stage = StageIndex;
    FMemoryWriter W(Payload);W.Seek(Payload.Num());S.Serialize(W);
}
bool USpeedPrescribedComponent::CanRestoreSimulationSnapshot(TConstArrayView<uint8> Payload) const
{FPrescribedSavedState S;return ReadPrescribedState(Payload,StageIndex,S);}
void USpeedPrescribedComponent::RestoreSimulationSnapshotPayload(TConstArrayView<uint8> Payload)
{
    FPrescribedSavedState S;if(!ReadPrescribedState(Payload,StageIndex,S))throw std::runtime_error("Invalid prescribed snapshot");
    Clock.ActiveTicks = S.ActiveFrames;
    Clock.LastFrame = S.LastFrame;
    Clock.bHasFrame = (S.Flags & 1) != 0;
    Clock.bInside = (S.Flags & 2) != 0;
    FrameStartActiveFrames = S.FrameStartActiveFrames;
    LastEpisode = S.Episode;
    CurrentFrame = S.CurrentFrame;
    FrameElapsed = S.Elapsed;
    FrameDelta = S.Delta;
    bMovingThisFrame = (S.Flags & 4) != 0;
    InstallPose(GetAuthorTicks(), bMovingThisFrame);
    UpdateSubBodiesKinematics();
}
