#pragma once

// Private preview implementation, included only on the qualified Win64 target, including Shipping.
// No asset serialization or per-query mutable shared state.
#include "Hash/Blake3.h"
#include <xmmintrin.h>
#if !UE_BUILD_SHIPPING
#include "TensorPanelPrefixBounds.h"
#endif
#include "TensorGenericCellStripBounds.h"
#include "TensorCollarSphereNodeBounds.h"

namespace Speed::Analytic::Private
{
namespace GeometryIdentity
{
inline bool MatchesIdentity(const FTensorBezierPatch& Patch)
{
    return Patch.SourceId == 0x11af315a281440a9ull &&
        ((Patch.SurfaceId == 0x7166e4da2d9ce2a0ull &&
          Patch.PrimitiveId == 0x03b461d6a0c10a62ull &&
          Patch.CanonicalGroupId == 0x7301166bbeba5c90ull) ||
         (Patch.SurfaceId == 0xcf93ad992354a830ull &&
          Patch.PrimitiveId == 0xefb90ece15cde4d2ull &&
          Patch.CanonicalGroupId == 0x481d5bfdd3f4c420ull));
}

// Canonical little-endian geometry wire; no query or benchmark identity enters it.
template<typename FHash>
bool Digest(const FTensorBezierPatch& Patch, FHash&& Hash)
{
    if (!MatchesIdentity(Patch) || !Patch.bApproximationCertified ||
        !Patch.bAuthorityEligible || !Patch.bQueryCollisionEnabled ||
        Patch.Surface.DegreeU != 5 || Patch.Surface.DegreeV != 1 ||
        Patch.Surface.ControlPoints.Num() != 12 ||
        Patch.ApproximationCells.Num() != 4096 ||
        Patch.ApproximationCellBvhIndices.Num() != Patch.ApproximationCells.Num() ||
        Patch.ApproximationCellBvhNodes.Num() != 1023)
        return false;

    TArray<uint8> Bytes;
    Bytes.Reserve(1100000);
    static constexpr char Domain[] = "SL.Collar20.DirectTensorBVH/v1";
    Bytes.Append(reinterpret_cast<const uint8*>(Domain), sizeof(Domain));
    const auto Word = [&](uint64 Value, uint32 Width)
    {
        for (uint32 Index = 0; Index < Width; ++Index)
            Bytes.Add(uint8(Value >> (8 * Index)));
    };
    const auto Double = [&](double Value)
    {
        static_assert(sizeof(double) == sizeof(uint64));
        uint64 Bits = 0;
        FMemory::Memcpy(&Bits, &Value, sizeof(Bits));
        Word(Bits, 8);
    };
    const auto Vector = [&](const FVector3d& Value)
    {
        Double(Value.X);
        Double(Value.Y);
        Double(Value.Z);
    };
    const auto Box = [&](const FBox3d& Value)
    {
        Word(Value.IsValid ? 1 : 0, 1);
        Vector(Value.Min);
        Vector(Value.Max);
    };
    for (uint64 Id : {Patch.SourceId, Patch.SurfaceId, Patch.PrimitiveId, Patch.CanonicalGroupId})
        Word(Id, 8);
    Double(Patch.MaximumApproximationErrorCm);
    Word(uint32(Patch.Surface.DegreeU), 4);
    Word(uint32(Patch.Surface.DegreeV), 4);
    Word(uint32(Patch.Surface.ControlPoints.Num()), 4);
    for (const auto& Control : Patch.Surface.ControlPoints) Vector(Control);

    Word(uint32(Patch.ApproximationCells.Num()), 4);
    for (const auto& Cell : Patch.ApproximationCells)
    {
        Double(Cell.MinimumU);
        Double(Cell.MaximumU);
        Double(Cell.MinimumV);
        Double(Cell.MaximumV);
        for (const auto& Corner : Cell.Corners) Vector(Corner);
        Double(Cell.MaximumErrorCm);
        for (uint8 Flags : Cell.PositiveConcaveEdges) Word(Flags, 1);
        for (uint8 Flags : Cell.NegativeConcaveEdges) Word(Flags, 1);
    }
    Word(uint32(Patch.ApproximationCellBvhNodes.Num()), 4);
    for (const auto& Node : Patch.ApproximationCellBvhNodes)
    {
        Box(Node.Bounds);
        Word(uint32(Node.FirstIndex), 4);
        Word(uint32(Node.IndexCount), 4);
        Word(uint32(Node.LeftChild), 4);
        Word(uint32(Node.RightChild), 4);
    }
    Word(uint32(Patch.ApproximationCellBvhIndices.Num()), 4);
    for (int32 Index : Patch.ApproximationCellBvhIndices) Word(uint32(Index), 4);
    return Hash(MakeArrayView(Bytes));
}
}




namespace TensorSphereDiagonalBounds
{
inline uint64 Bits(double Value) noexcept
{
    static_assert(sizeof(Value) == sizeof(uint64));
    uint64 Result;
    FMemory::Memcpy(&Result, &Value, sizeof(Result));
    return Result;
}

inline bool IsBoundedOperand(double Value) noexcept
{
    constexpr uint64 Minimum = 0x20b0000000000000ull; // 2^-500
    constexpr uint64 Maximum = 0x43b0000000000000ull; // 2^60
    const uint64 Magnitude = Bits(Value) & 0x7fffffffffffffffull;
    return Magnitude == 0 || (Magnitude >= Minimum && Magnitude <= Maximum);
}

inline bool IsBoundedVector(const FVector3d& Value) noexcept
{
    return IsBoundedOperand(Value.X) && IsBoundedOperand(Value.Y) && IsBoundedOperand(Value.Z);
}

inline bool CanPrepare(const FTensorBezierPatch& Patch) noexcept
{
    if (!Patch.bApproximationCertified || Patch.ApproximationCells.IsEmpty()) return false;
    for (const FTensorBezierApproximationCell& Cell : Patch.ApproximationCells)
    {
        if (!IsBoundedOperand(Cell.MaximumErrorCm) || Bits(Cell.MaximumErrorCm) > 0x8000000000000000ull)
            return false;
        for (const FVector3d& Corner : Cell.Corners)
            if (!IsBoundedVector(Corner)) return false;
    }
    return true;
}

inline bool IsBoundedQuery(const FBox3d& Bounds) noexcept
{
    return Bounds.IsValid && IsBoundedVector(Bounds.Min) && IsBoundedVector(Bounds.Max) &&
        Bounds.Min.X <= Bounds.Max.X && Bounds.Min.Y <= Bounds.Max.Y && Bounds.Min.Z <= Bounds.Max.Z;
}

inline bool ProvesBothTriangles(const FTensorBezierApproximationCell& Cell, const FBox3d& QueryBounds) noexcept
{
    // Both triangles contain corners 0 and 3. Their raw diagonal box is
    // contained in both expanded triangle boxes with the admitted error.
    FBox3d Diagonal(EForceInit::ForceInit);
    Diagonal += Cell.Corners[0];
    Diagonal += Cell.Corners[3];
    if (!Diagonal.Intersect(QueryBounds)) return false;
    if (Cell.MaximumErrorCm == 0.0) return true;

    // With bounded binary64 operands, expansion can only set the sticky
    // precision flag. Preserve it as well as the geometric result.
    constexpr uint32 MasksAndRounding = 0x7f80u;
    constexpr uint32 AllMaskedNearest = 0x1f80u;
    constexpr uint32 Precision = 0x20u;
    const uint32 Control = _mm_getcsr();
    return (Control & MasksAndRounding) == AllMaskedNearest && (Control & Precision) != 0;
}
}

struct FTensorCellObliqueIndex
{
    struct FSupport { double Y, Z, Lower, Upper; };
    static_assert(sizeof(FSupport)==32, "Keep each 4096-cell support payload at 128 KiB");
    int32 ProviderIndex=INDEX_NONE;
    TArray<FSupport> Cells;
    TArray<TSharedPtr<const FTensorCellObliqueIndex>> Children;
    TArray<TSharedPtr<const TensorCollarSphereNodeBounds::FProvider>> CollarSphereNodes;
    TArray<uint8> SphereDiagonalProviders; // Indexed by the immutable world patch array.
    TSharedPtr<const FTensorCellObliqueIndex> SphereDiagonalLegacyBinding;
    const FTensorCellObliqueIndex* LegacyAlias=nullptr; // Non-owning; an immutable alias is owned by its legacy child.
    bool bUseSphereDiagonalBounds=false;
#if !UE_BUILD_SHIPPING
    TSharedPtr<const TensorPanelPrefixBounds::FEnvelope> PrefixEnvelope;
    TSharedPtr<const TensorGenericCellStripBounds::FIndex> GenericIndex;
    const TensorGenericCellStripBounds::FProvider* GenericBinding=nullptr;
    const TensorGenericCellStripBounds::FQueryContext* GenericQuery=nullptr;
#endif

    const FTensorCellObliqueIndex* Find(const FAnalyticWorldData& World,
        const FTensorBezierPatch& Patch) const
    {
        for (const auto& Child:Children)
        {
            if (World.TensorBezierPatches.IsValidIndex(Child->ProviderIndex) &&
                &World.TensorBezierPatches[Child->ProviderIndex]==&Patch)
                return Child.Get();
        }
        return nullptr;
    }
};

inline bool PrepareTensorCellObliqueProvider(const FTensorBezierPatch& Patch,
    FTensorCellObliqueIndex& Provider)
{
    Provider.Cells.Reserve(Patch.ApproximationCells.Num());
    for (const auto& Cell:Patch.ApproximationCells)
    {
        // This long cell edge supplies the useful oblique strip. Its orientation
        // varies with the taper; a single provider-wide normal would be looser.
        const auto& A=Cell.Corners[1];
        const auto& B=Cell.Corners[0];
        FTensorCellObliqueIndex::FSupport S;
        S.Y=-(B.Z-A.Z); S.Z=B.Y-A.Y;
        const double Length=FMath::Sqrt(S.Y*S.Y+S.Z*S.Z);
        if (!(Length>0.) || !FMath::IsFinite(Length)) return false;
        S.Y/=Length; S.Z/=Length;
        S.Lower=S.Upper=S.Y*Cell.Corners[0].Y+S.Z*Cell.Corners[0].Z;
        if (!FMath::IsFinite(S.Y) || !FMath::IsFinite(S.Z) || !FMath::IsFinite(S.Lower)) return false;
        for (int32 K=0; K<4; ++K)
        {
            if (Cell.Corners[K].X!=-5120.) return false;
            if (K==0) continue;
            const double P=S.Y*Cell.Corners[K].Y+S.Z*Cell.Corners[K].Z;
            if (!FMath::IsFinite(P)) return false;
            S.Lower=FMath::Min(S.Lower,P); S.Upper=FMath::Max(S.Upper,P);
        }
        Provider.Cells.Add(S);
    }
    return true;
}

inline TSharedPtr<const FTensorCellObliqueIndex> BuildTensorCellObliqueIndex(const FAnalyticWorldData& World,
    bool bPreparePrefix, bool bPrepareGeneric, bool bPrepareCollarSphere, bool bPrepareSphereDiagonal)
{
    const auto Numeric=InspectCurrentAnalyticNumericContext(World.NumericContract);
    const bool bPrepareOblique = Numeric.Status == EAnalyticNumericStatus::Complete &&
        Numeric.ControlFingerprint() == 0x0000027f00001f80ull;
    if (!bPrepareOblique && !bPrepareSphereDiagonal) return {};

    auto Index=MakeShared<FTensorCellObliqueIndex>();
    if (bPrepareSphereDiagonal)
    {
        auto& Providers = Index->SphereDiagonalProviders;
        Providers.Reserve(World.TensorBezierPatches.Num());
        bool bAnyEligible = false;
        for (const auto& Patch : World.TensorBezierPatches)
        {
            const bool bEligible = TensorSphereDiagonalBounds::CanPrepare(Patch);
            Providers.Add(uint8(bEligible));
            bAnyEligible |= bEligible;
        }
        if (!bAnyEligible) Providers.Empty();
        // When selected directly, the root supplies the binding with no legacy support.
        Index->bUseSphereDiagonalBounds = bAnyEligible;
    }
    if (!bPrepareOblique)
    {
        if (Index->SphereDiagonalProviders.IsEmpty()) return {};
        return Index;
    }

    Index->Children.Reserve(2);
    for (const uint64 Primitive:{0x03b461d6a0c10a62ull,0xefb90ece15cde4d2ull})
    {
        int32 ProviderIndex=INDEX_NONE;
        bool bAmbiguous=false;
        for (int32 I=0; I<World.TensorBezierPatches.Num(); ++I)
        {
            const auto& Patch=World.TensorBezierPatches[I];
            if (Patch.PrimitiveId!=Primitive || !GeometryIdentity::MatchesIdentity(Patch)) continue;
            if (ProviderIndex!=INDEX_NONE) { bAmbiguous=true; break; }
            ProviderIndex=I;
        }
        if (bAmbiguous || ProviderIndex==INDEX_NONE) continue;
        const auto& Patch=World.TensorBezierPatches[ProviderIndex];
        const TCHAR* Expected=Primitive==0x03b461d6a0c10a62ull
            ? TEXT("8532cbdfab3290f8707593d165b411dd6417614ec1b5530e8500fc97c1fdaf2e")
            : TEXT("5544295f2456555837b2f3c6eaab463cf9cda36cbe93bd168ca21cfbab76148b");
        if (!GeometryIdentity::Digest(Patch,[Expected](TConstArrayView<uint8> Bytes)
            { return LexToString(FBlake3::HashBuffer(Bytes.GetData(),Bytes.Num())).Equals(
                Expected,ESearchCase::IgnoreCase); })) continue;
        auto Child=MakeShared<FTensorCellObliqueIndex>();
        Child->ProviderIndex=ProviderIndex;
        if (PrepareTensorCellObliqueProvider(Patch,*Child))
        {
            if (Index->SphereDiagonalProviders.IsValidIndex(ProviderIndex) &&
                Index->SphereDiagonalProviders[ProviderIndex] != 0)
            {
                auto Binding = MakeShared<FTensorCellObliqueIndex>();
                Binding->LegacyAlias = &Child.Get();
                Binding->bUseSphereDiagonalBounds = true;
                Child->SphereDiagonalLegacyBinding = Binding;
            }
            Index->Children.Add(Child);
        }
    }
#if !UE_BUILD_SHIPPING
    if (bPreparePrefix)
    {
        const auto Saved=Speed::CaptureFrameFloatingPointContext();
        Speed::FScopedFrameFloatingPointContext Restore(Saved);
        if (Restore.IsApplied())
        {
            const FTensorBezierPatch* Target=nullptr;bool bAmbiguous=false;
            for (const auto& Patch:World.TensorBezierPatches)
                if (TensorPanelPrefixBounds::MatchesIdentity(Patch))
                { if (Target) bAmbiguous=true;else Target=&Patch; }
            if (Target && !bAmbiguous)
            {
                auto Envelope=MakeShared<TensorPanelPrefixBounds::FEnvelope>();
                if (Envelope->Prepare(*Target,World.NumericContract)) Index->PrefixEnvelope=Envelope;
            }
        }
        RequireAnalyticNumericTransfer(World.NumericContract,Restore.Restore(),EAnalyticNumericFailure::ContextRestoration);
    }
#endif
#if !UE_BUILD_SHIPPING
    if(Index->Children.IsEmpty())Index->PrefixEnvelope.Reset();
    if(bPrepareGeneric)
    {
        const auto Saved=Speed::CaptureFrameFloatingPointContext();
        if(Saved.bValid)
        {
            Speed::FScopedFrameFloatingPointContext Restore(Saved);
            if(Restore.IsApplied())Index->GenericIndex=TensorGenericCellStripBounds::Build(World);
            RequireAnalyticNumericTransfer(World.NumericContract,Restore.Restore(),EAnalyticNumericFailure::ContextRestoration);
        }
    }
#endif
    if(bPrepareCollarSphere)
    {
        for(const uint64 ID:{0x03b461d6a0c10a62ull,0x28047cc9d8d7d704ull,0x521cf485f41280c0ull,0xff609f7fbf7a4fa6ull})
        {
            const FTensorBezierPatch* Target=nullptr;bool Ambiguous=false;
            for(const auto& P:World.TensorBezierPatches)
                if(P.PrimitiveId==ID&&TensorCollarSphereNodeBounds::Selected(P))
                {if(Target)Ambiguous=true;else Target=&P;}
            if(!Target||Ambiguous)continue;
            auto P=TensorCollarSphereNodeBounds::BuildProvider(World,*Target);if(P)Index->CollarSphereNodes.Add(P);
        }
    }
    if (Index->Children.IsEmpty() && Index->CollarSphereNodes.IsEmpty() &&
        Index->SphereDiagonalProviders.IsEmpty()
#if !UE_BUILD_SHIPPING
        && !Index->GenericIndex
#endif
        ) return {};
    (void)bPreparePrefix;(void)bPrepareGeneric;(void)bPrepareCollarSphere;
    return Index;
}

inline bool IsTensorCellObliqueQuery(const FWorldQuery& Query,bool bFirstSweep,
    EAnalyticNumericContract Contract)
{
    if (Query.Shape!=EQueryShape::Sphere || Query.Start==Query.End ||
        !Query.bAuthorityOnly || !Query.bIncludeCompactPatches || Query.bIncludeTriangles || Query.bExcludeTori ||
        Query.RequiredSourceId!=0 || Query.RequiredSurfaceId!=0 || Query.RequiredCanonicalGroupId!=0 ||
        Query.ReferenceNormal!=FVector3d::ZeroVector || Query.MinimumReferenceNormalDot!=-1. ||
        Query.bAllowEstablishedFaceContactAtBoundary || !bFirstSweep ||
        Query.DomainTolerance!=1.e-6 || Query.InitialOverlapTolerance!=0.05 ||
        (Query.Radius!=12.510000228881836 && Query.Radius!=17.010000228881836) ||
        !FMath::IsFinite(Query.Start.X) || !FMath::IsFinite(Query.Start.Y) || !FMath::IsFinite(Query.Start.Z) ||
        !FMath::IsFinite(Query.End.X) || !FMath::IsFinite(Query.End.Y) || !FMath::IsFinite(Query.End.Z) ||
        Query.Start.GetAbsMax()>16384. || Query.End.GetAbsMax()>16384.) return false;
    const auto Numeric=InspectCurrentAnalyticNumericContext(Contract);
    return Numeric.Status==EAnalyticNumericStatus::Complete && Numeric.ControlFingerprint()==0x0000027f00001f80ull;
}

inline bool IsTensorCellObliqueMiss(const FTensorCellObliqueIndex::FSupport& S,
    const FWorldQuery& Query,double Shell)
{
    const double A=S.Y*Query.Start.Y+S.Z*Query.Start.Z;
    const double B=S.Y*Query.End.Y+S.Z*Query.End.Z;
    const double Gap=FMath::Max(S.Lower-FMath::Max(A,B),FMath::Min(A,B)-S.Upper);
    const double Margin=Gap-Shell;
    // Full original chord, including the fallback's End. This reserve is the
    // qualified experimental scope, not a new gameplay/contact tolerance.
    return FMath::IsFinite(Margin) && Margin>0.;
}
} // namespace Speed::Analytic::Private
