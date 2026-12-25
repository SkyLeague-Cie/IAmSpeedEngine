#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>

namespace Speed::ForwardCadence
{
struct FPhysicalClocks
{
    std::uint64_t WallNs = 0, CpuNs = 0;
};

struct FPhysicalDuration
{
    std::uint64_t WallCount = 0, WallNs = 0, CpuCount = 0, CpuNs = 0;

    void Add(FPhysicalClocks Begin, FPhysicalClocks End) noexcept
    {
        if (Begin.WallNs && End.WallNs >= Begin.WallNs)
        {
            ++WallCount;
            WallNs += End.WallNs - Begin.WallNs;
        }
        if (Begin.CpuNs && End.CpuNs >= Begin.CpuNs)
        {
            ++CpuCount;
            CpuNs += End.CpuNs - Begin.CpuNs;
        }
    }

    void Merge(const FPhysicalDuration& Other) noexcept
    {
        WallCount += Other.WallCount;
        WallNs += Other.WallNs;
        CpuCount += Other.CpuCount;
        CpuNs += Other.CpuNs;
    }
};

struct FPhysicalSample
{
    static constexpr std::uint64_t MaxTimedTensorQueries = 32;

    std::uint64_t Frame = 0, PublicationSerial = 0, WorldSerial = 0;
    std::uint64_t CcdIterations = 0, IntegrationSubsteps = 0, ComponentSweeps = 0, OwnerStaticQueries = 0;
    std::uint64_t TensorQueries = 0, TensorTimingAttempts = 0, TensorProviderSweeps = 0;
    std::uint64_t TensorCellsAfterBounds = 0, TensorSphereCellsAfterBounds = 0;
    FPhysicalDuration World, Tensor;
    bool InDirectTensorQuery = false;

    void BindWorld(std::uint64_t InFrame, std::uint64_t SerialBefore, std::uint64_t SerialAfter,
        bool SameFrame, std::uint64_t QueryBefore, std::uint64_t QueryAfter,
        std::uint64_t Iterations, std::uint64_t Sweeps) noexcept
    {
        if (!SameFrame || SerialAfter <= SerialBefore || SerialAfter - SerialBefore != 1 || QueryAfter < QueryBefore)
            return;
        Frame = InFrame;
        WorldSerial = SerialAfter;
        CcdIterations = Iterations;
        ComponentSweeps = Sweeps;
        OwnerStaticQueries = QueryAfter - QueryBefore;
    }

    void BindPublication(std::uint64_t Before, std::uint64_t After) noexcept
    {
        if (After > Before && After - Before == 1) PublicationSerial = After;
    }
};

struct FPhysicalCohort
{
    std::uint64_t Frames = 0, CcdIterations = 0, IntegrationSubsteps = 0, ComponentSweeps = 0;
    std::uint64_t OwnerStaticQueries = 0, TensorQueries = 0, TensorTimingAttempts = 0;
    std::uint64_t TensorProviderSweeps = 0, TensorCellsAfterBounds = 0, TensorSphereCellsAfterBounds = 0;
    FPhysicalDuration World, Tensor;

    void Add(const FPhysicalSample& Step) noexcept
    {
        ++Frames;
        CcdIterations += Step.CcdIterations;
        IntegrationSubsteps += Step.IntegrationSubsteps;
        ComponentSweeps += Step.ComponentSweeps;
        OwnerStaticQueries += Step.OwnerStaticQueries;
        TensorQueries += Step.TensorQueries;
        TensorTimingAttempts += Step.TensorTimingAttempts;
        TensorProviderSweeps += Step.TensorProviderSweeps;
        TensorCellsAfterBounds += Step.TensorCellsAfterBounds;
        TensorSphereCellsAfterBounds += Step.TensorSphereCellsAfterBounds;
        World.Merge(Step.World);
        Tensor.Merge(Step.Tensor);
    }
};

struct FPhysicalAudit
{
    FPhysicalCohort All, Slow;
    std::array<FPhysicalSample, 12> SlowWorldExamples{};
    std::size_t ExampleCount = 0;
    std::uint64_t Incomplete = 0;

    void Record(const FPhysicalSample* Sample, std::uint64_t Frame, bool SlowForward) noexcept
    {
        if (!Sample || Sample->Frame != Frame || !Sample->PublicationSerial || !Sample->WorldSerial)
        {
            ++Incomplete;
            return;
        }
        All.Add(*Sample);
        if (!SlowForward) return;
        Slow.Add(*Sample);
        if (!Sample->World.WallCount) return;

        if (ExampleCount < SlowWorldExamples.size())
        {
            SlowWorldExamples[ExampleCount++] = *Sample;
            return;
        }
        auto Smallest = std::min_element(SlowWorldExamples.begin(), SlowWorldExamples.end(),
            [](const FPhysicalSample& A, const FPhysicalSample& B) { return A.World.WallNs < B.World.WallNs; });
        if (Sample->World.WallNs > Smallest->World.WallNs) *Smallest = *Sample;
    }
};

// Linux implementation uses integer OS clocks. No floating point work is
// introduced into the native query or contact path.
FPhysicalClocks ReadLinuxPhysicalClocks() noexcept;
extern thread_local FPhysicalSample* ActivePhysicalSample;

class FScopedPhysicalSample
{
public:
    explicit FScopedPhysicalSample(FPhysicalSample* InSample) noexcept
        : Previous(ActivePhysicalSample), Sample(InSample)
    {
        ActivePhysicalSample = Sample;
        if (Sample) Begin = ReadLinuxPhysicalClocks();
    }

    ~FScopedPhysicalSample()
    {
        if (Sample) Sample->World.Add(Begin, ReadLinuxPhysicalClocks());
        ActivePhysicalSample = Previous;
    }

    FScopedPhysicalSample(const FScopedPhysicalSample&) = delete;
    FScopedPhysicalSample& operator=(const FScopedPhysicalSample&) = delete;

private:
    FPhysicalSample *Previous, *Sample;
    FPhysicalClocks Begin;
};

class FScopedDirectTensor
{
public:
    explicit FScopedDirectTensor(FPhysicalSample* InSample) noexcept
        : Sample(InSample && !InSample->InDirectTensorQuery ? InSample : nullptr)
    {
        if (!Sample) return;
        Sample->InDirectTensorQuery = true;
        ++Sample->TensorQueries;
        Timed = Sample->TensorTimingAttempts < FPhysicalSample::MaxTimedTensorQueries;
        if (Timed)
        {
            ++Sample->TensorTimingAttempts;
            Begin = ReadLinuxPhysicalClocks();
        }
    }

    ~FScopedDirectTensor() { Finish(); }

    void Finish() noexcept
    {
        if (!Sample) return;
        if (Timed) Sample->Tensor.Add(Begin, ReadLinuxPhysicalClocks());
        Sample->InDirectTensorQuery = false;
        Sample = nullptr;
    }

    FScopedDirectTensor(const FScopedDirectTensor&) = delete;
    FScopedDirectTensor& operator=(const FScopedDirectTensor&) = delete;

private:
    FPhysicalSample* Sample;
    FPhysicalClocks Begin;
    bool Timed = false;
};
}
