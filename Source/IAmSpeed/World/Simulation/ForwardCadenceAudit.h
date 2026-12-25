#pragma once

#include "CanonicalPhysicsRate.h"
#include "ForwardCadencePhysicsAudit.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>

namespace Speed::ForwardCadence
{
inline double NowSeconds()
{
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

inline bool AboveStepBudget(double Seconds) { return Seconds > 1.0 / CanonicalPhysicsRateHz; }

struct FHistogram
{
    // Upper, exclusive edges in microseconds: 250..8000, then the
    // listed tail edges. The last bucket also covers very long stalls.
    static constexpr std::size_t LinearBins = 32;
    static constexpr double LinearWidthUs = 250.0;
    static constexpr std::array<double, 7> TailUs{16000, 32000, 64000, 128000, 256000, 512000, 1000000};
    std::array<std::uint64_t, LinearBins + TailUs.size() + 1> Bins{};
    std::uint64_t Count = 0, OverBudget = 0;
    double TotalUs = 0.0, MaxUs = 0.0;

    void Add(double Seconds)
    {
        const double Us = Seconds * 1e6;
        const auto Bin = Us < LinearBins * LinearWidthUs ? static_cast<std::size_t>(Us / LinearWidthUs)
            : LinearBins + std::size_t(std::upper_bound(TailUs.begin(), TailUs.end(), Us) - TailUs.begin());
        ++Bins[Bin];
        ++Count;
        if (AboveStepBudget(Seconds)) ++OverBudget;
        TotalUs += Us;
        MaxUs = std::max(MaxUs, Us);
    }
};

inline constexpr std::size_t PhaseCount = 9;

struct FPhaseStamp
{
    double Wall;
    std::optional<std::uint64_t> ThreadCpuNs;
};

FPhaseStamp NowLinuxPhaseStamp() noexcept;

// Boundaries 0..8 start the existing frame phases. Boundary 9 ends Finalize.
class FPhaseSample
{
public:
    explicit FPhaseSample(FPhaseStamp Begin) noexcept { Mark(0, Begin); }

    void Mark(std::size_t Boundary, FPhaseStamp Stamp) noexcept
    {
        if (Boundary != Size || Size >= Edges.size() || !std::isfinite(Stamp.Wall)
            || (Size && Stamp.Wall < Edges[Size - 1].Wall))
        {
            Valid = false;
            return;
        }
        Edges[Size++] = Stamp;
    }

    bool Complete() const noexcept { return Valid && Size == Edges.size(); }
    const FPhaseStamp& At(std::size_t Index) const noexcept { return Edges[Index]; }

private:
    std::array<FPhaseStamp, PhaseCount + 1> Edges{};
    std::size_t Size = 0;
    bool Valid = true;
};

struct FPhaseMetrics
{
    FHistogram Wall, ThreadCpu;
    double OffCpuTotalUs = 0.0, OffCpuMaxUs = 0.0;
    std::uint64_t OffCpuCount = 0, CpuExceedsWall = 0;

    void Add(const FPhaseStamp& Begin, const FPhaseStamp& End) noexcept
    {
        const double WallSeconds = End.Wall - Begin.Wall;
        Wall.Add(WallSeconds);
        if (!Begin.ThreadCpuNs || !End.ThreadCpuNs || *End.ThreadCpuNs < *Begin.ThreadCpuNs)
            return;
        const double CpuSeconds = double(*End.ThreadCpuNs - *Begin.ThreadCpuNs) * 1e-9;
        ThreadCpu.Add(CpuSeconds);
        if (CpuSeconds > WallSeconds)
        {
            ++CpuExceedsWall;
            return;
        }
        const double OffUs = (WallSeconds - CpuSeconds) * 1e6;
        ++OffCpuCount;
        OffCpuTotalUs += OffUs;
        OffCpuMaxUs = std::max(OffCpuMaxUs, OffUs);
    }
};

struct FPhaseAudit
{
    std::array<FPhaseMetrics, PhaseCount> All, Slow;
    std::uint64_t Incomplete = 0;

    void Record(const FPhaseSample* Sample, double Begin, double Complete) noexcept
    {
        if (!Sample || !Sample->Complete() || Sample->At(0).Wall != Begin
            || Sample->At(PhaseCount).Wall != Complete)
        {
            ++Incomplete;
            return;
        }
        const bool SlowStep = AboveStepBudget(Complete - Begin);
        for (std::size_t Phase = 0; Phase < PhaseCount; ++Phase)
        {
            All[Phase].Add(Sample->At(Phase), Sample->At(Phase + 1));
            if (SlowStep) Slow[Phase].Add(Sample->At(Phase), Sample->At(Phase + 1));
        }
    }
};

enum class EEnd { None, Deadline, WorkerClose, NoObservation, InvalidClock };

// One bounded window on the original owned simulation thread. The optional
// phase counters allocate once at configuration, before the worker starts.
class FWindow
{
public:
    void Configure(std::uint32_t InSeconds, bool EnablePhases = false, bool EnablePhysical = false)
    {
        *this = {};
        if (InSeconds <= 600) Seconds = InSeconds;
        if (Seconds && EnablePhases) PhaseAudit = std::make_unique<FPhaseAudit>();
        if (Seconds && EnablePhysical) PhysicalAudit = std::make_unique<FPhysicalAudit>();
    }
    bool Enabled() const { return Seconds != 0 && End == EEnd::None; }
    bool Configured() const { return Seconds != 0; }
    bool PhaseEnabled() const { return Enabled() && PhaseAudit != nullptr; }
    const FPhaseAudit* ReadPhaseAudit() const { return PhaseAudit.get(); }
    bool PhysicalEnabled() const { return Enabled() && PhysicalAudit != nullptr; }
    const FPhysicalAudit* ReadPhysicalAudit() const { return PhysicalAudit.get(); }

    void AtInputReadiness(std::uint64_t Frame, double Now, bool Waiting)
    {
        if (!Observe(Now)) return;
        if (Wait && Wait->Frame != Frame) CloseWait(Now, false);
        if (Waiting)
        {
            if (!Wait) Wait = FPoint{Frame, Now};
        }
        else CloseWait(Now, true);
    }

    // A structural round or a pause is its own segment, outside ordinary
    // cadence. Input starvation inside normal play remains in CommitGap.
    void Interrupt(double Now)
    {
        if (!Began || !Observe(Now)) return;
        CloseWait(Now, false);
        PreviousCommit.reset();
    }

    void RecordStep(std::uint64_t Frame, double Begin, double Complete, bool Success, bool Neutral,
        const FPhaseSample* Phases = nullptr, const FPhysicalSample* Physical = nullptr,
        std::optional<std::uint32_t> ConsumedDeltaBits = std::nullopt)
    {
        if (!Observe(Begin)) return;
        if (!Neutral) ++ForwardAttempts;
        if (!Observe(Complete)) return;
        if (!Success || Neutral)
        {
            PreviousCommit.reset();
            if (Neutral) NeutralSteps += Success;
            else ++ForwardFailed;
            return;
        }

        const double Duration = Complete - Begin;
        Step.Add(Duration);
        if (ConsumedDeltaBits)
        {
            if (ConsumedStepSamples == 0) MinConsumedDeltaBits = MaxConsumedDeltaBits = *ConsumedDeltaBits;
            MinConsumedDeltaBits = std::min(MinConsumedDeltaBits, *ConsumedDeltaBits);
            MaxConsumedDeltaBits = std::max(MaxConsumedDeltaBits, *ConsumedDeltaBits);
            ++ConsumedStepSamples;
        }
        if (PhaseAudit) PhaseAudit->Record(Phases, Begin, Complete);
        if (PhysicalAudit) PhysicalAudit->Record(Physical, Frame, AboveStepBudget(Duration));
        if (PreviousCommit && Frame > PreviousCommit->Frame && Frame - PreviousCommit->Frame == 1)
            CommitGap.Add(Complete - PreviousCommit->Time);
        if (Step.Count == 1) FirstCommittedFrame = Frame;
        LastCommittedFrame = Frame;
        PreviousCommit = FPoint{Frame, Complete};
    }

    void Finish(double Now)
    {
        if (!Enabled()) return;
        if (!Began) { End = EEnd::NoObservation; return; }
        if (Observe(Now)) Seal(Now, EEnd::WorkerClose);
    }

    EEnd End = EEnd::None;
    FHistogram Step, CommitGap, InputWait;
    std::uint64_t ForwardAttempts = 0, ForwardFailed = 0, NeutralSteps = 0;
    std::uint64_t ConsumedStepSamples = 0;
    std::uint32_t MinConsumedDeltaBits = 0, MaxConsumedDeltaBits = 0;
    std::uint64_t FirstCommittedFrame = 0, LastCommittedFrame = 0, InterruptedWaits = 0;
    double StartSeconds = 0.0, EndSeconds = 0.0, InterruptedWaitSeconds = 0.0;

private:
    struct FPoint { std::uint64_t Frame; double Time; };

    bool Observe(double Now)
    {
        if (!Enabled()) return false;
        if (!std::isfinite(Now) || (Began && Now < LastSeconds))
        {
            Seal(LastSeconds, EEnd::InvalidClock);
            return false;
        }
        if (!Began)
        {
            Began = true;
            StartSeconds = Now;
        }
        const double Deadline = StartSeconds + Seconds;
        if (Now >= Deadline)
        {
            Seal(Deadline, EEnd::Deadline);
            return false;
        }
        LastSeconds = Now;
        return true;
    }

    void CloseWait(double Now, bool Ready)
    {
        if (!Wait) return;
        const double Duration = Now - Wait->Time;
        if (Ready) InputWait.Add(Duration);
        else { ++InterruptedWaits; InterruptedWaitSeconds += Duration; }
        Wait.reset();
    }

    void Seal(double Now, EEnd Reason)
    {
        CloseWait(Now, false);
        EndSeconds = Now;
        End = Reason;
    }

    std::uint32_t Seconds = 0;
    double LastSeconds = 0.0;
    bool Began = false;
    std::optional<FPoint> Wait, PreviousCommit;
    std::unique_ptr<FPhaseAudit> PhaseAudit;
    std::unique_ptr<FPhysicalAudit> PhysicalAudit;
};

void LogWindow(const FWindow&, std::uint32_t Driver, std::uint64_t Worker);
}
