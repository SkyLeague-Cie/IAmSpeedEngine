#pragma once
#include "../InputAcquisitionWorker.h"
#if defined(_WIN32)
#include <Windows.h>

namespace Speed::Input::Windows
{
// A timed wait on a condition variable is rounded up to whole milliseconds and
// ends on a later timer tick: a one-millisecond cadence then runs about 600
// times per second. The high-resolution timer holds the requested cadence and
// sleeps between readings, without spinning.
class FPreciseCadenceWait final : public V2::IAcquisitionCadenceWait
{
public:
	// Null when Windows has no high-resolution timer (before Windows 10 1803):
	// the worker then keeps its usual wait.
	static std::unique_ptr<V2::IAcquisitionCadenceWait> Create()
	{
		std::unique_ptr<FPreciseCadenceWait> Wait(new FPreciseCadenceWait);
		if (!Wait->Timer || !Wait->Stopped) return {};
		return Wait;
	}
	~FPreciseCadenceWait() override
	{
		if (Timer) ::CloseHandle(Timer);
		if (Stopped) ::CloseHandle(Stopped);
	}
	FPreciseCadenceWait(const FPreciseCadenceWait&) = delete;
	FPreciseCadenceWait& operator=(const FPreciseCadenceWait&) = delete;
	bool WaitUntil(std::chrono::steady_clock::time_point Deadline) override
	{
		using FTimerTicks = std::chrono::duration<long long, std::ratio<1, 10000000>>;
		const auto Left = std::chrono::duration_cast<FTimerTicks>(Deadline - std::chrono::steady_clock::now());
		LARGE_INTEGER Due;
		Due.QuadPart = Left.count() > 0 ? -Left.count() : -1; // Negative: relative to now.
		if (!::SetWaitableTimer(Timer, &Due, 0, nullptr, nullptr, 0)) return false;
		const HANDLE Handles[] = {Stopped, Timer};
		const auto Result = ::WaitForMultipleObjects(2, Handles, 0, INFINITE);
		return Result == WAIT_OBJECT_0 || Result == WAIT_OBJECT_0 + 1;
	}
	// Stays signalled: a stop requested just before the wait is never missed.
	void Wake() override { ::SetEvent(Stopped); }
private:
	FPreciseCadenceWait()
		: Timer(::CreateWaitableTimerExW(nullptr, nullptr, 0x00000002 /* CREATE_WAITABLE_TIMER_HIGH_RESOLUTION */,
			TIMER_MODIFY_STATE | SYNCHRONIZE))
		, Stopped(::CreateEventW(nullptr, 1, 0, nullptr)) {}
	const HANDLE Timer;
	const HANDLE Stopped;
};
}
#endif
