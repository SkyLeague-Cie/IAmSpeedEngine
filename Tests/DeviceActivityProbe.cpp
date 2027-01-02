#include "IAmSpeed/Input/DeviceActivityPolicy.h"
#include <cstdlib>
#include <iostream>
#include <algorithm>
using namespace Speed::Input;
static unsigned Checks = 0;
static void Check(bool Value, const char* What) { ++Checks; if (!Value) { std::cerr << "FAIL " << What << '\n'; std::exit(1); } }
static FDeviceId Id(std::uint8_t N) { FDeviceId R{}; R[0] = N; return R; }
static FActivityConfig Config(FFrameNumber Residence = 0) { return {{.20f,.15f,.10f},{.08f,.05f,.04f},Residence,8,EDeviceKind::Gamepad}; }
static std::vector<FDiscoveredDevice> Devices() { return {{Id(1),1,2,true},{Id(2),1,1,true},{Id(3),1,2,true}}; }
static FActivityState Button(bool Held) { FActivityState S; S.Buttons[0] = Held; return S; }
int main()
{
    for (bool Reverse : {false,true})
    {
        auto C=Config(); C.StartupPreferredKind=EDeviceKind::Gamepad;
        C.RetainSameKindOwner=true; C.GamepadPriority=true;
        FDeviceActivityPolicy P(C);auto D=Devices();if(Reverse)std::reverse(D.begin(),D.end());P.Sync(D);
        for(std::uint8_t N:std::array<std::uint8_t,3>{1,2,3})P.Observe(Id(N),1,100,{});
        Check(P.Decide(0)->Id==Id(1), "idle readable pad retains startup preference");
        P.Observe(Id(2),1,101,Button(true));
        Check(P.Decide(1)->Id==Id(2), "real keyboard press is usable with readable idle pads connected");
        P.Observe(Id(2),1,102,Button(false));
        Check(P.Decide(2)->Id==Id(2), "keyboard release does not switch back to a merely readable pad");
        P.Observe(Id(1),1,103,Button(true));
        Check(P.Decide(3)->Id==Id(1), "new real pad command can reclaim keyboard owner");
        P.Observe(Id(1),1,104,Button(false));P.Observe(Id(2),1,105,Button(true));
        Check(P.Decide(4)->Id==Id(2), "second keyboard command is not permanently suppressed by pad priority");
        P.Observe(Id(2),1,106,Button(false));P.Decide(5);
        if(Reverse){P.Observe(Id(2),1,107,Button(true));P.Observe(Id(1),1,107,Button(true));}
        else{P.Observe(Id(1),1,107,Button(true));P.Observe(Id(2),1,107,Button(true));}
        Check(P.Decide(6)->Id==Id(1), "simultaneous real claims prefer gamepad independently of observe order");
        P.SetLock(Id(1));P.Observe(Id(2),1,108,Button(false));P.Observe(Id(2),1,109,Button(true));
        Check(P.Decide(7)->Id==Id(1), "explicit owner lock still fences keyboard takeover");
        P.SetLock(std::nullopt);Check(P.Decide(8)->Id==Id(1), "unlock never replays the suppressed keyboard claim");
    }
	// A respawn constructs a new activity policy, while the warm catalogue
	// still exposes both a physical controller and its virtual gamepad.
	for (unsigned Session = 0; Session < 2; ++Session)
	{
		auto C = Config(); C.StartupPreferredKind = EDeviceKind::Gamepad;
		C.RetainSameKindOwner = true;
		FDeviceActivityPolicy P(C); P.Sync(Devices());
		P.Observe(Id(1),1,100,{}); P.Observe(Id(2),1,100,{}); P.Observe(Id(3),1,100,{});
		Check(P.Decide(0)->Id == Id(1), "fresh session selects a readable startup pad");
		FActivityState AcceleratorState; AcceleratorState.Axes[1] = 1;
		P.Observe(Id(3),1,101,AcceleratorState);
		Check(P.Decide(1)->Id == Id(3), "actual throttle can replace an idle startup pad after respawn");
		P.Observe(Id(1),1,102,AcceleratorState);
		Check(P.Decide(2)->Id == Id(3), "mirror cannot steal after the real activity claim");
		P.Observe(Id(2),1,103,Button(true));
		Check(P.Decide(3)->Id == Id(2), "keyboard still reclaims after respawn");
		P.Observe(Id(3),1,104,{}); P.Decide(4);
		P.Observe(Id(3),1,105,AcceleratorState);
		Check(P.Decide(5)->Id == Id(3), "gamepad reclaims from keyboard on fresh throttle");
		P.SetPaused(true); Check(!P.Decide(6), "claimed pad neutral while paused");
		P.SetPaused(false); P.Observe(Id(3),1,106,AcceleratorState);
		Check(P.Decide(7)->Id == Id(3), "held owner resumes on real baseline");
		P.SetLock(Id(1));
		Check(P.Decide(8)->Id == Id(1), "explicit same-kind lock remains authoritative");
	}

	// Product priority must retain a claimed pad, not an arbitrary readable
	// startup mirror. Repeat with a fresh policy as on first spawn/respawn.
	for (unsigned Session = 0; Session < 2; ++Session)
	{
		auto C = Config(30); C.StartupPreferredKind = EDeviceKind::Gamepad;
		C.RetainSameKindOwner = true; C.GamepadPriority = true;
		FDeviceActivityPolicy P(C); auto D = Devices(); P.Sync(D);
		for (auto N : {1,2,3}) P.Observe(Id(static_cast<std::uint8_t>(N)),1,100,{});
		Check(P.Decide(0)->Id == Id(1), "priority startup pad is readable before any real command");
		FActivityState ThrottleState; ThrottleState.Axes[1] = 1;
		P.Observe(Id(3),1,101,ThrottleState);
		Check(P.Decide(1)->Id == Id(3), "priority real throttle replaces the provisional startup mirror");
		P.Observe(Id(1),1,102,ThrottleState);
		Check(P.Decide(2)->Id == Id(3), "priority claimed pad rejects later mirrored throttle");
		P.Observe(Id(2),1,103,Button(true));
		Check(P.Decide(3)->Id == Id(3), "configured residence still consumes a temporarily suppressed keyboard claim");
		P.SetPaused(true); Check(!P.Decide(4), "priority claimed pad stays neutral while paused");
		P.SetPaused(false);
		P.Observe(Id(1),1,104,{}); P.Observe(Id(2),1,104,Button(true)); P.Observe(Id(3),1,104,ThrottleState);
		Check(P.Decide(5)->Id == Id(3), "priority fresh held resume preserves the claimed pad");
		D[2].Connected = false; P.Sync(D);
		Check(P.Decide(6)->Id == Id(1), "priority removal falls back to another readable pad");
		D[2].Connected = true; D[2].Revision = 2; P.Sync(D);
		Check(P.Decide(7)->Id == Id(1), "priority reconnected pad needs a new revision baseline");
		Check(!P.Observe(Id(3),1,105,ThrottleState), "priority rejects the former lifecycle revision");
		P.Observe(Id(3),2,106,ThrottleState);
		Check(P.Decide(8)->Id == Id(1), "priority held reconnect baseline does not invent an activity claim");
		P.Observe(Id(3),2,107,{}); P.Observe(Id(3),2,108,ThrottleState);
		Check(P.Decide(9)->Id == Id(3), "priority new revision throttle replaces a provisional fallback without residence delay");
		P.Observe(Id(1),1,109,ThrottleState);
		Check(P.Decide(10)->Id == Id(3), "priority new revision claim is stable against the mirror");
		P.ResetDevice(Id(1)); P.ResetDevice(Id(3));
		Check(P.Decide(11)->Id == Id(2), "priority unreadable pads leave the keyboard usable");
		P.Observe(Id(2),1,110,Button(false)); P.Observe(Id(2),1,111,Button(true));
		Check(P.Decide(12)->Id == Id(2), "priority fresh keyboard command works while pads are unreadable");
		P.Observe(Id(3),2,112,ThrottleState);
		Check(P.Decide(13)->Id == Id(2), "readable held pad baseline cannot override a real keyboard owner");
		D[0].Connected = D[2].Connected = false; P.Sync(D);
		Check(P.Decide(14)->Id == Id(2), "priority no-pad fallback keeps the readable keyboard");
		P.SetLock(Id(8)); Check(!P.Decide(15), "priority unavailable explicit lock remains neutral");
		P.SetLock(std::nullopt); Check(P.Decide(16)->Id == Id(2), "priority unlocking restores readable keyboard fallback");
	}
	{
		auto C = Config(30); C.StartupPreferredKind = EDeviceKind::Gamepad;
		C.RetainSameKindOwner = true; C.GamepadPriority = true;
		FDeviceActivityPolicy P(C); auto D = Devices(); D[0].Connected = D[2].Connected = false; P.Sync(D);
		P.Observe(Id(2),1,1,{}); P.Observe(Id(2),1,2,Button(true));
		Check(P.Decide(0)->Id == Id(2), "priority initial keyboard activity is usable without pads");
		D[0].Connected = D[2].Connected = true; P.Sync(D);
		P.Observe(Id(1),1,3,{}); P.Observe(Id(3),1,3,{});
		Check(P.Decide(1)->Id == Id(2), "late readable pad does not exclude an already active keyboard");
		FActivityState ThrottleState; ThrottleState.Axes[1] = 1;
		P.Observe(Id(3),1,4,ThrottleState); P.Observe(Id(2),1,5,Button(false)); P.Observe(Id(2),1,6,Button(true));
		Check(P.Decide(2)->Id == Id(2), "newer real keyboard activity remains eligible beside a late pad");
	}
	Check(FDeviceActivityPolicy::ValidConfig(Config()), "explicit candidate config valid");
	{
		auto C=Config(3); C.RetainSameKindOwner=true;
		FDeviceActivityPolicy P(C); P.Sync(Devices());
		for (auto N : {1,2,3}) P.Observe(Id(static_cast<std::uint8_t>(N)),1,1,{});
		P.Observe(Id(1),1,2,Button(true));
		Check(P.Decide(0)->Id==Id(1), "first gamepad claims owner");
		P.Observe(Id(3),1,3,Button(true));
		Check(P.Decide(1)->Id==Id(1), "mirrored gamepad cannot steal during residence");
		P.Observe(Id(3),1,4,Button(false)); P.Decide(2); P.Decide(3);
		P.Observe(Id(3),1,5,Button(true));
		Check(P.Decide(4)->Id==Id(1), "mirrored gamepad cannot steal after residence");
		P.Observe(Id(2),1,5,Button(true));
		Check(P.Decide(5)->Id==Id(2), "suppressed pad stamp does not block keyboard handoff");
		P.Observe(Id(1),1,6,Button(false)); P.Decide(6);
		P.Observe(Id(1),1,7,Button(true));
		Check(P.Decide(7)->Id==Id(2), "kind change observes minimum residence");
		P.Observe(Id(1),1,8,Button(false)); P.Decide(8);
		P.Observe(Id(1),1,9,Button(true));
		Check(P.Decide(9)->Id==Id(1), "gamepad activity reclaims from keyboard");
		auto D=Devices(); D[0].Connected=false; P.Sync(D);
		P.Observe(Id(3),1,10,Button(false)); Check(!P.Decide(10), "disconnected owner neutral");
		P.Observe(Id(3),1,11,Button(true));
		Check(P.Decide(11)->Id==Id(3), "other gamepad takes over after disconnect");
		P.SetPaused(true); Check(!P.Decide(12), "pause neutralizes retained owner");
		P.SetPaused(false); P.Observe(Id(3),1,12,Button(true));
		Check(P.Decide(13)->Id==Id(3), "fresh held reading resumes owner");
		P.SetLock(Id(1)); Check(!P.Decide(14), "absent explicit lock outranks policy");
		D[0].Connected=true; D[0].Revision=2; P.Sync(D); P.Observe(Id(1),2,13,Button(true));
		Check(P.Decide(15)->Id==Id(1), "lock selects reconnected owner on real reading");
	}
	{
		auto C=Config(); C.RetainSameKindOwner=true;
		FDeviceActivityPolicy P(C); P.Sync(Devices());
		P.Observe(Id(1),1,1,{}); P.Observe(Id(3),1,1,{});
		P.Observe(Id(1),1,2,Button(true)); Check(P.Decide(0)->Id==Id(1), "revision fixture owner");
		auto D=Devices(); D[0].Revision=2; P.Sync(D);
		P.Observe(Id(3),1,3,Button(true));
		Check(P.Decide(1)->Id==Id(3), "unread new revision cannot retain owner");
	}
	{
		auto C = Config(30); C.StartupPreferredKind = EDeviceKind::Gamepad;
		Check(FDeviceActivityPolicy::ValidConfig(C), "configured startup preference valid");
		FDeviceActivityPolicy P(C); P.Sync(Devices());
		Check(!P.Decide(0), "discovery without a real reading cannot select a startup owner");
		P.Observe(Id(2),1,1,{}); P.Observe(Id(3),1,1,Button(true));
		Check(P.Decide(1)->Id == Id(3), "first readable gamepad owns even if already held");
		P.Observe(Id(1),1,2,{}); P.Observe(Id(2),1,2,Button(true));
		Check(P.Decide(2)->Id == Id(2), "fresh keyboard activity switches immediately after startup owner");
		auto D = Devices(); D[1].Connected = false; P.Sync(D);
		Check(!P.Decide(3), "lost owner neutral without another startup fallback");
		D[1].Connected = true; D[1].Revision = 2; P.Sync(D);
		P.Observe(Id(2),2,3,Button(true));
		Check(P.Decide(4)->Id == Id(2), "held owner resumes on real reconnect reading");
		P.SetPaused(true); Check(!P.Decide(5), "startup owner pause neutral");
		P.SetPaused(false); P.Observe(Id(2),2,4,Button(true));
		Check(P.Decide(6)->Id == Id(2), "paused owner resumes from fresh held reading");
		P.SetLock(Id(8)); Check(!P.Decide(7), "absent explicit lock blocks startup fallback");
	}
	{
		auto C = Config(); C.StartupPreferredKind = EDeviceKind::Gamepad;
		FDeviceActivityPolicy P(C); P.Sync(Devices()); P.Observe(Id(2),1,1,{});
		Check(P.Decide(0)->Id == Id(2), "keyboard fallback when connected gamepads have no reading");
		FDeviceActivityPolicy Empty(C); Empty.Sync({});
		Check(!Empty.Decide(0), "no discovered device remains neutral");
		FDeviceActivityPolicy Active(C); Active.Sync(Devices());
		Active.Observe(Id(2),1,1,{}); Active.Observe(Id(1),1,1,{});
		Active.Observe(Id(2),1,2,Button(true));
		Check(Active.Decide(0)->Id == Id(2), "real activity wins over startup kind preference");
	}
	for (float Invalid : {0.f, -1.f, std::numeric_limits<float>::quiet_NaN(), 2.f})
	{ auto C = Config(); C.Stick.Delta = Invalid; Check(!FDeviceActivityPolicy::ValidConfig(C), "invalid delta rejected"); }
	for (bool Reverse : {false,true})
	{
		FDeviceActivityPolicy P(Config()); P.Sync(Devices());
		for (auto N : {1,2,3}) P.Observe(Id(static_cast<std::uint8_t>(N)),1,1,{});
		Check(!P.Decide(0), "startup no activity has no implicit default");
		P.Observe(Id(Reverse ? 2 : 1),1,2,Button(true)); P.Observe(Id(Reverse ? 1 : 2),1,2,Button(true));
		Check(P.Decide(1)->Id == Id(1), "simultaneous tie stable ID independent of observe order");
		P.Observe(Id(1),1,3,Button(false)); P.Observe(Id(2),1,3,Button(false));
		Check(P.Decide(2)->Id == Id(1), "releases do not reclaim");
		P.Observe(Id(2),1,4,Button(true)); Check(P.Decide(3)->Id == Id(2), "new press claims");
		P.Observe(Id(2),1,5,Button(false)); P.Observe(Id(1),1,6,Button(true)); P.Observe(Id(2),1,6,Button(true));
		Check(P.Decide(4)->Id == Id(2), "tie retains current even if ID larger");
		P.Observe(Id(3),1,5,Button(true)); Check(P.Decide(5)->Id == Id(2), "delayed older activity cannot reclaim");
		P.SetLock(Id(3)); Check(P.Decide(6)->Id == Id(3), "lock exact same-kind device");
		P.Observe(Id(1),1,7,Button(false)); P.Observe(Id(1),1,8,Button(true));
		Check(P.Decide(7)->Id == Id(3), "lock suppresses other device");
		P.SetLock(std::nullopt); Check(P.Decide(8)->Id == Id(3), "unlock does not replay suppressed activity");
		auto D = Devices(); D[2].Connected = false; P.SetLock(Id(3)); P.Sync(D);
		Check(!P.Decide(9), "disconnected locked device neutral without fallback");
		D[2].Connected = true; D[2].Revision = 2; P.Sync(D); P.Observe(Id(3),2,10,Button(true));
		Check(P.Decide(10)->Id == Id(3), "locked reconnect held baseline");
		P.SetPaused(true); Check(!P.Decide(11), "pause neutral");
		P.SetPaused(false); P.Observe(Id(3),2,11,Button(true)); Check(P.Decide(12)->Id == Id(3), "resume remembers lock without fake activity");
		P.SetLock(Id(8)); Check(!P.Decide(13), "absent lock neutral");
	}
	{
		FDeviceActivityPolicy P(Config()); P.Sync(Devices()); P.Observe(Id(1),1,1,{}); P.Observe(Id(2),1,1,{});
		P.Observe(Id(2),1,2,Button(true)); P.Decide(0);
		std::uint64_t Stamp=3; FFrameNumber Frame=1; FActivityState S;
		for (float Drift : {.01f,.14f,.16f,.19f,.16f,.14f,0.f})
		{ S.Axes[2]=Drift; P.Observe(Id(1),1,Stamp++,S); Check(P.Decide(Frame++)->Id == Id(2), "drift and hysteresis band never claim"); }
		S.Axes[2]=.3f; P.Observe(Id(1),1,Stamp++,S); Check(P.Decide(Frame++)->Id == Id(1), "intentional stick enter claims");
		P.Observe(Id(2),1,Stamp++,{}); P.Observe(Id(2),1,Stamp++,Button(true)); P.Decide(Frame++);
		for (float Value : {.3f,.31f,.32f,.29f})
		{ S.Axes[2]=Value; P.Observe(Id(1),1,Stamp++,S); Check(P.Decide(Frame++)->Id == Id(2), "held active stick minor drift cannot refresh activity"); }
		S.Axes[2]=-.4f; P.Observe(Id(1),1,Stamp++,S); Check(P.Decide(Frame++)->Id == Id(1), "deliberate direction change claims");
		Check(!P.Observe(Id(1),0,Stamp++,S), "stale lifecycle revision rejected");
		S.Axes[0]=std::numeric_limits<float>::quiet_NaN(); Check(!P.Observe(Id(1),1,Stamp++,S), "nonfinite raw reading rejected");
	}
	{
		FDeviceActivityPolicy P(Config(3)); P.Sync(Devices()); P.Observe(Id(1),1,1,{}); P.Observe(Id(2),1,1,{});
		P.Observe(Id(1),1,2,Button(true)); P.Decide(0); P.Observe(Id(2),1,3,Button(true));
		Check(P.Decide(1)->Id == Id(1), "configured residence suppresses switch"); P.Decide(2);
		Check(P.Decide(3)->Id == Id(1), "suppressed activity not delayed until residence expires");
		P.Observe(Id(2),1,4,{}); P.Observe(Id(2),1,5,Button(true)); Check(P.Decide(4)->Id == Id(2), "fresh eligible activity after residence");
		P.SetLock(Id(1)); Check(P.Decide(4)->Id == Id(2), "same-frame decision replay immutable");
		Check(!P.Decide(6) && P.IsFailed(), "gapped policy decision fails explicitly");
	}
	{
		FDeviceActivityPolicy P(Config()); P.Sync(Devices()); FActivityState Held; Held.Axes[0]=1; Held.Buttons[0]=true;
		P.Observe(Id(1),1,1,Held); Check(!P.Decide(0), "held initial state is not an activity edge");
		P.Observe(Id(2),1,1,{}); P.Observe(Id(2),1,2,Button(true)); P.Decide(1);
		FActivityState S; S.Axes[0]=.05f; P.Observe(Id(1),1,3,S); P.Decide(2);
		S.Axes[0]=.079f; P.Observe(Id(1),1,4,S); Check(P.Decide(3)->Id==Id(2),"trigger below enter does not claim");
		S.Axes[0]=.08f; P.Observe(Id(1),1,5,S); Check(P.Decide(4)->Id==Id(1),"trigger exact enter claims after rearm");
		P.Observe(Id(2),1,6,{}); P.Observe(Id(2),1,7,Button(true)); P.Decide(5);
		S.Axes[0]=.10f; P.Observe(Id(1),1,8,S); Check(P.Decide(6)->Id==Id(2),"trigger subdelta does not reclaim");
		S.Axes[0]=.13f; P.Observe(Id(1),1,9,S); Check(P.Decide(7)->Id==Id(1),"trigger delta from last activity anchor claims");
		P.Observe(Id(2),1,10,{}); P.Observe(Id(2),1,11,Button(true)); P.Decide(8);
		S.Axes[2]=.15f; S.Axes[3]=.15f; P.Observe(Id(1),1,12,S); Check(P.Decide(9)->Id==Id(1),"radial diagonal stick enters despite each component below threshold");
		auto C=Config(); C.MaximumDevices=1; FDeviceActivityPolicy Limited(C);
		Check(!Limited.Sync(Devices()) && Limited.IsFailed(),"candidate budget fails closed");
	}
	for (bool Remove : {false,true}) for (bool Reverse : {false,true})
		for (std::uint64_t Stamp : {90ull,100ull,110ull})
	{
		FDeviceActivityPolicy P(Config()); auto D=Devices();
		if (Reverse) std::reverse(D.begin(),D.end());
		P.Sync(D); for (std::uint8_t N : std::array<std::uint8_t,3>{1,2,3}) P.Observe(Id(N),1,1,{});
		P.Observe(Id(1),1,100,Button(true)); Check(P.Decide(0)->Id==Id(1),"removed-current fixture claims global timestamp100");
		for (auto& Device : D) if (Device.Id==Id(1)) Device.Connected=false;
		if (Remove) D.erase(std::remove_if(D.begin(),D.end(),[](const auto& Device) { return Device.Id==Id(1); }),D.end());
		P.Sync(D);
		P.Observe(Id(Reverse?3:2),1,Stamp,Button(true)); P.Observe(Id(Reverse?2:3),1,Stamp,Button(true));
		const auto Choice=P.Decide(1);
		Check(Stamp<100 ? !Choice : Choice && Choice->Id==Id(2),"removed current: older neutral, equal/newer stable lowest ID");
		const auto Replay=P.Decide(1);
		Check(Stamp<100 ? !Replay : Replay && Replay->Id==Id(2),"removed-current boundary choice replay unchanged");
	}
	{
		// The press receipt names a new button press only: not an axis, a button
		// already held, a relayed claim or a decision without activity.
		FDeviceActivityPolicy P(Config()); P.Sync(Devices());
		P.Observe(Id(1),1,1,{}); P.Observe(Id(2),1,1,{}); P.Decide(0);
		Check(!P.SelectedByPress(), "no activity gives no press receipt");
		P.Observe(Id(2),1,2,Button(true));
		Check(P.Decide(1)->Id==Id(2) && P.SelectedByActivity() && P.SelectedByPress(), "a new button press gives both receipts");
		P.Observe(Id(2),1,3,Button(true));
		Check(P.Decide(2)->Id==Id(2) && !P.SelectedByPress(), "a held button gives no second receipt");
		FActivityState Held=Button(true); P.ResetDevice(Id(1)); P.Observe(Id(1),1,4,Held); P.Decide(3);
		Held.Axes[2]=.9f; P.Observe(Id(1),1,5,Held);
		Check(P.Decide(4)->Id==Id(1) && P.SelectedByActivity() && !P.SelectedByPress(), "a stick beside a held button is not a press");
		P.Observe(Id(2),1,6,{},true);
		Check(P.Decide(5)->Id==Id(2) && P.SelectedByActivity() && !P.SelectedByPress(), "a relayed claim is not a press");
		P.Observe(Id(1),1,7,{}); P.Observe(Id(1),1,8,Button(true)); P.ResetDevice(Id(1)); P.Decide(6);
		Check(!P.SelectedByPress(), "a reset device keeps no press receipt");
	}
	std::cout << "PASS DeviceActivityProbe checks=" << Checks << '\n';
}
