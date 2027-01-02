#include "WindowsDiscoveryFakes.h"
#include "IAmSpeed/Input/Windows/GameInputWarmContext.h"
#include "IAmSpeed/Input/Windows/GameInputSelectedSource.h"
#include "IAmSpeed/Input/Windows/GameInputRawAcquisition.h"
#include "IAmSpeed/Input/InputProducerV2.h"
using Speed::Input::Windows::FGameInputSelectedSource;
class HistoryApi final : public DiscoveryApi
{
public:
	std::map<IGameInputDevice*, std::vector<ComPtr<FakeReading>>> History;
	std::map<IGameInputDevice*, bool> ReadDisconnected;
	std::map<IGameInputDevice*, unsigned> DeviceCalls;
	struct Subscriber { IGameInputDevice* Device; void* Context; GameInputReadingCallback Function; };
	std::map<GameInputCallbackToken, Subscriber> Subscribers;
	GameInputCallbackToken NextToken = 100;
	// The OS keeps a few seconds of history: after that silence, the previous
	// reading is gone when the next one arrives.
	void SampleAfterSilence(FakeDevice* D, std::uint64_t Stamp, bool Held, float Stick = 0)
	{ History[D].clear(); Sample(D, Stamp, Held, Stick); }
	HRESULT STDMETHODCALLTYPE RegisterReadingCallback(IGameInputDevice* D, GameInputKind, void* Data,
		GameInputReadingCallback Function, GameInputCallbackToken* Token) override
	{ *Token = ++NextToken; Subscribers[*Token] = {D, Data, Function}; return S_OK; }
	bool STDMETHODCALLTYPE UnregisterCallback(GameInputCallbackToken Token) override
	{ return Subscribers.erase(Token) ? true : FakeApi::UnregisterCallback(Token); }
	void Sample(FakeDevice* D, std::uint64_t Stamp, bool Held, float Stick = 0)
	{
		ComPtr<FakeReading> R; R.Attach(new FakeReading); R->Stamp = Stamp; R->ObservedDevice = D;
		if (D->Info.supportedInput & GameInputKindKeyboard)
		{ if (Held) { GameInputKeyState K{}; K.virtualKey = 'W'; K.scanCode=0x11; R->Keys.push_back(K); } }
		else { R->Pad.buttons = Held ? GameInputGamepadA : GameInputGamepadNone; R->Pad.leftThumbstickX = Stick; R->Pad.rightTrigger = Held ? 1.f : 0.f; }
		History[D].push_back(R);
		const auto Listening = Subscribers;
		for (const auto& Item : Listening)
			if (Item.second.Device == D) Item.second.Function(Item.first, Item.second.Context, R.Get());
	}
	HRESULT STDMETHODCALLTYPE GetCurrentReading(GameInputKind, IGameInputDevice* D, IGameInputReading** Out) override
	{
		++ReadCalls; ++CurrentCalls; *Out = nullptr;
		++DeviceCalls[D]; if (ReadDisconnected[D]) return GAMEINPUT_E_DEVICE_DISCONNECTED;
		const auto& H = History[D]; if (H.empty()) return GAMEINPUT_E_READING_NOT_FOUND;
		*Out = H.back().Get(); (*Out)->AddRef(); return S_OK;
	}
	HRESULT STDMETHODCALLTYPE GetNextReading(IGameInputReading* Previous, GameInputKind, IGameInputDevice* D, IGameInputReading** Out) override
	{
		++ReadCalls; ++NextCalls; *Out = nullptr;
		++DeviceCalls[D]; if (ReadDisconnected[D]) return GAMEINPUT_E_DEVICE_DISCONNECTED;
		const auto& H = History[D];
		for (std::size_t I = 0; I < H.size(); ++I) if (H[I].Get() == Previous)
		{
			if (I + 1 == H.size()) return GAMEINPUT_E_READING_NOT_FOUND;
			*Out = H[I+1].Get(); (*Out)->AddRef(); return S_OK;
		}
		return GAMEINPUT_E_REFERENCE_READING_TOO_OLD;
	}
};
static FActivityConfig Config() { return {{.20f,.15f,.10f},{.08f,.05f,.04f},0,8,EDeviceKind::Gamepad}; }
static std::unique_ptr<FGameInputSelectedSource> Source(HistoryApi* Api)
{
	std::array<bool,ActionCount> Digital{}; Digital[3]=true;
	return FGameInputSelectedSource::CreateAutomatic(Api,601,Digital,
		[](const FDeviceState& S,FActionValues& V) { V[Brake]=S.VirtualKeys['W']?255:0; V[3]=S.VirtualKeys['W']?1:0; return true; },
		[](const FDeviceState& S,FActionValues& V) { V[Throttle]=(S.GamepadButtons&GameInputGamepadA)?255:0; V[3]=(S.GamepadButtons&GameInputGamepadA)?1:0; return true; },Config());
}
// A device left alone longer than the OS history: its next press must reach the
// journal, and no idle device may take the hand. Both compositions of the host:
// one keyboard, and the typed desktop.
static void FirstPressAfterSilence(bool Desktop)
{
	using namespace Speed::Input::Windows; using namespace Speed::Input::V2;
	ComPtr<HistoryApi> Api; Api.Attach(new HistoryApi);
	auto Pad = MakeDevice(1); auto Keyboard = MakeDevice(2, GameInputKindKeyboard);
	Api->Initial = {{Pad,1,true},{Keyboard,1,true}};
	Api->Sample(Pad.Get(),100,false); Api->Sample(Keyboard.Get(),100,false);
	auto Policy = Config(); Policy.StartupPreferredKind = EDeviceKind::Gamepad;
	Policy.GamepadPriority = true; Policy.RetainSameKindOwner = true;
	const std::uint64_t Session = Desktop ? 993 : 992;
	auto Journal = std::make_shared<FRawAcquisitionJournal>(Session);
	FGameInputRawAcquisition Owner(FGameInputSelectedSource::CreateRaw(Api.Get(),Session,Policy,true),Journal,Desktop);
	const auto KeyKind = Desktop ? ERawDeviceKind::Desktop : ERawDeviceKind::Keyboard;
	const auto Last = [&] { const auto B = Journal->ReadControlBaseline(); Check(bool(B),"a current state exists"); return B->State; };
	const auto Held = [](const FAcquiredRawState& R, ERawControlKind Kind, std::uint16_t Code)
	{
		for (std::size_t I = 0; I < R.State.Count; ++I)
			if (R.State.Values[I].Control.Kind == Kind && R.State.Values[I].Control.Code == Code) return R.State.Values[I].Value != 0;
		return false;
	};
	const auto W = [&](const FAcquiredRawState& R) { return Held(R,ERawControlKind::KeyboardUsage,0x1a); };
	const auto South = [&](const FAcquiredRawState& R) { return Held(R,ERawControlKind::PadButton,std::uint16_t(EPadButton::South)); };
	Check(Owner.Pump()==ERawPumpResult::Installed && Last().Kind==ERawDeviceKind::Gamepad && !Last().SelectedByPress,
		"the idle pad starts as the owner, without a press receipt");
	Api->Sample(Keyboard.Get(),101,true); Owner.Pump(); auto R = Last();
	Check(R.Kind==KeyKind && R.FreshBaseline && W(R) && R.SelectedByPress, "the key that takes over arrives held, with its press receipt");
	Api->Sample(Keyboard.Get(),102,false); Owner.Pump(); R = Last();
	Check(R.Kind==KeyKind && !R.FreshBaseline && !W(R) && !R.SelectedByPress, "its release is an ordinary change");
	const auto Generation = R.Generation.Value;

	Api->SampleAfterSilence(Keyboard.Get(),5000000,true);
	Check(Owner.Pump()==ERawPumpResult::Installed, "the first key after a long silence is installed");
	R = Last();
	Check(R.Kind==KeyKind && W(R) && !R.FreshBaseline && R.Generation.Value==Generation,
		"it is an ordinary press of the same owner, not a resynchronization");
	Api->Sample(Keyboard.Get(),5000100,false); Owner.Pump();

	Api->SampleAfterSilence(Pad.Get(),9000000,true); Owner.Pump(); R = Last();
	Check(R.Kind==ERawDeviceKind::Gamepad && R.FreshBaseline && South(R) && R.SelectedByPress,
		"the first press of a pad left alone takes over from the keyboard, with its receipt");
	Api->Sample(Pad.Get(),9000100,false); Owner.Pump(); const auto PadGeneration = Last().Generation.Value;
	Api->SampleAfterSilence(Pad.Get(),14000000,true); Owner.Pump(); R = Last();
	Check(R.Kind==ERawDeviceKind::Gamepad && South(R) && !R.FreshBaseline && R.Generation.Value==PadGeneration,
		"a silent pad keeps the hand and its first press is an ordinary one");
	Api->Sample(Pad.Get(),14000100,false); Owner.Pump();

	Api->SampleAfterSilence(Keyboard.Get(),19000000,true); Owner.Pump(); R = Last();
	Check(R.Kind==KeyKind && R.FreshBaseline && W(R) && R.SelectedByPress, "the keyboard takes over again at its first key");
	Api->Sample(Keyboard.Get(),19000100,false); Owner.Pump();
	Api->Sample(Pad.Get(),19000200,false,.9f); Owner.Pump(); R = Last();
	Check(R.Kind==ERawDeviceKind::Gamepad && R.FreshBaseline && R.SelectedByActivity && !R.SelectedByPress,
		"a stick takes over without a press receipt");
	Check(Owner.Close() && Api->Subscribers.empty(), "closing leaves no reading callback");
}
int main()
{
	FirstPressAfterSilence(false);
	FirstPressAfterSilence(true);
    // Full native composition: SDK history -> activity -> selected raw source
    // -> independent journal -> physical producer/mapper. No direct policy or
    // raw-state publication stands in for the device path in this regression.
    for(bool Reverse:{false,true})
    {
        using namespace Speed::Input::Windows;using namespace Speed::Input::V2;
        ComPtr<HistoryApi> Api;Api.Attach(new HistoryApi);
        auto Pad=MakeDevice(1);auto Keyboard=MakeDevice(2,GameInputKindKeyboard);
        Api->Initial={{Pad,1,true},{Keyboard,1,true}};if(Reverse)std::reverse(Api->Initial.begin(),Api->Initial.end());
        Api->Sample(Pad.Get(),100,false);Api->Sample(Keyboard.Get(),100,false);
        auto Policy=Config();Policy.StartupPreferredKind=EDeviceKind::Gamepad;
        Policy.GamepadPriority=true;Policy.RetainSameKindOwner=true;
        auto Journal=std::make_shared<FRawAcquisitionJournal>(991);
        FGameInputRawAcquisition Acquisition(FGameInputSelectedSource::CreateRaw(Api.Get(),991,Policy),Journal);
        FInputActionContractDescription D;D.Revision={1};D.Actions=FInputActionContract::BaseActions();
        D.Mapping={{{ERawControlKind::KeyboardUsage,0x1a},Throttle,1},
            {{ERawControlKind::PadAxis,std::uint16_t(EPadAxis::RightTrigger)},Throttle,1}};
        D.Physical={{0,EPhysicalDestination::Throttle},{1,EPhysicalDestination::Brake},{2,EPhysicalDestination::Steering}};
        const auto C=FInputActionContract::Create(D);Check(bool(C), "native coexistence contract is valid");
        auto Producer=Speed::Input::V2::FDeviceInputProducer::Create(Journal,C,{991},{EProducerKind::Device,991});
        Check(bool(Producer), "native coexistence has a real physical producer");
        Check(Acquisition.Pump()==ERawPumpResult::Installed, "startup reads neutral actual pad baseline");
        auto Frame=Producer->Produce(0);Check(Frame&&Frame->GetData().Reset&&Frame->GetData().Values[Throttle]==0,
            "startup preferred pad maps to a neutral physical frame");
        Api->Sample(Keyboard.Get(),101,true);
        Check(Acquisition.Pump()==ERawPumpResult::Installed, "first actual keyboard press selects keyboard despite attached idle pad");
        auto Base=Journal->ReadControlBaseline();Frame=Producer->Produce(1);
        Check(Base&&Base->State.Kind==ERawDeviceKind::Keyboard&&Base->State.FreshBaseline&&Base->State.SelectedByActivity
            &&Frame&&Frame->GetData().Reset&&Frame->GetData().Values[Throttle]==255,
            "keyboard handover preserves held first command through real canonical mapper");
        Api->Sample(Keyboard.Get(),102,false);Acquisition.Pump();Frame=Producer->Produce(2);
        Check(Frame&&!Frame->GetData().Reset&&Frame->GetData().Values[Throttle]==0
            &&!Journal->ReadControlBaseline()->State.SelectedByActivity,
            "real keyboard release is delivered without a sticky activity receipt or idle-pad takeover");
        Api->Sample(Pad.Get(),103,true);Acquisition.Pump();Base=Journal->ReadControlBaseline();Frame=Producer->Produce(3);
        Check(Base&&Base->State.Kind==ERawDeviceKind::Gamepad&&Frame&&Frame->GetData().Reset
            &&Frame->GetData().Values[Throttle]==255,"new real pad trigger reclaims with a new physical baseline");
        Api->Sample(Pad.Get(),104,false);Acquisition.Pump();Frame=Producer->Produce(4);
        Check(Frame&&Frame->GetData().Values[Throttle]==0,"pad release remains delivered after keyboard coexistence");
        Check(Acquisition.Close(),"coexistence closes the same source and callback owner");
    }
    {
        using namespace Speed::Input::Windows;
        using namespace Speed::Input::V2;
        ComPtr<HistoryApi> Api; Api.Attach(new HistoryApi);
        auto Policy = Config(); Policy.StartupPreferredKind = EDeviceKind::Gamepad; Policy.GamepadPriority = true;
        auto Selected = FGameInputSelectedSource::CreateRaw(Api.Get(), 990, Policy);
        auto Journal = std::make_shared<FRawAcquisitionJournal>(990);
        FGameInputRawAcquisition Owner(std::move(Selected), Journal);
        Check(Owner.Pump() == ERawPumpResult::Installed, "availability empty catalogue installs only startup neutral");
        const auto Empty = Owner.ReadNativeAvailabilityDiagnostic();
        Check(Empty && Empty->CatalogueObserved && Empty->ConnectedDevices == 0
            && !Empty->HasCurrentReadingHResult && !Empty->SelectedTicketPresent && Api->ReadCalls == 0,
            "real cache distinguishes empty catalogue without reading a fabricated device");
        Check(Journal->ReadControlBaseline() && !Journal->ReadControlBaseline()->State.HasSelectedDevice,
            "real native no-owner report carries no selected-device provenance");
        auto Keyboard = MakeDevice(9, GameInputKindKeyboard);
        Api->FireDevice(Keyboard.Get(), 1, true);
        Check(Owner.Pump() == ERawPumpResult::NoChange, "connected unreadable device creates no actual input report");
        const auto Unreadable = Owner.ReadNativeAvailabilityDiagnostic();
        Check(Unreadable && Unreadable->ConnectedDevices == 1 && Unreadable->KeyboardDevices == 1
            && Unreadable->GamepadDevices == 0 && Unreadable->HybridDevices == 0
            && Unreadable->ReadableKeyboards == 0 && Unreadable->HasCurrentReadingHResult
            && Unreadable->LastCurrentReadingHResult == GAMEINPUT_E_READING_NOT_FOUND
            && Unreadable->LastCurrentReadingKind == 1 && !Unreadable->LastCurrentReadingSelected
            && !Unreadable->SelectedTicketPresent && Api->CurrentCalls == 1,
            "real current-reading HRESULT survives NoChange conversion in actual availability cache");
        const auto Calls = Api->ReadCalls.load();
        Owner.ReadNativeAvailabilityDiagnostic();
        Check(Api->ReadCalls == Calls, "reading the availability cache is passive");
        Api->Sample(Keyboard.Get(), 10, false);
        Check(Owner.Pump() == ERawPumpResult::Installed, "a real readable neutral keyboard is selected as fallback");
        const auto Ready = Owner.ReadNativeAvailabilityDiagnostic();
        Check(Ready && Ready->ReadableKeyboards == 1 && Ready->ReadableGamepads == 0
            && Ready->SelectedTicketPresent && Ready->LastCurrentReadingHResult == S_OK
            && Ready->LastCurrentReadingSelected && Ready->CurrentReadingCalls == 3,
            "actual activity baseline and selected snapshot update the same cache");
        const auto Real = Journal->ReadControlBaseline();
        Check(Real && Real->State.HasSelectedDevice, "a real all-neutral device retains selected-device provenance");
        Check(Owner.Close(), "availability fixture closes its actual selected source");
    }
    {
    using namespace Speed::Input::Windows;
    using namespace Speed::Input::V2;
    ComPtr<HistoryApi> Api; Api.Attach(new HistoryApi);
    auto IdlePad=MakeDevice(1); auto Keyboard=MakeDevice(2,GameInputKindKeyboard); auto PlayerPad=MakeDevice(3);
    Api->Initial={{IdlePad,1,true},{Keyboard,1,true},{PlayerPad,1,true}};
    FGameInputWarmContext Warm;
    auto Catalogue=Warm.GetOrCreate(Api.Get());
    Check(bool(Catalogue),"persistent controller catalogue created once");
    for (unsigned Cycle=0;Cycle<20;++Cycle)
    {
        const auto Stamp=1000+Cycle*10;
        Api->Sample(IdlePad.Get(),Stamp,false); Api->Sample(Keyboard.Get(),Stamp,false); Api->Sample(PlayerPad.Get(),Stamp,false);
        FActivityConfig Policy{{.15f,.08f,.02f},{.05f,.02f,.01f},30,16,EDeviceKind::Gamepad};
        Policy.StartupPreferredKind=EDeviceKind::Gamepad; Policy.RetainSameKindOwner=true;
        auto Raw=FGameInputSelectedSource::CreateRaw(Catalogue,800+Cycle,Policy);
        Check(bool(Raw) && Catalogue->SubscriberCount()==1,"each respawn installs one fresh catalogue view");
        auto Hub=std::make_shared<FRawAcquisitionJournal>(100+Cycle);
        FGameInputRawAcquisition Owner(std::move(Raw),Hub);
        Check(Owner.Pump()==ERawPumpResult::Installed,"fresh session baseline installed");
        auto First=Hub->Poll(0);
        Check(First && First->Changes.empty() && First->FinalState[19].Value==0,"startup idle pad baseline is neutral without edges");
        Api->Sample(PlayerPad.Get(),Stamp+1,true);
        Check(Owner.Pump()==ERawPumpResult::Installed,"actual player pad command installed");
        const auto Selected=Owner.ReadSelectedRawDeviceDiagnostic();
        Check(Selected && Selected->Id==Key(3),"actual gamepad displaces provisional startup after respawn");
        auto ThrottleFrame=Hub->Poll(1);
        Check(ThrottleFrame && ThrottleFrame->FinalState[19].Value==1 && ThrottleFrame->Changes.empty(),
            "fresh selected baseline carries throttle without synthetic button edge");
        Api->Sample(IdlePad.Get(),Stamp+2,true);
        Owner.Pump();
        Check(Owner.ReadSelectedRawDeviceDiagnostic()->Id==Key(3),"mirror does not steal actual owner");
        Check(Owner.Close(),"retired respawn source closes");
        Check(Catalogue->SubscriberCount()==0 && Api->UnregisterCalls==0,"retired view leaves only controller catalogue alive");
    }
    Catalogue.reset();
    Check(Warm.Close() && Api->UnregisterCalls==1,"controller finally fences its single persistent callback");
    }

	{
		using namespace Speed::Input::Windows;
		using namespace Speed::Input::V2;
		ComPtr<HistoryApi> Api; Api.Attach(new HistoryApi);
		auto Policy=Config(); Policy.StartupPreferredKind=EDeviceKind::Gamepad;
		auto S=FGameInputSelectedSource::CreateRaw(Api.Get(),700,Policy);
		Check(bool(S),"raw startup source without devices");
		auto Hub=std::make_shared<FRawAcquisitionJournal>(20);
		FGameInputRawAcquisition Owner(std::move(S),Hub);
		Check(Hub->SetLifecyclePaused(true)==ELifecycleResult::Applied && Hub->RequestFreshResume(),
			"no-device startup requests fresh reading");
		Check(Owner.Pump()==ERawPumpResult::NoChange && !Hub->IsResumeReady(),
			"no-device startup never treats synthetic neutral as a fresh OS reading");
		Check(Owner.Close(),"no-device raw startup source closes");
	}
	{
		using namespace Speed::Input::Windows;
		using namespace Speed::Input::V2;
		ComPtr<HistoryApi> Api; Api.Attach(new HistoryApi);
		auto Pad=MakeDevice(1); auto Keyboard=MakeDevice(2,GameInputKindKeyboard);
		Api->Initial={{Pad,1,true},{Keyboard,1,true}};
		Api->Sample(Pad.Get(),1,true); Api->Sample(Keyboard.Get(),1,false);
		auto Policy=Config(); Policy.StartupPreferredKind=EDeviceKind::Gamepad;
		auto S=FGameInputSelectedSource::CreateRaw(Api.Get(),701,Policy);
		Check(bool(S),"raw startup source with explicit gamepad preference");
		auto Hub=std::make_shared<FRawAcquisitionJournal>(21);
		FGameInputRawAcquisition Owner(std::move(S),Hub);
		Check(Hub->SetLifecyclePaused(true)==ELifecycleResult::Applied && Hub->RequestFreshResume(),
			"startup physics waits for a real reading");
		Check(Owner.Pump()==ERawPumpResult::Installed && Hub->IsResumeReady()
			&& Hub->SetLifecyclePaused(false)==ELifecycleResult::Applied,
			"initial held gamepad current reading wakes physical resume");
		const auto First=Hub->Poll(0);
		Check(First && First->FinalState[0].Value==1,"startup physical frame contains held gamepad button");
		Check(Hub->SetLifecyclePaused(true)==ELifecycleResult::Applied && Hub->RequestFreshResume(),
			"subsequent pause requests another real reading");
		Api->Sample(Pad.Get(),2,true);
		Check(Owner.Pump()==ERawPumpResult::Installed && Hub->IsResumeReady()
			&& Hub->SetLifecyclePaused(false)==ELifecycleResult::Applied,
			"held gamepad resumes from next fresh OS sample");
		Check(Hub->Poll(1)->FinalState[0].Value==1,"post-pause frame retains held input");
		Api->FireDevice(Pad.Get(),3,false);
		Check(Owner.Pump()==ERawPumpResult::Neutralized && Hub->Poll(2)->FinalState[0].Value==0,
			"disconnected owner neutralizes despite connected keyboard");
		Api->FireDevice(Pad.Get(),4,true); Api->Sample(Pad.Get(),4,true);
		Check(Owner.Pump()==ERawPumpResult::Installed && Hub->Poll(3)->FinalState[0].Value==1,
			"same owner reconnects with held input on first fresh reading");
		Check(Owner.Close(),"raw startup source closes");
	}
	{
		using namespace Speed::Input::Windows;
		using namespace Speed::Input::V2;
		ComPtr<HistoryApi> Api; Api.Attach(new HistoryApi);
		auto Pad=MakeDevice(1); Api->Initial={{Pad,1,true}}; Api->Sample(Pad.Get(),100,false);
		auto S=FGameInputSelectedSource::CreateRaw(Api.Get(),702);
		Check(bool(S),"true-gap raw source created");
		Check(S->RequestSelection(std::make_pair(Key(1),EDeviceKind::Gamepad)),
			"true-gap fixture explicitly selects the raw device without an activity cursor");
		auto Hub=std::make_shared<FRawAcquisitionJournal>(22);
		FGameInputRawAcquisition Owner(std::move(S),Hub);
		Check(Owner.Pump()==ERawPumpResult::Installed && Hub->Poll(0)->Status==ERawSampleStatus::Resync,
			"true-gap fixture has real neutral baseline");
		Api->History[Pad.Get()].clear(); Api->Sample(Pad.Get(),200,true);
		Check(Owner.Pump()==ERawPumpResult::Neutralized,"expired selected reading fails closed");
		const auto Diagnostic=Owner.TakeNeutralizeDiagnostic();
		Check(Diagnostic && Diagnostic->RawError==GAMEINPUT_E_REFERENCE_READING_TOO_OLD
			&& Diagnostic->RawPollReject==FGameInputSelectedSource::ERawPollReject::ReadBatch
			&& Diagnostic->SinkReject==FGameInputRawAcquisition::ESinkReject::None
			&& Diagnostic->ReadGap && Diagnostic->ReadGap->SelectedId==Key(1)
			&& Diagnostic->ReadGap->Revision==1 && Diagnostic->ReadGap->AcquisitionTick==2
			&& Diagnostic->ReadGap->LastSuccessfulReadTick==1
			&& Diagnostic->ReadGap->Reading.PreviousTimestamp==100
			&& Diagnostic->ReadGap->Reading.CurrentTimestamp==200
			&& Diagnostic->ReadGap->Reading.HasPreviousDeviceId
			&& Diagnostic->ReadGap->Reading.HasCurrentDeviceId
			&& Diagnostic->ReadGap->Reading.PreviousDeviceId==Diagnostic->ReadGap->Reading.CurrentDeviceId
			&& Diagnostic->Barrier.BarrierAfter>Diagnostic->Barrier.BarrierBefore,
			"true gap propagates exact reading provenance and invalidation barrier");
		const auto Neutral=Hub->Poll(1);
		Check(Neutral && Neutral->Changes.empty() && Neutral->FinalState[0].Value==0,
			"true gap never synthesizes a button Started");
		Check(Owner.Close(),"true-gap raw source closes");
	}
	{
		using namespace Speed::Input::Windows;
		using namespace Speed::Input::V2;
		ComPtr<HistoryApi> Api; Api.Attach(new HistoryApi);
		auto Pad=MakeDevice(1); Api->Initial={{Pad,1,true}}; Api->Sample(Pad.Get(),1,false);
		auto S=FGameInputSelectedSource::CreateRaw(Api.Get(),703);
		Check(bool(S) && S->RequestSelection(std::make_pair(Key(1),EDeviceKind::Gamepad)),
			"interpoll pulse fixture selects one raw gamepad");
		auto Hub=std::make_shared<FRawAcquisitionJournal>(23);
		FGameInputRawAcquisition Owner(std::move(S),Hub);
		Check(Owner.Pump()==ERawPumpResult::Installed && Hub->Poll(0)->Status==ERawSampleStatus::Resync,
			"interpoll pulse begins with a real released baseline");
		Api->Sample(Pad.Get(),2,true); Api->Sample(Pad.Get(),3,false);
		Check(Owner.Pump()==ERawPumpResult::Installed,"one GameInput traversal commits both interpoll readings");
		const auto Pulse=Hub->Poll(1);
		std::vector<float> South;
		if (Pulse) for (const auto& Change : Pulse->Changes)
			if (Change.State.Control.Kind==ERawControlKind::PadButton
				&& Change.State.Control.Code==static_cast<std::uint16_t>(EPadButton::South))
				South.push_back(Change.State.Value);
		Check(Pulse && South==std::vector<float>{1.f,0.f},
			"press and release between physical polls survive despite neutral final state");
		Check(Owner.Close(),"interpoll pulse raw source closes");
	}
	for (bool Reverse : {false,true})
	{
		ComPtr<HistoryApi> Api; Api.Attach(new HistoryApi);
		auto Pad=MakeDevice(1); auto Keyboard=MakeDevice(2,GameInputKindKeyboard);
		Api->Initial={{Pad,1,true},{Keyboard,1,true}}; if(Reverse) std::reverse(Api->Initial.begin(),Api->Initial.end());
		Api->Sample(Pad.Get(),1,false); Api->Sample(Keyboard.Get(),1,false);
		auto S=Source(Api.Get()); Check(bool(S),"auto factory explicit configuration");
		Check(S->Produce(0)->GetActions()==FActionValues{},"initial neutral baselines do not choose source");
		Api->Sample(Pad.Get(),2,true); Api->Sample(Keyboard.Get(),2,true);
		const auto A=*S->Produce(1);
		Check(A.GetActions()[Throttle]==255 && A.GetActions()[Brake]==0 && A.GetEdgeCount()==0 && A.RequiresReset(),"simultaneous first activity stable ID, exclusive fresh baseline");
		Api->Sample(Pad.Get(),3,false); Api->Sample(Pad.Get(),4,true);
		Check(S->Produce(2)->GetEdgeCount()==2,"selected traversal retains subsequent true stop/start edges");
		Api->Sample(Keyboard.Get(),5,false); Check(S->Produce(3)->GetActions()[Throttle]==255,"release cannot steal");
		Api->Sample(Keyboard.Get(),6,true); const auto B=*S->Produce(4);
		Check(B.RequiresReset() && B.GetActions()[Brake]==255 && B.GetActions()[Throttle]==0 && B.GetEdgeCount()==0,"keyboard activity switches only fresh held with old edges purged");
		const auto Calls=Api->ReadCalls.load();
		S->RequestLock(Key(1)); Check(S->Produce(1)->GetActions()==A.GetActions() && Api->ReadCalls==Calls,"replay does not poll or apply queued lock");
		const auto Locked=*S->Produce(5); Check(Locked.RequiresReset() && Locked.GetActions()[Throttle]==255 && Locked.GetEdgeCount()==0,"device ID lock applies at forward frame");
		Api->Sample(Keyboard.Get(),7,false); Api->Sample(Keyboard.Get(),8,true);
		Check(S->Produce(6)->GetActions()[Throttle]==255,"locked device ignores newer keyboard activity");
		Api->FireDevice(Pad.Get(),9,false); Check(S->Produce(7)->GetActions()==FActionValues{},"locked disconnect fails neutral without fallback");
		Api->FireDevice(Pad.Get(),10,true); Api->Sample(Pad.Get(),10,true);
		const auto Reconnected=*S->Produce(8); Check(Reconnected.RequiresReset() && Reconnected.GetActions()[Throttle]==255 && Reconnected.GetEdgeCount()==0,"locked reconnect immediate fresh held");
		Check(S->SetPaused(true) && S->Produce(9)->GetActions()==FActionValues{},"pause neutral");
		const auto PausedCalls=Api->ReadCalls.load(); S->Produce(10); Check(Api->ReadCalls==PausedCalls,"paused polling stops");
		S->SetPaused(false); Api->Sample(Pad.Get(),11,true); const auto Resume=*S->Produce(11);
		Check(Resume.GetActions()[Throttle]==255 && Resume.RequiresReset() && Resume.GetEdgeCount()==0,"resume held no replay edges");
		S->RequestLock(std::nullopt); Check(S->Produce(12)->GetActions()[Throttle]==255,"unlock drops suppressed historical activity");
		Api->Sample(Keyboard.Get(),12,false); Api->Sample(Keyboard.Get(),13,true);
		Check(S->Skip(13),"automatic switch during override");
		const auto New=*S->Produce(14); Check(New.RequiresReset() && New.GetActions()[Brake]==255 && New.GetEdgeCount()==0,"auto switch reset survives override");
		Api->Sample(Pad.Get(),14,false,.01f); Api->Sample(Pad.Get(),15,false,.14f); Api->Sample(Pad.Get(),16,false,.19f);
		Check(S->Produce(15)->GetActions()[Brake]==255,"raw stick drift and neutral reports cannot reclaim");
		Api->Sample(Pad.Get(),17,false,.4f); Check(S->Produce(16)->GetActions()==FActionValues{} && S->Produce(16)->RequiresReset(),"meaningful raw analog movement selects pad even when mapped values neutral");
		Check(!S->RequestSelection(std::make_pair(Key(2),EDeviceKind::Keyboard)),"automatic source does not mix explicit selection control");
		Check(S->Shutdown(),"auto shutdown");
	}
	{
		ComPtr<HistoryApi> Api; Api.Attach(new HistoryApi); auto Pad=MakeDevice(1);
		Api->Initial={{Pad,1,true}}; Api->Sample(Pad.Get(),1,true); auto S=Source(Api.Get());
		S->RequestLock(Key(1)); Check(S->Produce(0)->GetActions()[Throttle]==255,"locked startup fresh held");
		Api->ReadDisconnected[Pad.Get()]=true;
		Check(S->Produce(1)->GetActions()==FActionValues{},"activity read-side disconnect neutralizes without callback");
		const auto Calls=Api->DeviceCalls[Pad.Get()]; S->SetPaused(true); S->Produce(2); S->SetPaused(false); S->Produce(3);
		Check(Api->DeviceCalls[Pad.Get()]==Calls,"read-side disconnect quarantine survives pause/resume");
		Api->ReadDisconnected[Pad.Get()]=false; Api->FireDevice(Pad.Get(),2,true); Api->Sample(Pad.Get(),2,true);
		Check(S->Produce(4)->GetActions()[Throttle]==255,"new lifecycle revision clears quarantine");
	}
	for (bool Reverse : {false,true}) for (std::uint64_t Stamp : {90ull,100ull,110ull})
	{
		ComPtr<HistoryApi> Api; Api.Attach(new HistoryApi);
		auto Pad=MakeDevice(1); auto Keyboard=MakeDevice(2,GameInputKindKeyboard);
		Api->Initial={{Pad,1,true},{Keyboard,1,true}}; if(Reverse) std::reverse(Api->Initial.begin(),Api->Initial.end());
		Api->Sample(Pad.Get(),1,false); Api->Sample(Keyboard.Get(),1,false); auto S=Source(Api.Get()); S->Produce(0);
		Api->Sample(Pad.Get(),100,true); Check(S->Produce(1)->GetActions()[Throttle]==255,"callback removal fixture claims timestamp100");
		Api->FireDevice(Pad.Get(),101,false); Api->Sample(Keyboard.Get(),Stamp,true);
		const auto Choice=*S->Produce(2);
		Check(Choice.RequiresReset() && Choice.GetEdgeCount()==0 && Choice.GetActions()[Throttle]==0
			&& Choice.GetActions()[Brake]==(Stamp<100?0:255),"callback removal retains time floor for delayed/equal/newer raw activity");
		const auto Calls=Api->ReadCalls.load();
		Check(S->Produce(1)->GetActions()[Throttle]==255 && Api->ReadCalls==Calls,"pre-removal history unchanged without OS reads");
	}
	std::cout<<"PASS WindowsActivitySourceProbe checks="<<Checks<<" hardware=none sdk=v3\n";
}
