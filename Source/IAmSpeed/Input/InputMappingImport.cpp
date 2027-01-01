#include "InputMappingImport.h"
#include "InputMappingContext.h"
#include "InputModifiers.h"
#include "InputAction.h"
#include "InputCoreTypes.h"

#if PLATFORM_WINDOWS && !UE_SERVER
#include "Windows/AllowWindowsPlatformTypes.h"
PRAGMA_PUSH_PLATFORM_DEFAULT_PACKING
THIRD_PARTY_INCLUDES_START
#include "Windows/GameInputCanonicalControls.h"
THIRD_PARTY_INCLUDES_END
PRAGMA_POP_PLATFORM_DEFAULT_PACKING
#include "Windows/HideWindowsPlatformTypes.h"
#endif

namespace Speed::Input::V2
{
namespace
{
bool ImportModifiers(const TArray<TObjectPtr<UInputModifier>>& In, std::vector<FScalarModifier>& Out)
{
	for (const UInputModifier* Modifier : In)
	{
		// Exact classes only: a Blueprint/subclass may override the transform.
		if (!Modifier) return false;
		if (Modifier->GetClass() == UInputModifierNegate::StaticClass())
			Out.push_back({EScalarModifier::Scale, CastChecked<UInputModifierNegate>(Modifier)->bX ? -1.0f : 1.0f, 0});
		else if (Modifier->GetClass() == UInputModifierScalar::StaticClass())
			Out.push_back({EScalarModifier::Scale, float(CastChecked<UInputModifierScalar>(Modifier)->Scalar.X), 0});
		else if (Modifier->GetClass() == UInputModifierDeadZone::StaticClass())
		{
			const auto* Deadzone = CastChecked<UInputModifierDeadZone>(Modifier);
			if (Deadzone->Type != EDeadZoneType::Axial && Deadzone->Type != EDeadZoneType::Radial) return false;
			Out.push_back({EScalarModifier::Deadzone, Deadzone->LowerThreshold, Deadzone->UpperThreshold});
		}
		else if (Modifier->GetClass() == UInputModifierResponseCurveExponential::StaticClass())
			Out.push_back({EScalarModifier::Exponent, float(CastChecked<UInputModifierResponseCurveExponential>(Modifier)->CurveExponent.X), 0});
		else return false;
	}
	return true;
}
bool PadControl(const FKey& Key, FRawControl& Out)
{
	struct FButton { FKey Key; EPadButton Button; };
	const FButton Buttons[] = {
		{EKeys::Gamepad_FaceButton_Bottom, EPadButton::South}, {EKeys::Gamepad_FaceButton_Right, EPadButton::East},
		{EKeys::Gamepad_FaceButton_Left, EPadButton::West}, {EKeys::Gamepad_FaceButton_Top, EPadButton::North},
		{EKeys::Gamepad_DPad_Up, EPadButton::DPadUp}, {EKeys::Gamepad_DPad_Down, EPadButton::DPadDown},
		{EKeys::Gamepad_DPad_Left, EPadButton::DPadLeft}, {EKeys::Gamepad_DPad_Right, EPadButton::DPadRight},
		{EKeys::Gamepad_LeftShoulder, EPadButton::LeftShoulder}, {EKeys::Gamepad_RightShoulder, EPadButton::RightShoulder},
		{EKeys::Gamepad_LeftThumbstick, EPadButton::LeftStick}, {EKeys::Gamepad_RightThumbstick, EPadButton::RightStick},
		{EKeys::Gamepad_Special_Right, EPadButton::Menu}, {EKeys::Gamepad_Special_Left, EPadButton::View}};
	for (const auto& B : Buttons) if (Key == B.Key) { Out = {ERawControlKind::PadButton, uint16(B.Button)}; return true; }
	struct FAxis { FKey Key; EPadAxis Axis; };
	const FAxis Axes[] = {
		{EKeys::Gamepad_LeftX, EPadAxis::LeftX}, {EKeys::Gamepad_LeftY, EPadAxis::LeftY},
		{EKeys::Gamepad_RightX, EPadAxis::RightX}, {EKeys::Gamepad_RightY, EPadAxis::RightY},
		{EKeys::Gamepad_LeftTriggerAxis, EPadAxis::LeftTrigger}, {EKeys::Gamepad_RightTriggerAxis, EPadAxis::RightTrigger}};
	for (const auto& A : Axes) if (Key == A.Key) { Out = {ERawControlKind::PadAxis, uint16(A.Axis)}; return true; }
	return false; // Virtual directions, gyro, touch and digital trigger thresholds need explicit support.
}
#if PLATFORM_WINDOWS && !UE_SERVER
FKeyboardLayout WindowsLayout()
{
	const HKL Handle = GetKeyboardLayout(0);
	return {[Handle](TCHAR Glyph) { return int16(VkKeyScanExW(Glyph, Handle)); },
		[Handle](uint32 VirtualKey) { return uint32(MapVirtualKeyExW(VirtualKey, MAPVK_VK_TO_VSC_EX, Handle)); }};
}
// Returns 0 when the key has no place on this keyboard.
uint16 KeyboardUsageOf(const FKey& Key, const FKeyboardLayout& Layout)
{
	const uint32* VirtualKey = nullptr; const uint32* Character = nullptr;
	FInputKeyManager::Get().GetCodesFromKey(Key, VirtualKey, Character);
	uint32 VK = VirtualKey ? *VirtualKey : 0;
	if (!VK && Character)
	{
		const int16 Translation = Layout.FindGlyph(FChar::ToLower(TCHAR(*Character)));
		if (Translation != -1 && !(Translation & 0xff00)) VK = uint32(Translation & 0xff);
		else
		{
			// A Cyrillic keyboard types no Latin letter, and a French one needs Shift for its digits. Their
			// keys still carry the virtual codes of letters and digits, which are these same characters.
			const uint32 Upper = uint32(FChar::ToUpper(TCHAR(*Character)));
			if ((Upper >= 'A' && Upper <= 'Z') || (Upper >= '0' && Upper <= '9')) VK = Upper;
		}
	}
	// These VKs share historical scan bytes; retain their distinct HID usages.
	if (VK == VK_PAUSE) return 0x48;
	if (VK == VK_NUMLOCK) return 0x53;
	return VK ? Windows::KeyboardUsage(Layout.ScanCode(VK)) : 0;
}
#endif
}

bool CanImportKeyboardKey(const FKey& Key, const FKeyboardLayout* Layout)
{
#if PLATFORM_WINDOWS && !UE_SERVER
	check(IsInGameThread());
	return Key.IsValid() && !Key.IsGamepadKey() && !Key.IsMouseButton() && !Key.IsAxis1D() && !Key.IsAxis2D() && !Key.IsAxis3D()
		&& KeyboardUsageOf(Key, Layout ? *Layout : WindowsLayout()) != 0;
#else
	return false;
#endif
}

static bool ImportInputMappingValues(const UInputMappingContext* Context, const TMap<const UInputAction*, FActionId>& Actions,
	FInputActionContractDescription& Description, FString& Error, const FKeyboardImport& Keyboard, bool PresentationOnly,
    const TSet<FActionId>* UnboundActions=nullptr)
{
	check(IsInGameThread());
	auto Reject = [&](const TCHAR* Reason) { Error = Reason; return false; };
	if (!Context || !Description.Mapping.empty()) return Reject(TEXT("Missing context or nonempty import destination"));
	auto Result = Description;
	TSet<FActionId> Seen;
	TArray<FKey> Skipped;

    if(UnboundActions)
    {
        // This opt-in path distinguishes an authored cleared slot from unknown
        // metadata. The original strict entry points retain their exact path.
        for(const auto& Mapping:Context->GetMappings())
        {
            const auto* Id=Actions.Find(Mapping.Action);
            if(!Mapping.Action||!Id||*Id>=Result.Actions.size()||Result.Actions[*Id].Id!=*Id)
                return Reject(TEXT("Unidentified action asset in explicit-unbound snapshot"));
            if(!Mapping.Key.IsValid()&&!Mapping.Key.GetFName().IsNone())
                return Reject(TEXT("Unknown named key is not an intentionally unbound slot"));
            if(!Mapping.Key.IsValid()&&(!Mapping.Action->Triggers.IsEmpty()||!Mapping.Triggers.IsEmpty()))
                return Reject(TEXT("Unsupported trigger on an unbound mapping"));
        }
        for(const FActionId Id:*UnboundActions)
        {
            if(Id>=Result.Actions.size()||Result.Actions[Id].Id!=Id||Result.Actions[Id].Wiring!=EActionWiring::Wired)
                return Reject(TEXT("Explicit unbound action is not a Wired catalogue action"));
            auto& Definition=Result.Actions[Id];
            const UInputAction* Asset=nullptr;int32 Matches=0;
            for(const auto& Entry:Actions)if(Entry.Value==Id){Asset=Entry.Key;++Matches;}
            const bool Boolean=Definition.Type==EActionType::Bool;
            if(Matches!=1||!IsValid(Asset)||Asset->ValueType!=(Boolean?EInputActionValueType::Boolean:EInputActionValueType::Axis1D)
                ||!Asset->Triggers.IsEmpty())
                return Reject(TEXT("Unbound action asset is missing, ambiguous or has an unsupported type/trigger"));
            if(Boolean&&!Asset->Modifiers.IsEmpty())return Reject(TEXT("Boolean action modifiers unsupported"));
            std::vector<FScalarModifier> ActionModifiers;
            if(!ImportModifiers(Asset->Modifiers,ActionModifiers))return Reject(TEXT("Unsupported unbound action modifier"));
            ActionModifiers.insert(ActionModifiers.end(),Definition.Modifiers.begin(),Definition.Modifiers.end());
            Definition.Modifiers=std::move(ActionModifiers);
            if(Asset->AccumulationBehavior==EInputActionAccumulationBehavior::TakeHighestAbsoluteValue)
                Definition.Accumulation=EActionAccumulation::HighestAbsolute;
            else if(Asset->AccumulationBehavior==EInputActionAccumulationBehavior::Cumulative)
                Definition.Accumulation=EActionAccumulation::Sum;
            else return Reject(TEXT("Unsupported unbound action accumulation"));
            bool Present=false;
            for(const auto& Mapping:Context->GetMappings())if(Mapping.Action==Asset)
            {
                Present=true;
                if(Mapping.Key.IsValid()||!Mapping.Key.GetFName().IsNone())
                    return Reject(TEXT("Explicit unbound action still has an assigned key"));
                if(!Mapping.Triggers.IsEmpty()||(Boolean&&!Mapping.Modifiers.IsEmpty()))
                    return Reject(TEXT("Unsupported unbound mapping trigger/modifier"));
                std::vector<FScalarModifier> RowModifiers;
                if(!ImportModifiers(Mapping.Modifiers,RowModifiers))return Reject(TEXT("Unsupported unbound mapping modifier"));
                if(!RowModifiers.empty())
                {
                    // Reuse the native scalar metadata validator without
                    // inventing a raw binding, sample, host or physical frame.
                    auto Probe=Result;Probe.Actions[Id].Modifiers=std::move(RowModifiers);
                    if(!FInputActionContract::Create(std::move(Probe)))
                        return Reject(TEXT("Unbound mapping modifier exceeds native contract bounds"));
                }
            }
            if(!Present)return Reject(TEXT("Explicit unbound action has no authored mapping row"));
        }
    }
#if PLATFORM_WINDOWS && !UE_SERVER
	const FKeyboardLayout Layout = Keyboard.Layout ? *Keyboard.Layout : WindowsLayout(); // Frozen for this session; never queried by physical polling.
#endif
	for (const auto& Mapping : Context->GetMappings())
	{
		if (!Mapping.Key.IsValid()) continue; // Saved remapping disables conflicting secondary entries this way.
		const UInputAction* Action = Mapping.Action;
		const FActionId* Id = Actions.Find(Action);
		if (!Action || !Id || *Id >= Result.Actions.size()) return Reject(TEXT("Unidentified action asset"));
		auto& Definition = Result.Actions[*Id];
		const bool Boolean = Definition.Type == EActionType::Bool;
		if (Definition.Id != *Id || Action->ValueType != (Boolean ? EInputActionValueType::Boolean : EInputActionValueType::Axis1D)
			|| !Action->Triggers.IsEmpty() || !Mapping.Triggers.IsEmpty())
			return Reject(TEXT("Unsupported action type or trigger: time/chord/custom triggers are not silently imported"));
		if (!Seen.Contains(*Id))
		{
			if (Boolean && !Action->Modifiers.IsEmpty()) return Reject(TEXT("Boolean action modifiers unsupported"));
			std::vector<FScalarModifier> ActionModifiers;
			if (!ImportModifiers(Action->Modifiers, ActionModifiers)) return Reject(TEXT("Unsupported action modifier"));
			ActionModifiers.insert(ActionModifiers.end(), Definition.Modifiers.begin(), Definition.Modifiers.end());
			Definition.Modifiers = std::move(ActionModifiers);
			if (Action->AccumulationBehavior == EInputActionAccumulationBehavior::TakeHighestAbsoluteValue)
				Definition.Accumulation = EActionAccumulation::HighestAbsolute;
			else if (Action->AccumulationBehavior == EInputActionAccumulationBehavior::Cumulative)
				Definition.Accumulation = EActionAccumulation::Sum;
			else return Reject(TEXT("Unsupported action accumulation"));
			Seen.Add(*Id);
		}
		FRawActionBinding Binding; Binding.Action = *Id;
		if (Boolean && !Mapping.Modifiers.IsEmpty()) return Reject(TEXT("Boolean mapping modifiers unsupported"));
		if (!ImportModifiers(Mapping.Modifiers, Binding.Modifiers)) return Reject(TEXT("Unsupported mapping modifier"));
		if (Mapping.Key.IsGamepadKey())
		{
			if (!PadControl(Mapping.Key, Binding.Control)) return Reject(TEXT("Unsupported canonical gamepad control"));
		}
		else if (Mapping.Key == EKeys::LeftMouseButton || Mapping.Key == EKeys::RightMouseButton || Mapping.Key == EKeys::MiddleMouseButton)
		{
			const auto Button = Mapping.Key == EKeys::LeftMouseButton ? EMouseButton::Left
				: (Mapping.Key == EKeys::RightMouseButton ? EMouseButton::Right : EMouseButton::Middle);
			Binding.Control = {ERawControlKind::MouseButton, uint16(Button)};
		}
		else if (Mapping.Key.IsMouseButton() || Mapping.Key == EKeys::MouseScrollUp || Mapping.Key == EKeys::MouseScrollDown
			|| Mapping.Key.IsAxis1D() || Mapping.Key.IsAxis2D() || Mapping.Key.IsAxis3D())
		{
			Error = FString::Printf(TEXT("Unsupported mouse button or non-keyboard axis: %s"), *Mapping.Key.ToString());
			return false;
		}
		else
		{
#if PLATFORM_WINDOWS && !UE_SERVER
			const uint16 Usage = KeyboardUsageOf(Mapping.Key, Layout);
			if (!Usage)
			{
				if (Keyboard.SkippedKeys) { Skipped.AddUnique(Mapping.Key); continue; }
				Error = FString::Printf(TEXT("This keyboard has no key that types %s alone"), *Mapping.Key.ToString());
				return false;
			}
			Binding.Control = {ERawControlKind::KeyboardUsage, Usage};
#else
			return Reject(TEXT("No keyboard mapping adapter for this platform"));
#endif
		}
		Result.Mapping.push_back(std::move(Binding));
	}
	for (const auto& Definition : Result.Actions)
		if (Definition.Wiring == EActionWiring::Wired && !Seen.Contains(Definition.Id)
            && (!UnboundActions||!UnboundActions->Contains(Definition.Id)))
			return Reject(TEXT("A required game action has no binding"));
    if (PresentationOnly ? !FInputActionContract::ValidatePresentationDescription(Result) : !FInputActionContract::Create(Result))
        return Reject(TEXT("Imported mapping exceeds supported response or capacity"));
	if (Keyboard.SkippedKeys) *Keyboard.SkippedKeys = MoveTemp(Skipped);
	Description = std::move(Result); Error.Reset(); return true;
}
bool ImportInputMappings(const UInputMappingContext* Context,const TMap<const UInputAction*,FActionId>& Actions,
    FInputActionContractDescription& Description,FString& Error,const FKeyboardImport& Keyboard)
{ return ImportInputMappingValues(Context,Actions,Description,Error,Keyboard,false); }
bool ImportInputMappingsAllowUnbound(const UInputMappingContext* Context,const TMap<const UInputAction*,FActionId>& Actions,
    const TSet<FActionId>& UnboundActions,FInputActionContractDescription& Description,FString& Error,const FKeyboardImport& Keyboard)
{ return ImportInputMappingValues(Context,Actions,Description,Error,Keyboard,false,&UnboundActions); }
bool ImportPresentationInputMappings(const UInputMappingContext* Context,const TMap<const UInputAction*,FActionId>& Actions,
    FInputActionContractDescription& Description,FString& Error,const FKeyboardImport& Keyboard)
{ return ImportInputMappingValues(Context,Actions,Description,Error,Keyboard,true); }
}
