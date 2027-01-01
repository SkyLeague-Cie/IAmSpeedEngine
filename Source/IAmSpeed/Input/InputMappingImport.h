#pragma once
#include "CoreMinimal.h"
#include "InputActionContract.h"
class UInputAction;
class UInputMappingContext;

namespace Speed::Input::V2
{
// How a keyboard places its keys. Windows answers by default; a test can describe another keyboard.
struct FKeyboardLayout
{
	// Same answer as VkKeyScanEx: virtual key in the low byte, modifiers in the high byte, -1 without a key.
	TFunction<int16(TCHAR Glyph)> FindGlyph;
	// Same answer as MapVirtualKeyEx with MAPVK_VK_TO_VSC_EX: 0 without a key.
	TFunction<uint32(uint32 VirtualKey)> ScanCode;
};
struct FKeyboardImport
{
	const FKeyboardLayout* Layout = nullptr;
	// Without this list, one key missing on the keyboard refuses the whole import. With it, that key
	// is left out and listed, and every other binding keeps working. Its action may end without a binding.
	TArray<FKey>* SkippedKeys = nullptr;
};
// False for a key that the keyboard cannot press alone, and on platforms without a keyboard adapter.
IAMSPEED_API bool CanImportKeyboardKey(const FKey& Key, const FKeyboardLayout* Layout = nullptr);
// GT construction only. The returned contract contains no UObject references.
// Action identity is supplied explicitly by the game, never guessed from names.
IAMSPEED_API bool ImportInputMappings(const UInputMappingContext* Context,
	const TMap<const UInputAction*, FActionId>& Actions,
	FInputActionContractDescription& Description, FString& Error, const FKeyboardImport& Keyboard = {});
// Explicit product policy for intentionally unassigned authored action slots.
// Each listed Wired action must have one actual asset identity and only
// Invalid/None rows; missing/corrupt rows never count as player intent.
// IDs, wiring, physical destinations and final Create validation stay intact.
IAMSPEED_API bool ImportInputMappingsAllowUnbound(const UInputMappingContext* Context,
    const TMap<const UInputAction*, FActionId>& Actions,const TSet<FActionId>& UnboundActions,
    FInputActionContractDescription& Description,FString& Error,const FKeyboardImport& Keyboard={});
// GT-only presentation axes. Validates the same authored mapping transforms,
// refuses physical destinations, and creates no physical contract or mapper.
IAMSPEED_API bool ImportPresentationInputMappings(const UInputMappingContext* Context,
    const TMap<const UInputAction*, FActionId>& Actions,
    FInputActionContractDescription& Description, FString& Error, const FKeyboardImport& Keyboard = {});
}
