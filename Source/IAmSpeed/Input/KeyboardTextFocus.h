#pragma once
#include <bitset>
#include <cstdint>

namespace Speed::Input::V2
{
// Apply before constructing a desktop publication, never after simulation input
// has been recorded. One small, transactional key-release mask per keyboard.
struct FKeyboardTextFocus
{
    std::bitset<256> Waiting;
    float Route(std::uint16_t Usage,float Physical,bool Typing)
    {
        if(Usage>=Waiting.size()) return Typing?0.f:Physical;
        if(!Physical) Waiting.reset(Usage);
        else if(Typing) Waiting.set(Usage);
        return (Typing || Waiting.test(Usage))?0.f:Physical;
    }
};
}
