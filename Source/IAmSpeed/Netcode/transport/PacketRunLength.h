#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <vector>

namespace Speed::Netcode
{
inline constexpr std::array<std::uint8_t, 4> PacketRunLengthTag{'I', 'S', 'R', '1'};
inline constexpr std::size_t PacketRunLengthHeaderBytes = PacketRunLengthTag.size() + 2;

inline bool HasPacketRunLengthTag(const std::vector<std::uint8_t>& Packet) noexcept
{
    return Packet.size() >= PacketRunLengthTag.size()
        && std::equal(PacketRunLengthTag.begin(), PacketRunLengthTag.end(), Packet.begin());
}

// The caller decides when both endpoints accept the encoding. This wrapper
// carries exact bytes and falls back to the original packet if it cannot save
// space. It does not interpret the packet's authority or identity.
inline std::optional<std::vector<std::uint8_t>> CompressPacketRuns(const std::vector<std::uint8_t>& Original,
    std::size_t MaxWireBytes, std::size_t MinimumSavings = 1)
{
    MinimumSavings = std::max<std::size_t>(1, MinimumSavings);
    if (Original.size() <= PacketRunLengthHeaderBytes || Original.size() > MaxWireBytes
        || Original.size() > std::numeric_limits<std::uint16_t>::max() || MinimumSavings >= Original.size()) return {};

    std::vector<std::uint8_t> Encoded(PacketRunLengthTag.begin(), PacketRunLengthTag.end());
    Encoded.reserve(Original.size());
    Encoded.push_back(static_cast<std::uint8_t>(Original.size() & 0xff));
    Encoded.push_back(static_cast<std::uint8_t>(Original.size() >> 8));
    const auto BeginsRun = [&](std::size_t Pos)
    {
        return Original.size() - Pos >= 3 && Original[Pos] == Original[Pos + 1] && Original[Pos] == Original[Pos + 2];
    };
    for (std::size_t Pos = 0; Pos < Original.size();)
    {
        const auto Start = Pos;
        if (BeginsRun(Pos))
        {
            Pos += 3;
            while (Pos < Original.size() && Pos - Start < 130 && Original[Pos] == Original[Start]) ++Pos;
            Encoded.push_back(static_cast<std::uint8_t>(0x80 | (Pos - Start - 3)));
            Encoded.push_back(Original[Start]);
        }
        else
        {
            ++Pos;
            while (Pos < Original.size() && Pos - Start < 128 && !BeginsRun(Pos)) ++Pos;
            Encoded.push_back(static_cast<std::uint8_t>(Pos - Start - 1));
            Encoded.insert(Encoded.end(), Original.begin() + Start, Original.begin() + Pos);
        }
        if (Encoded.size() > Original.size() - MinimumSavings) return {};
    }
    return Encoded;
}

inline std::optional<std::vector<std::uint8_t>> DecompressPacketRuns(const std::vector<std::uint8_t>& Packet,
    std::size_t MaxOriginalBytes)
{
    if (!HasPacketRunLengthTag(Packet) || Packet.size() <= PacketRunLengthHeaderBytes || Packet.size() > MaxOriginalBytes) return {};
    const std::size_t Expected = std::size_t(Packet[4]) | (std::size_t(Packet[5]) << 8);
    if (Expected <= Packet.size() || Expected > MaxOriginalBytes) return {};

    std::vector<std::uint8_t> Decoded;
    Decoded.reserve(Expected);
    for (std::size_t Pos = PacketRunLengthHeaderBytes; Pos < Packet.size();)
    {
        const auto Token = Packet[Pos++];
        const bool Repeated = (Token & 0x80) != 0;
        const std::size_t Count = (Token & 0x7f) + (Repeated ? 3 : 1);
        if (Count > Expected - Decoded.size()) return {};
        if (Repeated)
        {
            if (Pos == Packet.size()) return {};
            Decoded.insert(Decoded.end(), Count, Packet[Pos++]);
        }
        else
        {
            if (Count > Packet.size() - Pos) return {};
            Decoded.insert(Decoded.end(), Packet.begin() + Pos, Packet.begin() + Pos + Count);
            Pos += Count;
        }
    }
    if (Decoded.size() != Expected) return {};
    return Decoded;
}
}
