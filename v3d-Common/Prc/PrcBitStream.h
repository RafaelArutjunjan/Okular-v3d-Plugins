#pragma once

#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

#include <glm/glm.hpp>

// Thrown for corrupt files and for PRC features that are not supported.
class PrcError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

// Decompresses zlib data. Throws PrcError if the data is corrupt or unreasonably large.
std::vector<uint8_t> prcInflate(const uint8_t* data, std::size_t size);

// Reads the bit stream of a PRC section (ISO 14739-1). Every read is checked
// against the end of the data, and throws PrcError beyond it.
class PrcBitStream {
public:
    // data is one zlib-compressed section.
    PrcBitStream(const uint8_t* data, std::size_t size);

    bool bit();
    uint32_t bits(unsigned count);          // Most significant bit first; count <= 32
    int32_t signedBits(unsigned count);     // Sign bit, then count - 1 bits
    uint8_t character() { return static_cast<uint8_t>(bits(8)); }
    uint32_t unsignedInteger();
    int32_t integer();
    double real();                          // Always finite
    std::string string();

    glm::dvec2 vec2();
    glm::dvec3 vec3();

    // Number of elements of an array that follows. Every element takes at least
    // minBits bits, so a number that the data cannot hold is an error. The total
    // number of elements per section is limited too.
    uint32_t count(unsigned minBits = 1) { return checkedCount(unsignedInteger(), minBits); }
    uint32_t checkedCount(uint64_t number, unsigned minBits);

    void skipBits(uint64_t count);

private:
    uint64_t remaining() const { return 8 * static_cast<uint64_t>(m_Data.size()) - m_Position; }

    std::vector<uint8_t> m_Data;
    uint64_t m_Position{ 0 };               // In bits
    uint64_t m_ElementsLeft{ 50000000 };
};
