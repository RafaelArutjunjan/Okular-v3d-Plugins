#include "PrcBitStream.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "miniz.h"
#include "prc/PRCdouble.h"

std::vector<uint8_t> prcInflate(const uint8_t* data, std::size_t size) {
    const std::size_t maxSize = std::size_t(256) << 20;
    const std::size_t maxInput = std::size_t(1) << 30;
    if (size > maxInput)
        throw PrcError("compressed section is too large");

    mz_stream stream;
    std::memset(&stream, 0, sizeof(stream));
    if (mz_inflateInit(&stream) != MZ_OK)
        throw PrcError("cannot initialize decompression");

    std::vector<uint8_t> result;
    stream.next_in = data;
    stream.avail_in = static_cast<unsigned int>(size);

    int status = MZ_OK;
    std::size_t used = 0;
    try {
        while (status == MZ_OK) {
            if (used == result.size())
                result.resize(std::clamp(2 * used, std::size_t(1) << 16, maxSize));
            stream.next_out = result.data() + used;
            stream.avail_out = static_cast<unsigned int>(result.size() - used);
            status = mz_inflate(&stream, MZ_NO_FLUSH);
            const std::size_t now = result.size() - stream.avail_out;
            if (status == MZ_OK && (now == maxSize || (now == used && stream.avail_in == 0)))
                status = MZ_DATA_ERROR;
            used = now;
        }
    } catch (...) {
        mz_inflateEnd(&stream);
        throw;
    }
    mz_inflateEnd(&stream);

    if (status != MZ_STREAM_END)
        throw PrcError("corrupt compressed section");
    result.resize(used);
    return result;
}

namespace {

// Real numbers start with a variable-length code for a frequent number or an
// exponent. This is a binary tree of these codes.
class CodeTree {
public:
    struct Node {
        int next[2]{ -1, -1 };
        const sCodageOfFrequentDoubleOrExponent* code{ nullptr };
    };

    CodeTree() {
        nodes.emplace_back();
        for (const auto& code : acofdoe) {
            int node = 0;
            for (int i = code.NumberOfBits - 1; i >= 0; --i) {
                const int branch = (code.Bits >> i) & 1;
                if (nodes[node].next[branch] < 0) {
                    const int added = static_cast<int>(nodes.size());
                    nodes.emplace_back();
                    nodes[node].next[branch] = added;
                }
                node = nodes[node].next[branch];
            }
            if (nodes[node].code == nullptr)
                nodes[node].code = &code;
        }
    }

    std::vector<Node> nodes;
};

}

PrcBitStream::PrcBitStream(const uint8_t* data, std::size_t size)
    : m_Data(prcInflate(data, size)) { }

bool PrcBitStream::bit() {
    if (remaining() == 0)
        throw PrcError("unexpected end of section");
    const bool value = (m_Data[m_Position >> 3] >> (7 - (m_Position & 7))) & 1;
    ++m_Position;
    return value;
}

uint32_t PrcBitStream::bits(unsigned count) {
    if (count > 32)
        throw PrcError("integer has too many bits");
    if (count > remaining())
        throw PrcError("unexpected end of section");
    uint32_t value = 0;
    while (count > 0) {
        const unsigned offset = m_Position & 7;
        const unsigned n = std::min(count, 8 - offset);
        const uint32_t part = (m_Data[m_Position >> 3] >> (8 - offset - n)) & ((1u << n) - 1);
        value = (value << n) | part;
        m_Position += n;
        count -= n;
    }
    return value;
}

int32_t PrcBitStream::signedBits(unsigned count) {
    if (count < 1 || count > 32)
        throw PrcError("integer has an invalid number of bits");
    const bool negative = bit();
    const int32_t value = static_cast<int32_t>(bits(count - 1));
    return negative ? -value : value;
}

uint32_t PrcBitStream::unsignedInteger() {
    uint32_t value = 0;
    for (unsigned i = 0; bit(); ++i) {
        if (i == 4)
            throw PrcError("integer is too long");
        value |= bits(8) << (8 * i);
    }
    return value;
}

int32_t PrcBitStream::integer() {
    uint32_t value = 0;
    unsigned i = 0;
    for (; bit(); ++i) {
        if (i == 4)
            throw PrcError("integer is too long");
        value |= bits(8) << (8 * i);
    }
    if (i > 0 && i < 4 && (value >> (8 * i - 1)) & 1)
        value |= ~uint32_t(0) << (8 * i);
    return static_cast<int32_t>(value);
}

double PrcBitStream::real() {
    static const CodeTree tree;

    int node = 0;
    while (tree.nodes[node].code == nullptr) {
        node = tree.nodes[node].next[bit()];
        if (node < 0)
            throw PrcError("invalid real number");
    }

    const auto& code = *tree.nodes[node].code;
    double value = code.u2uod.Value;
    if (code.Type == VT_double && value == 0.0)
        return 0.0;

    const bool negative = bit();
    if (code.Type != VT_double && bit()) {
        uint64_t word;
        std::memcpy(&word, &value, sizeof(word));

        // The mantissa: 4 bits, then 6 bytes. byte[5] comes first. byte[6] has
        // the 4 bits and a part of the exponent, and can be repeated as well.
        word |= static_cast<uint64_t>(bits(4)) << 48;
        uint8_t byte[7]{ };
        byte[6] = static_cast<uint8_t>(word >> 48);
        for (int i = 5; i >= 0; --i) {
            if (bit()) {
                byte[i] = character();
                continue;
            }
            const int offset = static_cast<int>(bits(3));
            // Bytes may only refer to complete bytes before them.
            if (offset != 0 && offset != 6 && i + offset > 6)
                throw PrcError("invalid real number");
            if (offset == 0) {          // The rest repeats the previous byte
                for (; i >= 0; --i)
                    byte[i] = byte[i + 1];
            } else if (offset == 6) {   // The same, except for the last byte
                for (; i >= 1; --i)
                    byte[i] = byte[i + 1];
                byte[0] = character();
                break;
            } else {
                byte[i] = byte[i + offset];
            }
        }
        for (int i = 0; i < 6; ++i)
            word |= static_cast<uint64_t>(byte[i]) << (8 * i);
        std::memcpy(&value, &word, sizeof(value));
    }

    if (!std::isfinite(value))
        throw PrcError("number is not finite");
    return negative ? -value : value;
}

std::string PrcBitStream::string() {
    if (!bit())
        return { };
    const uint32_t length = count(8);
    std::string value(length, '\0');
    for (char& c : value)
        c = static_cast<char>(character());
    return value;
}

glm::dvec2 PrcBitStream::vec2() {
    const double x = real();
    const double y = real();
    return { x, y };
}

glm::dvec3 PrcBitStream::vec3() {
    const double x = real();
    const double y = real();
    const double z = real();
    return { x, y, z };
}

uint32_t PrcBitStream::checkedCount(uint64_t number, unsigned minBits) {
    if (number > remaining() / minBits || number > m_ElementsLeft)
        throw PrcError("array is larger than the section");
    m_ElementsLeft -= number;
    return static_cast<uint32_t>(number);
}

void PrcBitStream::skipBits(uint64_t count) {
    if (count > remaining())
        throw PrcError("unexpected end of section");
    m_Position += count;
}
