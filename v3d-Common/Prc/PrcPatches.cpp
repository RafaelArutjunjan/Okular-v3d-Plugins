#include "PrcPatches.h"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <set>
#include <unordered_map>

namespace {

using glm::dvec3;
using glm::vec4;

// The control points of the edges, and the corners at their ends. Edges i and
// i ^ 1 are on opposite sides.
constexpr int edgePoints[4][4] = { { 0, 1, 2, 3 }, { 12, 13, 14, 15 }, { 0, 4, 8, 12 }, { 3, 7, 11, 15 } };
constexpr int edgeCorners[4][2] = { { 0, 3 }, { 1, 2 }, { 0, 1 }, { 3, 2 } };

// Disjoint sets
class Sets {
public:
    explicit Sets(std::size_t size)
        : m_Parents(size) {
        std::iota(m_Parents.begin(), m_Parents.end(), 0u);
    }

    uint32_t find(uint32_t i) {
        while (m_Parents[i] != i)
            i = m_Parents[i] = m_Parents[m_Parents[i]];
        return i;
    }

    void join(uint32_t a, uint32_t b) {
        a = find(a);
        b = find(b);
        m_Parents[std::max(a, b)] = std::min(a, b);
    }

private:
    std::vector<uint32_t> m_Parents;
};

// Two edges that are the same. Edge i of patch p has the number 4 * p + i.
struct Joint {
    uint32_t a, b;
    bool reversed;
};

std::vector<Joint> findJoints(const std::vector<PrcPatch>& patches, double size) {
    // Edges are the same if all control points are closer than this. The rounding
    // errors are much smaller than the patches, and too small to be visible.
    const auto tolerance = [size](double length) { return std::min(0.01 * length, 1e-4 * size); };

    // Edges are found by the mean of their control points, in a grid with cells
    // that depend on the length of the edge.
    struct Cell {
        int level;
        std::array<int64_t, 3> index;
        bool operator==(const Cell& other) const { return level == other.level && index == other.index; }
    };
    struct Hash {
        std::size_t operator()(const Cell& cell) const {
            std::size_t h = static_cast<std::size_t>(cell.level);
            for (const int64_t i : cell.index)
                h = (h ^ static_cast<std::size_t>(i)) * 0x9E3779B97F4A7C15ull;
            return h ^ (h >> 32);
        }
    };
    std::unordered_map<Cell, std::vector<uint32_t>, Hash> grid;
    constexpr std::size_t maxEdgesPerCell = 64;

    std::vector<Joint> joints;
    for (uint32_t p = 0; p < patches.size(); ++p) {
        for (uint32_t i = 0; i < 4; ++i) {
            const uint32_t edge = 4 * p + i;
            std::array<dvec3, 4> q;
            for (int k = 0; k < 4; ++k)
                q[k] = patches[p].points[edgePoints[i][k]];
            const double length = glm::length(q[1] - q[0]) + glm::length(q[2] - q[1]) + glm::length(q[3] - q[2]);
            if (!(length > 1e-9 * size) || !std::isfinite(length))
                continue;   // The edge is a point
            const dvec3 mean = 0.25 * (q[0] + q[1] + q[2] + q[3]);
            if (!(glm::length(mean) < 1e12 * length))
                continue;   // Too far away for the grid, and for the precision of the points
            const double limit = tolerance(length);

            bool found = false;
            const auto search = [&](int level) {
                // Cells are larger than twice the tolerance, so that the edge can
                // only be in this cell or in the next one, in every direction.
                const dvec3 position = mean / (0.05 * std::ldexp(1.0, level));
                const dvec3 low = glm::floor(position - 0.5);
                for (int n = 0; n < 8 && !found; ++n) {
                    const auto cell = grid.find({ level, { int64_t(low.x) + (n & 1), int64_t(low.y) + (n >> 1 & 1), int64_t(low.z) + (n >> 2) } });
                    if (cell == grid.end())
                        continue;
                    for (const uint32_t other : cell->second) {
                        const PrcPatch& patch = patches[other / 4];
                        if (other / 4 == p || patch.center != patches[p].center)
                            continue;
                        double same = 0.0, reversed = 0.0;
                        for (int k = 0; k < 4; ++k) {
                            const dvec3& r = patch.points[edgePoints[other % 4][k]];
                            same = std::max(same, glm::length(r - q[k]));
                            reversed = std::max(reversed, glm::length(r - q[3 - k]));
                        }
                        if (std::min(same, reversed) <= limit) {
                            joints.push_back({ other, edge, reversed < same });
                            found = true;
                            break;
                        }
                    }
                }
            };
            const int level = std::ilogb(length);
            search(level);
            // The other edge can be slightly shorter or longer
            for (const double factor : { 0.97, 1.03 })
                if (const int next = std::ilogb(factor * length); next != level && !found)
                    search(next);
            if (!found) {
                const dvec3 index = glm::floor(mean / (0.05 * std::ldexp(1.0, level)));
                auto& cell = grid[{ level, { int64_t(index.x), int64_t(index.y), int64_t(index.z) } }];
                if (cell.size() < maxEdgesPerCell)
                    cell.push_back(edge);
            }
        }
    }
    return joints;
}

void closeGaps(std::vector<PrcPatch>& patches, const std::vector<Joint>& joints) {
    Sets sets(16 * patches.size());
    for (const Joint& joint : joints)
        for (int k = 0; k < 4; ++k)
            sets.join(16 * (joint.a / 4) + edgePoints[joint.a % 4][k], 16 * (joint.b / 4) + edgePoints[joint.b % 4][joint.reversed ? 3 - k : k]);

    // The first point of every set is its root. All others get its position.
    for (uint32_t i = 0; i < 16 * patches.size(); ++i)
        if (const uint32_t root = sets.find(i); root != i)
            patches[i / 16].points[i % 16] = patches[root / 16].points[root % 16];
}

float difference(const vec4& a, const vec4& b) {
    const vec4 d = glm::abs(a - b);
    return std::max({ d.r, d.g, d.b, d.a });
}

void blendColors(std::vector<PrcPatch>& patches, const std::vector<V3dMaterial>& materials, const std::vector<Joint>& joints) {
    const auto material = [&](uint32_t patch) -> const V3dMaterial& { return materials[patches[patch].material]; };
    // Smaller differences are not visible
    constexpr float equal = 0.5f / 255.0f;

    // The patches on the other side of every edge. Only surfaces where nothing
    // but the color changes, and not where more than two patches meet.
    constexpr uint32_t none = ~0u;
    std::vector<uint32_t> neighbors(4 * patches.size(), none);
    std::vector<uint8_t> uses(4 * patches.size(), 0);
    for (const Joint& joint : joints) {
        uses[joint.a] = static_cast<uint8_t>(std::min(uses[joint.a] + 1, 2));
        const V3dMaterial& a = material(joint.a / 4);
        const V3dMaterial& b = material(joint.b / 4);
        if (a.emissive == b.emissive && a.specular == b.specular && a.shininess == b.shininess && a.metallic == b.metallic && a.fresnel0 == b.fresnel0 && a.lightOn == b.lightOn) {
            neighbors[joint.a] = joint.b / 4;
            neighbors[joint.b] = joint.a / 4;
        }
    }
    const auto connected = [&](const Joint& joint) { return uses[joint.a] == 1 && neighbors[joint.a] == joint.b / 4; };

    // Colors change smoothly if the patches before and after a step also change in
    // the same direction. This is not so for the steps between areas with constant
    // colors, or if colors alternate.
    const auto isSmooth = [&](const Joint& joint) {
        const vec4& a = material(joint.a / 4).diffuse;
        const vec4& b = material(joint.b / 4).diffuse;
        const vec4 step = b - a;
        const auto continues = [&](uint32_t edge, const vec4& color, float sign) {
            const uint32_t next = neighbors[edge ^ 1];
            if (next == none)
                return false;
            const vec4 change = sign * (material(next).diffuse - color);
            return glm::dot(change, step) > 0.0f && difference(change, vec4(0.0f)) > 0.1f * difference(a, b);
        };
        return difference(a, b) <= 4.0f * equal || continues(joint.a, a, -1.0f) || continues(joint.b, b, 1.0f);
    };

    Sets surfaces(patches.size());
    for (const Joint& joint : joints)
        if (connected(joint))
            surfaces.join(joint.a / 4, joint.b / 4);

    // Whole surfaces are either smooth or not. A few colors are always intended.
    struct Statistics {
        std::size_t smooth{ 0 }, sharp{ 0 };
        std::set<std::array<float, 4>> colors;
    };
    constexpr std::size_t minColors = 5;
    std::unordered_map<uint32_t, Statistics> statistics;
    for (const Joint& joint : joints) {
        if (!connected(joint))
            continue;
        const vec4& a = material(joint.a / 4).diffuse;
        const vec4& b = material(joint.b / 4).diffuse;
        if (difference(a, b) <= equal)
            continue;
        Statistics& s = statistics[surfaces.find(joint.a / 4)];
        ++(isSmooth(joint) ? s.smooth : s.sharp);
        for (const vec4& c : { a, b })
            if (s.colors.size() < minColors)
                s.colors.insert({ c.r, c.g, c.b, c.a });
    }
    const auto isBlended = [&](uint32_t patch) {
        const auto s = statistics.find(surfaces.find(patch));
        return s != statistics.end() && s->second.colors.size() >= minColors && s->second.smooth > 3 * s->second.sharp;
    };

    // Corners at the same position share their color
    Sets corners(4 * patches.size());
    for (const Joint& joint : joints) {
        if (!connected(joint) || !isBlended(joint.a / 4))
            continue;
        const int (&a)[2] = edgeCorners[joint.a % 4];
        const int (&b)[2] = edgeCorners[joint.b % 4];
        for (int k = 0; k < 2; ++k)
            corners.join(4 * (joint.a / 4) + a[k], 4 * (joint.b / 4) + b[joint.reversed ? 1 - k : k]);
    }

    std::vector<uint32_t> blended;
    for (uint32_t p = 0; p < patches.size(); ++p)
        if (isBlended(p))
            blended.push_back(p);
    if (blended.empty())
        return;

    // Start with the mean color of the patches at every corner. Then repeatedly
    // move the corners by the mean of what is missing in the patches around them.
    std::vector<vec4> colors(4 * patches.size(), vec4(0.0f)), sums(4 * patches.size());
    std::vector<uint32_t> counts(4 * patches.size());
    for (int iteration = 0; iteration < 10; ++iteration) {
        std::fill(sums.begin(), sums.end(), vec4(0.0f));
        std::fill(counts.begin(), counts.end(), 0u);
        for (const uint32_t p : blended) {
            vec4 missing = material(p).diffuse;
            for (uint32_t k = 0; k < 4; ++k)
                missing -= 0.25f * colors[corners.find(4 * p + k)];
            for (uint32_t k = 0; k < 4; ++k) {
                const uint32_t corner = corners.find(4 * p + k);
                sums[corner] += missing;
                ++counts[corner];
            }
        }
        for (std::size_t i = 0; i < colors.size(); ++i)
            if (counts[i] > 0)
                colors[i] = glm::clamp(colors[i] + sums[i] / static_cast<float>(counts[i]), 0.0f, 1.0f);
    }

    for (const uint32_t p : blended) {
        std::array<vec4, 4> c;
        for (uint32_t k = 0; k < 4; ++k)
            c[k] = colors[corners.find(4 * p + k)];
        patches[p].colors = c;
    }
}

}

void joinPatches(std::vector<PrcPatch>& patches, const std::vector<V3dMaterial>& materials, double size) {
    const std::vector<Joint> joints = findJoints(patches, size);
    closeGaps(patches, joints);
    blendColors(patches, materials, joints);
}
