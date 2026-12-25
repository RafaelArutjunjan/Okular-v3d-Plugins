#include "PrcScene.h"

#include "PrcBitStream.h"
#include "PrcDocument.h"
#include "PrcPatches.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <iostream>
#include <map>
#include <numeric>
#include <optional>
#include <tuple>
#include <unordered_map>

namespace {

using glm::dmat4;
using glm::dvec2;
using glm::dvec3;
using glm::dvec4;

constexpr double pi = 3.14159265358979323846;

// Small files can refer to the same objects many times. These limits are far
// above what can be drawn in a reasonable time.
constexpr std::size_t maxPieces = 2000000;
constexpr std::size_t maxCorners = 60000000;
constexpr std::size_t maxVisits = 5000000;

dvec3 transformed(const dmat4& m, const dvec3& p) { return dvec3(m * dvec4(p, 1.0)); }

bool isFinite(const dvec3& p) { return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z); }

dvec3 unit(const dvec3& v) {
    const double length = glm::length(v);
    return length > 0.0 ? v / length : v;
}

// ----- Splines -----

// Splits a NURBS curve into its polynomial pieces, as Bezier curves.
struct Piece {
    double start, end;          // Parameter interval
    std::vector<dvec4> points;  // degree + 1 control points
};

std::vector<Piece> bezierPieces(uint32_t degree, const std::vector<double>& knots, const std::vector<dvec4>& points) {
    const int p = static_cast<int>(degree);
    std::vector<Piece> pieces;
    std::vector<dvec4> d(p + 1);
    for (int k = p; k < static_cast<int>(points.size()); ++k) {
        const double start = knots[k], end = knots[k + 1];
        if (!(end > start))
            continue;
        Piece piece{ start, end, std::vector<dvec4>(p + 1) };
        // Control point j is the blossom of p - j times start and j times end,
        // which the de Boor algorithm calculates.
        for (int j = 0; j <= p; ++j) {
            for (int i = 0; i <= p; ++i)
                d[i] = points[k - p + i];
            for (int r = 1; r <= p; ++r) {
                const double u = r <= p - j ? start : end;
                for (int i = p; i >= r; --i) {
                    const double low = knots[k - p + i], high = knots[k + 1 + i - r];
                    const double a = (u - low) / (high - low);
                    d[i] = (1.0 - a) * d[i - 1] + a * d[i];
                }
            }
            piece.points[j] = d[p];
        }
        pieces.push_back(std::move(piece));
    }
    return pieces;
}

// Also evaluates outside of [0, 1].
dvec4 bezierPoint(const dvec4* points, std::size_t count, std::size_t stride, double t) {
    dvec4 d[31];
    for (std::size_t i = 0; i < count; ++i)
        d[i] = points[i * stride];
    for (std::size_t r = 1; r < count; ++r)
        for (std::size_t i = 0; i + r < count; ++i)
            d[i] = (1.0 - t) * d[i] + t * d[i + 1];
    return d[0];
}

// The same Bezier curve with 4 control points
std::array<dvec3, 4> elevated(const dvec4* points, uint32_t degree, std::size_t stride) {
    std::vector<dvec3> p;
    for (uint32_t i = 0; i <= degree; ++i)
        p.push_back(dvec3(points[i * stride]));
    while (p.size() < 4) {
        std::vector<dvec3> q(p.size() + 1);
        const double n = static_cast<double>(p.size());
        q.front() = p.front();
        q.back() = p.back();
        for (std::size_t i = 1; i < p.size(); ++i)
            q[i] = (i / n) * p[i - 1] + (1.0 - i / n) * p[i];
        p = std::move(q);
    }
    return { p[0], p[1], p[2], p[3] };
}

dvec3 project(const dvec4& p) { return dvec3(p) / p.w; }

// ----- Curves -----

// A curve for the surfaces that are defined by curves. It is smooth between
// the breaks. Every piece can be evaluated slightly beyond its ends.
struct Function {
    std::vector<double> breaks;
    std::function<dvec3(std::size_t piece, double t)> at;
};

Function curveFunction(const PrcCurve& c) {
    Function f;
    const dmat4 m = c.transform;
    switch (c.type) {
    case PRC_CURVE_NURBS: {
        const auto pieces = std::make_shared<std::vector<Piece>>(bezierPieces(c.degree, c.knots, c.points));
        if (pieces->empty())
            throw PrcError("empty curve");
        for (const Piece& piece : *pieces)
            f.breaks.push_back(piece.start);
        f.breaks.push_back(pieces->back().end);
        f.at = [pieces, m](std::size_t i, double t) {
            const Piece& piece = (*pieces)[i];
            return transformed(m, project(bezierPoint(piece.points.data(), piece.points.size(), 1, (t - piece.start) / (piece.end - piece.start))));
        };
        break;
    }
    case PRC_CURVE_POLYLINE: {
        if (c.points.size() < 2)
            throw PrcError("empty curve");
        f.breaks.resize(c.points.size());
        std::iota(f.breaks.begin(), f.breaks.end(), 0.0);
        f.at = [points = c.points, m](std::size_t i, double t) {
            return transformed(m, dvec3(points[i] + (t - i) * (points[i + 1] - points[i])));
        };
        break;
    }
    case PRC_CURVE_CIRCLE:
        f.breaks = { c.interval.x, c.interval.y };
        f.at = [r = c.radius, a = c.coefficientA, b = c.coefficientB, m](std::size_t, double t) {
            return transformed(m, { r * std::cos(a * t + b), r * std::sin(a * t + b), 0.0 });
        };
        break;
    case PRC_CURVE_LINE:
        f.breaks = { c.interval.x, c.interval.y };
        f.at = [a = c.coefficientA, b = c.coefficientB, m](std::size_t, double t) {
            return transformed(m, { a * t + b, 0.0, 0.0 });
        };
        break;
    default:
        throw PrcError("curve of type " + std::to_string(c.type) + " is not supported in surfaces");
    }
    return f;
}

// The number of cubic pieces for an arc
int arcPieces(double angle) { return std::clamp(static_cast<int>(std::ceil(std::abs(angle) / (pi / 6) - 1e-9)), 1, 1000); }

// ----- The scene in world coordinates -----

constexpr uint32_t noCenter = 0;

struct Curve {
    std::array<dvec3, 4> points;
    uint32_t material, center;
};

struct Line {
    std::array<dvec3, 2> points;
    uint32_t material, center;
};

struct Point {
    dvec3 position;
    double width;
    uint32_t material;
};

struct Mesh {
    std::vector<dvec3> points;
    std::vector<dvec3> normals;
    std::vector<glm::vec4> colors;  // Can be empty
    std::vector<std::array<uint32_t, 3>> triangles;
    uint32_t material, center;
};

class Scene {
public:
    Scene(const PrcDocument& document)
        : m_Document(document) {
        for (const PrcRoot& root : document.roots)
            product(root.structure, root.product, dmat4{ 1.0 }, { }, 0);
        // Without a usable tree, show all parts where they are
        if (document.roots.empty() || empty()) {
            for (const PrcStructure& structure : document.structures)
                if (structure.products.empty() || document.roots.empty())
                    for (const PrcPart& p : structure.parts)
                        part(structure, p, dmat4{ 1.0 }, { });
        }
    }

    bool empty() const { return patches.empty() && curves.empty() && lines.empty() && points.empty() && meshes.empty(); }

    // Calls the function with every point
    template <typename F>
    void forEachPoint(F&& f) const {
        for (const PrcPatch& patch : patches)
            for (const dvec3& p : patch.points)
                f(p);
        for (const Curve& curve : curves)
            for (const dvec3& p : curve.points)
                f(p);
        for (const Line& line : lines)
            for (const dvec3& p : line.points)
                f(p);
        for (const Point& point : points)
            f(point.position);
        for (const Mesh& mesh : meshes)
            for (const dvec3& p : mesh.points)
                f(p);
    }

    std::vector<PrcPatch> patches;
    std::vector<Curve> curves;
    std::vector<Line> lines;
    std::vector<Point> points;
    std::vector<Mesh> meshes;

    std::vector<V3dMaterial> materials;
    std::vector<dvec3> centers;
    std::optional<dmat4> labelTransform;    // Of the first label, if there is one
    std::vector<std::string> warnings;

private:
    // What an entity inherits from the ones around it
    struct State {
        uint32_t style{ prcNone };
        uint32_t center{ noCenter };    // 1-based index into centers
    };

    enum class Use { Surface, VertexColors, Line };

    const PrcDocument& m_Document;
    std::map<std::tuple<const PrcStructure*, uint32_t, Use>, uint32_t> m_Materials;
    std::map<std::array<float, 4>, uint32_t> m_LineColors;
    std::size_t m_Visits{ 0 };
    std::size_t m_Corners{ 0 };

    // ----- Tree -----

    // Returns false if the entity is not visible.
    bool enter(const PrcGraphics& graphics, const std::string& name, const dmat4& parent, const dmat4& own, State& state) {
        if (++m_Visits > maxVisits)
            throw PrcError("too many objects");
        if (graphics.hidden())
            return false;
        if (graphics.style != prcNone)
            state.style = graphics.style;
        // Asymptote marks labels that always face the camera with this last
        // character. They turn around the position of their parent. In other
        // viewers, asylabels.js does this.
        if (!name.empty() && name.back() == '\001' && state.center == noCenter) {
            centers.push_back(dvec3(parent[3]));
            state.center = static_cast<uint32_t>(centers.size());
            if (!labelTransform)
                labelTransform = parent * own;
        }
        return true;
    }

    void product(std::size_t structureIndex, uint32_t index, const dmat4& parent, State state, int depth) {
        const PrcStructure& structure = m_Document.structures[structureIndex];
        if (index >= structure.products.size() || depth > 200)
            return;
        const PrcProduct& p = structure.products[index];
        if (!enter(p.graphics, p.name, parent, p.transform, state))
            return;
        const dmat4 m = parent * p.transform;

        if (p.part < structure.parts.size())
            part(structure, structure.parts[p.part], m, state);
        for (const uint32_t child : p.children)
            product(structureIndex, child, m, state, depth + 1);

        // Another product that this one is an instance of
        for (const PrcReference* source : { &p.prototype, &p.external }) {
            const PrcReference& reference = *source;
            if (reference.index == prcNone)
                continue;
            std::size_t other = structureIndex;
            if (!reference.sameStructure) {
                const auto found = m_Document.structureIndex.find(reference.structure);
                if (found == m_Document.structureIndex.end())
                    continue;
                other = found->second;
            }
            // The prototype only provides what the instance does not have itself
            if (source == &p.external || (p.part == prcNone && p.children.empty()))
                product(other, reference.index, m, state, depth + 1);
        }
    }

    void part(const PrcStructure& structure, const PrcPart& p, const dmat4& m, State state) {
        if (!enter(p.graphics, p.name, m, dmat4{ 1.0 }, state))
            return;
        for (const PrcItem& child : p.items)
            item(structure, child, m, state);
    }

    void item(const PrcStructure& structure, const PrcItem& i, const dmat4& parent, State state) {
        const dmat4 own = i.coordinateSystem < structure.coordinateSystems.size() ? structure.coordinateSystems[i.coordinateSystem] : dmat4{ 1.0 };
        if (!enter(i.graphics, i.name, parent, own, state))
            return;
        const dmat4 m = parent * own;

        for (const PrcItem& child : i.children)
            item(structure, child, m, state);
        for (const dvec3& p : i.points) {
            const double width = state.style < structure.styles.size() ? structure.styles[state.style].lineWidth : 1.0;
            add(points, { transformed(m, p), std::clamp(width, 1.0, 100.0), material(structure, state.style, Use::Line) });
        }

        // Exact geometry if possible, or else its approximation by triangles
        bool drawn = false;
        if (i.context < structure.contexts.size() && i.body < structure.contexts[i.context].size()) {
            const PrcBody& body = structure.contexts[i.context][i.body];
            try {
                if (body.curve)
                    curve(structure, *body.curve, m, state);
                for (const PrcFace& f : body.faces) {
                    if (!f.surface || f.graphics.hidden())
                        continue;
                    State faceState = state;
                    if (f.graphics.style != prcNone)
                        faceState.style = f.graphics.style;
                    surface(structure, *f.surface, m, faceState);
                }
                drawn = body.curve || !body.faces.empty();
            } catch (const PrcError& e) {
                warnings.push_back(e.what());
            }
        }
        if (!drawn && i.tessellation < structure.tessellations.size())
            tessellation(structure, structure.tessellations[i.tessellation], m, state);
    }

    template <typename T>
    void add(std::vector<T>& list, const T& object) {
        if (list.size() >= maxPieces)
            throw PrcError("too many objects");
        list.push_back(object);
    }

    // ----- Materials -----

    static V3dMaterial defaultMaterial() {
        V3dMaterial m;
        m.diffuse = { 0.75f, 0.75f, 0.75f, 1.0f };
        m.emissive = { 0.0f, 0.0f, 0.0f, 1.0f };
        m.specular = { 0.3f, 0.3f, 0.3f, 1.0f };
        m.shininess = 0.5f;
        m.metallic = 0.0f;
        m.fresnel0 = 0.04f;
        m.lightOn = 1.0f;
        return m;
    }

    // Lines and points are not lit, they show the emissive color.
    static V3dMaterial lineMaterial(const glm::vec4& color) {
        V3dMaterial m = defaultMaterial();
        m.diffuse = m.specular = { 0.0f, 0.0f, 0.0f, color.a };
        m.emissive = color;
        return m;
    }

    uint32_t addMaterial(const V3dMaterial& m) {
        materials.push_back(m);
        return static_cast<uint32_t>(materials.size() - 1);
    }

    uint32_t material(const PrcStructure& structure, uint32_t styleIndex, Use use) {
        const auto [entry, added] = m_Materials.try_emplace({ &structure, styleIndex, use }, 0);
        if (!added)
            return entry->second;

        const PrcStyle style = styleIndex < structure.styles.size() ? structure.styles[styleIndex] : PrcStyle{ };
        const auto color = [&](uint32_t index, const glm::vec3& missing) {
            return index < structure.colors.size() ? structure.colors[index] : missing;
        };

        V3dMaterial m = defaultMaterial();
        const PrcMaterial* found = nullptr;
        if (style.isMaterial) {
            uint32_t index = style.color;
            for (int i = 0; i < 10 && index < structure.materials.size(); ++i) {
                found = &structure.materials[index];
                if (!found->isTexture)
                    break;
                index = found->base;    // Textures are not supported
                found = nullptr;
            }
        }
        if (found) {
            const float alpha = static_cast<float>(std::clamp(std::min(found->alpha, style.alpha), 0.0, 1.0));
            m.diffuse = { color(found->diffuse, glm::vec3(0.75f)), alpha };
            m.emissive = { color(found->emissive, glm::vec3(0.0f)), alpha };
            m.specular = { color(found->specular, glm::vec3(0.0f)), alpha };
            // 0 to 1 in Asymptote, but some programs use the 0 to 128 of OpenGL
            m.shininess = static_cast<float>(std::clamp(found->shininess > 1.0 ? found->shininess / 128.0 : found->shininess, 0.0, 1.0));
        } else if (style.color != prcNone && !style.isMaterial) {
            m.diffuse = { color(style.color, glm::vec3(0.75f)), static_cast<float>(style.alpha) };
        }

        if (use == Use::Line) {
            m = lineMaterial({ glm::max(glm::vec3(m.emissive), style.color == prcNone ? glm::vec3(0.0f) : glm::vec3(m.diffuse)), m.diffuse.a });
        } else if (use == Use::VertexColors) {
            // The colors of the vertices replace the diffuse color. Without a
            // material, they are the final colors, which are not lit.
            if (!found) {
                m.diffuse = m.specular = { 0.0f, 0.0f, 0.0f, 1.0f };
                m.fresnel0 = 0.0f;
                m.lightOn = 0.0f;
            }
        }
        entry->second = addMaterial(m);
        return entry->second;
    }

    uint32_t lineColor(const glm::vec4& color) {
        const auto [entry, added] = m_LineColors.try_emplace({ color.r, color.g, color.b, color.a }, 0);
        if (added)
            entry->second = addMaterial(lineMaterial(color));
        return entry->second;
    }

    // ----- Curves -----

    void curve(const PrcStructure& structure, const PrcCurve& c, const dmat4& m, const State& state) {
        const uint32_t mat = material(structure, state.style, Use::Line);
        if (c.type == PRC_CURVE_COMPOSITE) {
            for (const auto& part : c.parts)
                curve(structure, *part, m * c.transform, state);
        } else if (c.type == PRC_CURVE_POLYLINE) {
            for (std::size_t i = 0; i + 1 < c.points.size(); ++i)
                add(lines, { { transformed(m * c.transform, dvec3(c.points[i])), transformed(m * c.transform, dvec3(c.points[i + 1])) }, mat, state.center });
        } else if (c.type == PRC_CURVE_NURBS && !c.rational && c.degree <= 3) {
            for (const Piece& piece : bezierPieces(c.degree, c.knots, c.points)) {
                auto p = elevated(piece.points.data(), c.degree, 1);
                for (dvec3& q : p)
                    q = transformed(m * c.transform, q);
                if (c.degree == 1)
                    add(lines, { { p[0], p[3] }, mat, state.center });
                else
                    add(curves, { p, mat, state.center });
            }
        } else {
            const Function f = curveFunction(c);
            for (std::size_t i = 0; i + 1 < f.breaks.size(); ++i) {
                const double start = f.breaks[i], length = f.breaks[i + 1] - f.breaks[i];
                const int n = c.type == PRC_CURVE_LINE ? 1 : c.type == PRC_CURVE_CIRCLE ? arcPieces(c.coefficientA * length) : 4;
                const double h = length / n, e = 1e-4 * h;
                for (int j = 0; j < n; ++j) {
                    const double a = start + j * h, b = a + h;
                    const dvec3 slopeA = (f.at(i, a + e) - f.at(i, a - e)) / (2.0 * e);
                    const dvec3 slopeB = (f.at(i, b + e) - f.at(i, b - e)) / (2.0 * e);
                    const dvec3 start = f.at(i, a), end = f.at(i, b);
                    std::array<dvec3, 4> p{ start, start + h / 3.0 * slopeA, end - h / 3.0 * slopeB, end };
                    if (!std::all_of(p.begin(), p.end(), isFinite))
                        continue;
                    for (dvec3& q : p)
                        q = transformed(m, q);
                    add(curves, { p, mat, state.center });
                }
            }
        }
    }

    // ----- Surfaces -----

    // Approximates a smooth function by bicubic patches that have the same
    // points and derivatives at their corners, so that there are no edges
    // between them. All functions must also work slightly outside of the range.
    template <typename F>
    void smoothSurface(F&& at, dvec2 min, dvec2 max, int nu, int nv, const dmat4& m, uint32_t mat, uint32_t center) {
        if (min.x == max.x || min.y == max.y)
            return;
        const double hu = (max.x - min.x) / nu, hv = (max.y - min.y) / nv;
        const double eu = 1e-3 * hu, ev = 1e-3 * hv;

        struct Corner { dvec3 p, u, v, uv; };
        std::vector<Corner> corners;
        for (int i = 0; i <= nu; ++i) {
            for (int j = 0; j <= nv; ++j) {
                const double u = min.x + i * hu, v = min.y + j * hv;
                Corner c;
                c.p = at(u, v);
                c.u = (at(u + eu, v) - at(u - eu, v)) * (hu / (6.0 * eu));
                c.v = (at(u, v + ev) - at(u, v - ev)) * (hv / (6.0 * ev));
                c.uv = (at(u + eu, v + ev) - at(u + eu, v - ev) - at(u - eu, v + ev) + at(u - eu, v - ev)) * (hu * hv / (36.0 * eu * ev));
                corners.push_back(c);
            }
        }

        for (int i = 0; i < nu; ++i) {
            for (int j = 0; j < nv; ++j) {
                PrcPatch patch{ { }, mat, center };
                for (int a = 0; a < 2; ++a) {
                    for (int b = 0; b < 2; ++b) {
                        const Corner& c = corners[(i + a) * (nv + 1) + j + b];
                        const double su = a ? -1.0 : 1.0, sv = b ? -1.0 : 1.0;
                        const int row = 3 * a, column = 3 * b, nextRow = 1 + a, nextColumn = 1 + b;
                        patch.points[4 * row + column] = c.p;
                        patch.points[4 * nextRow + column] = c.p + su * c.u;
                        patch.points[4 * row + nextColumn] = c.p + sv * c.v;
                        patch.points[4 * nextRow + nextColumn] = c.p + su * c.u + sv * c.v + su * sv * c.uv;
                    }
                }
                addPatch(patch, m);
            }
        }
    }

    void addPatch(PrcPatch patch, const dmat4& m) {
        for (dvec3& p : patch.points) {
            p = transformed(m, p);
            if (!isFinite(p))
                return;
        }
        add(patches, patch);
    }

    void surface(const PrcStructure& structure, const PrcSurface& s, const dmat4& m, const State& state) {
        const uint32_t mat = material(structure, state.style, Use::Surface);
        if (s.type == PRC_SURFACE_NURBS) {
            nurbs(s, m, mat, state.center);
            return;
        }

        const dmat4 t = m * s.transform;
        const dvec2 min = s.coefficientA * s.domainMin + s.coefficientB;
        const dvec2 max = s.coefficientA * s.domainMax + s.coefficientB;
        const dvec2 size = max - min;
        if (!(std::max(std::abs(size.x), std::abs(size.y)) < 1e9))
            throw PrcError("infinite surfaces are not supported");
        const double r = s.radius;
        const auto smooth = [&](auto&& at, int nu, int nv) { smoothSurface(at, min, max, nu, nv, t, mat, state.center); };

        switch (s.type) {
        case PRC_SURFACE_SPHERE:
            smooth([&](double u, double v) { return r * dvec3(std::cos(v) * std::cos(u), std::cos(v) * std::sin(u), std::sin(v)); }, arcPieces(size.x), arcPieces(size.y));
            break;
        case PRC_SURFACE_CYLINDER:
            smooth([&](double u, double v) { return dvec3(r * std::cos(u), r * std::sin(u), v); }, arcPieces(size.x), 1);
            break;
        case PRC_SURFACE_CONE:
            smooth([&](double u, double v) {
                const double radius = r + v * std::tan(s.angle);
                return dvec3(radius * std::cos(u), radius * std::sin(u), v);
            }, arcPieces(size.x), 1);
            break;
        case PRC_SURFACE_TORUS:
            smooth([&](double u, double v) {
                const double radius = r + s.minorRadius * std::cos(v);
                return dvec3(radius * std::cos(u), radius * std::sin(u), s.minorRadius * std::sin(v));
            }, arcPieces(size.x), arcPieces(size.y));
            break;
        case PRC_SURFACE_PLANE:
            smooth([](double u, double v) { return dvec3(u, v, 0.0); }, 1, 1);
            break;
        case PRC_SURFACE_RULED: {
            // u goes from one curve to the other, v along the curves
            if (!s.firstCurve || !s.secondCurve)
                return;
            const Function first = curveFunction(*s.firstCurve), second = curveFunction(*s.secondCurve);
            alongCurve(first, min.y, max.y, [&](std::size_t i, double from, double to, int pieces) {
                const std::size_t j = std::min(i, second.breaks.size() - 2);
                smoothSurface([&](double u, double v) { return (1.0 - u) * first.at(i, v) + u * second.at(j, v); },
                              { min.x, from }, { max.x, to }, 1, pieces, t, mat, state.center);
            }, s.firstCurve->type == PRC_CURVE_CIRCLE);
            break;
        }
        case PRC_SURFACE_BLEND01: {
            // A tube: u goes around the center curve, v along it. The origin
            // curve is at u = 0.
            if (!s.firstCurve || !s.secondCurve)
                return;
            const Function center = curveFunction(*s.firstCurve), origin = curveFunction(*s.secondCurve);
            alongCurve(center, min.y, max.y, [&](std::size_t i, double from, double to, int pieces) {
                const std::size_t j = std::min(i, origin.breaks.size() - 2);
                const double e = 1e-3 * (to - from);
                smoothSurface([&](double u, double v) {
                    const dvec3 c = center.at(i, v);
                    const dvec3 x = origin.at(j, v) - c;
                    const dvec3 y = glm::cross(unit(center.at(i, v + e) - center.at(i, v - e)), x);
                    return c + std::cos(u) * x + std::sin(u) * y;
                }, { min.x, from }, { max.x, to }, arcPieces(size.x), pieces, t, mat, state.center);
            }, false);
            break;
        }
        default:
            throw PrcError("surface of type " + std::to_string(s.type) + " is not supported");
        }
    }

    // Calls the function for every smooth piece of the curve between two parameters
    template <typename F>
    static void alongCurve(const Function& curve, double start, double end, F&& piece, bool circle) {
        if (circle) {
            piece(0, start, end, arcPieces(end - start));
            return;
        }
        if (start > end)
            std::swap(start, end);
        for (std::size_t i = 0; i + 1 < curve.breaks.size(); ++i) {
            const double from = std::max(start, curve.breaks[i]), to = std::min(end, curve.breaks[i + 1]);
            if (to > from)
                piece(i, from, to, 4);
        }
    }

    void nurbs(const PrcSurface& s, const dmat4& m, uint32_t mat, uint32_t center) {
        // Split along v for every u, then along u
        std::vector<std::vector<Piece>> rows;
        for (uint32_t i = 0; i < s.countU; ++i) {
            const auto row = s.points.begin() + std::size_t(i) * s.countV;
            rows.push_back(bezierPieces(s.degreeV, s.knotsV, std::vector<dvec4>(row, row + s.countV)));
        }
        const std::size_t nu = s.degreeU + 1, nv = s.degreeV + 1;
        for (std::size_t piece = 0; piece < rows[0].size(); ++piece) {
            std::vector<std::vector<Piece>> columns;
            for (std::size_t j = 0; j < nv; ++j) {
                std::vector<dvec4> column;
                for (const auto& row : rows)
                    column.push_back(row[piece].points[j]);
                columns.push_back(bezierPieces(s.degreeU, s.knotsU, column));
            }
            for (std::size_t k = 0; k < columns[0].size(); ++k) {
                std::vector<dvec4> p(nu * nv);
                bool polynomial = true;
                for (std::size_t i = 0; i < nu; ++i) {
                    for (std::size_t j = 0; j < nv; ++j) {
                        p[i * nv + j] = columns[j][k].points[i];
                        polynomial = polynomial && std::abs(p[i * nv + j].w - 1.0) < 1e-12;
                    }
                }
                if (polynomial && s.degreeU <= 3 && s.degreeV <= 3) {
                    std::array<dvec4, 16> wide;     // Cubic in v, nu rows
                    for (std::size_t i = 0; i < nu; ++i) {
                        const auto row = elevated(&p[i * nv], s.degreeV, 1);
                        for (std::size_t j = 0; j < 4; ++j)
                            wide[4 * i + j] = dvec4(row[j], 1.0);
                    }
                    PrcPatch patch{ { }, mat, center };
                    for (std::size_t j = 0; j < 4; ++j) {
                        const auto column = elevated(&wide[j], s.degreeU, 4);
                        for (std::size_t i = 0; i < 4; ++i)
                            patch.points[4 * i + j] = column[i];
                    }
                    addPatch(patch, m);
                } else {
                    const auto at = [&](double u, double v) {
                        dvec4 row[31];
                        for (std::size_t i = 0; i < nu; ++i)
                            row[i] = bezierPoint(&p[i * nv], nv, 1, v);
                        return project(bezierPoint(row, nu, 1, u));
                    };
                    smoothSurface(at, dvec2(0.0), dvec2(1.0), s.degreeU == 1 ? 1 : 6, s.degreeV == 1 ? 1 : 6, m, mat, center);
                }
            }
        }
    }

    // ----- Tessellations -----

    // Averages the normals of neighboring triangles, unless the angle between
    // them is larger than the crease angle.
    static std::vector<std::array<dvec3, 3>> calculatedNormals(const PrcTessellation& t) {
        std::vector<dvec3> faceNormals;     // The length is twice the area
        std::vector<uint32_t> start(t.points.size() + 1, 0);
        for (const auto& triangle : t.triangles) {
            const dvec3& a = t.points[triangle[0]];
            faceNormals.push_back(glm::cross(t.points[triangle[1]] - a, t.points[triangle[2]] - a));
            for (const uint32_t p : triangle)
                ++start[p + 1];
        }
        std::partial_sum(start.begin(), start.end(), start.begin());
        std::vector<uint32_t> neighbors(3 * t.triangles.size());    // The triangles at every point
        std::vector<uint32_t> next(start.begin(), start.end() - 1);
        for (uint32_t i = 0; i < t.triangles.size(); ++i)
            for (const uint32_t p : t.triangles[i])
                neighbors[next[p]++] = i;

        const double limit = std::cos(glm::radians(std::clamp(t.creaseAngle, 0.0, 180.0)));
        std::vector<std::array<dvec3, 3>> normals(t.triangles.size());
        for (uint32_t i = 0; i < t.triangles.size(); ++i) {
            const dvec3 own = unit(faceNormals[i]);
            for (int corner = 0; corner < 3; ++corner) {
                const uint32_t p = t.triangles[i][corner];
                dvec3 sum = faceNormals[i];
                // Not for the very many triangles around a single point
                if (start[p + 1] - start[p] <= 256)
                    for (uint32_t j = start[p]; j < start[p + 1]; ++j)
                        if (neighbors[j] != i && glm::dot(unit(faceNormals[neighbors[j]]), own) >= limit)
                            sum += faceNormals[neighbors[j]];
                normals[i][corner] = unit(sum);
            }
        }
        return normals;
    }

    void tessellation(const PrcStructure& structure, const PrcTessellation& t, const dmat4& m, const State& state) {
        for (const auto& line : t.lines) {
            const uint32_t mat = material(structure, state.style, Use::Line);
            for (std::size_t i = 0; i + 1 < line.points.size(); ++i)
                add(lines, { { transformed(m, t.points[line.points[i]]), transformed(m, t.points[line.points[i + 1]]) },
                             i < line.colors.size() ? lineColor(line.colors[i]) : mat, state.center });
        }
        if (t.triangles.empty())
            return;
        m_Corners += 3 * t.triangles.size();
        if (m_Corners > maxCorners)
            throw PrcError("too many triangles");

        const auto& normals = t.normals.empty() ? calculatedNormals(t) : t.normals;
        const glm::dmat3 linear(m);
        // Transforms normals up to a factor, also if the matrix is singular
        const glm::dmat3 cofactors(glm::cross(linear[1], linear[2]), glm::cross(linear[2], linear[0]), glm::cross(linear[0], linear[1]));

        // One mesh per material. Vertices with the same data are shared.
        struct Key {
            std::array<float, 7> data;
            uint32_t point;
            bool operator==(const Key& other) const { return point == other.point && data == other.data; }
        };
        struct Hash {
            std::size_t operator()(const Key& key) const {
                std::size_t h = key.point;
                for (const float f : key.data)
                    h = h * 1000003 ^ std::hash<float>()(f);
                return h;
            }
        };
        struct Building {
            Mesh mesh;
            std::unordered_map<Key, uint32_t, Hash> vertices;
        };
        std::map<uint32_t, Building> buildings;
        const bool colored = !t.colors.empty();

        for (std::size_t i = 0; i < t.triangles.size(); ++i) {
            const uint32_t style = t.styles[i] != prcNone ? t.styles[i] : state.style;
            const uint32_t mat = material(structure, style, colored ? Use::VertexColors : Use::Surface);
            Building& building = buildings[mat];
            Mesh& mesh = building.mesh;
            mesh.material = mat;
            mesh.center = state.center;

            std::array<uint32_t, 3> triangle;
            dvec3 sum{ 0.0 };
            for (int corner = 0; corner < 3; ++corner) {
                const dvec3 normal = unit(cofactors * normals[i][corner]);
                sum += normal;
                const glm::vec4 color = colored ? t.colors[i][corner] : glm::vec4(0.0f);
                const Key key{ { float(normal.x), float(normal.y), float(normal.z), color.r, color.g, color.b, color.a }, t.triangles[i][corner] };
                const auto [entry, added] = building.vertices.try_emplace(key, static_cast<uint32_t>(mesh.points.size()));
                if (added) {
                    mesh.points.push_back(transformed(m, t.points[key.point]));
                    mesh.normals.push_back(normal);
                    if (colored)
                        mesh.colors.push_back(color);
                }
                triangle[corner] = entry->second;
            }
            // The shader flips the normals of triangles that are seen from
            // behind, so their order must match the normals.
            const dvec3& a = mesh.points[triangle[0]];
            if (glm::dot(glm::cross(mesh.points[triangle[1]] - a, mesh.points[triangle[2]] - a), sum) < 0.0)
                std::swap(triangle[1], triangle[2]);
            mesh.triangles.push_back(triangle);
        }
        for (auto& [mat, building] : buildings)
            meshes.push_back(std::move(building.mesh));
    }
};

// ----- Camera -----

struct Camera {
    dmat4 worldToEye{ 1.0 };    // The eye looks along -z, with y pointing up
    double distance{ 1.0 };     // From the eye to the center of rotation
};

struct Box {
    dvec3 min{ std::numeric_limits<double>::infinity() };
    dvec3 max{ -std::numeric_limits<double>::infinity() };

    void add(const dvec3& p) {
        min = glm::min(min, p);
        max = glm::max(max, p);
    }
};

// Half the visible height of a fit to the given side, for half its visible size
double halfHeight(Pdf3dView::Fit fit, double halfSize, double width, double height) {
    switch (fit) {
    case Pdf3dView::Fit::Width: return halfSize * height / width;
    case Pdf3dView::Fit::Min: return halfSize * height / std::min(width, height);
    case Pdf3dView::Fit::Max: return halfSize * height / std::max(width, height);
    default: return halfSize;
    }
}

}

std::unique_ptr<V3dFile> loadPrc(const uint8_t* data, std::size_t size, const Pdf3dView* view, double width, double height) {
    const PrcDocument document(data, size);
    Scene scene(document);

    std::vector<std::string> warnings = document.warnings;
    warnings.insert(warnings.end(), scene.warnings.begin(), scene.warnings.end());
    std::sort(warnings.begin(), warnings.end());
    warnings.erase(std::unique(warnings.begin(), warnings.end()), warnings.end());
    for (const std::string& warning : warnings)
        std::cerr << "v3d: PRC file is not shown completely: " << warning << std::endl;
    if (scene.empty())
        throw PrcError("the PRC file has nothing that can be shown");

    if (!(width >= 1.0 && width < 1e6 && height >= 1.0 && height < 1e6))
        width = height = 500.0;

    auto file = std::make_unique<V3dFile>();
    V3dHeaderInfo& header = file->headerInfo;
    header.canvasWidth = static_cast<UINT>(std::lround(width));
    header.canvasHeight = static_cast<UINT>(std::lround(height));
    // The defaults of Asymptote
    header.zoomFactor = 1.05;
    header.zoomPinchFactor = 10.0;
    header.zoomPinchCap = 100.0;
    header.zoomStep = 0.1;
    header.shiftHoldDistance = 20.0;
    header.shiftWaitTime = 200.0;
    header.vibrateTime = 25.0;

    Box box;
    scene.forEachPoint([&](const dvec3& p) { box.add(p); });
    const dvec3 middle = 0.5 * (box.min + box.max);
    const double radius = std::max(0.5 * glm::length(box.max - box.min), 1e-6);
    joinPatches(scene.patches, scene.materials, radius);

    dmat4 worldToEye;
    double distance = 0.0;
    double halfVisible = 0.0;   // Half the visible height at the center of rotation
    const Pdf3dView* camera = view;
    // Without any options, media9 writes a camera at a distance of 1e-9
    if (camera && camera->distance > 0.0 && camera->distance < 1e-6 * radius)
        camera = nullptr;
    if (camera) {
        // The PDF camera looks along +z. Turning it around y gives the eye.
        const auto& c = camera->cameraToWorld;
        dmat4 eyeToWorld{ dvec4(-c[0], -c[1], -c[2], 0.0), dvec4(c[3], c[4], c[5], 0.0), dvec4(-c[6], -c[7], -c[8], 0.0), dvec4(c[9], c[10], c[11], 1.0) };
        if (std::abs(glm::determinant(eyeToWorld)) > 1e-9)
            worldToEye = glm::inverse(eyeToWorld);
        else
            camera = nullptr;
    }
    if (view)
        header.background = { view->background[0], view->background[1], view->background[2], 1.0f };
    if (camera) {
        header.orthographic = camera->orthographic;
        distance = camera->distance;
        if (!(distance > 0.0))
            distance = std::max(-transformed(worldToEye, middle).z, radius);
        if (camera->orthographic) {
            const double scale = camera->scale > 0.0 ? camera->scale : 1.0;
            halfVisible = halfHeight(camera->fit, camera->fit == Pdf3dView::Fit::Absolute ? 0.5 * height / scale : 0.5 / scale, width, height);
        } else {
            const double angle = glm::radians(std::clamp(camera->angleOfView, 0.01, 179.0));
            halfVisible = distance * halfHeight(camera->fit, std::tan(0.5 * angle), width, height);
        }
    } else {
        // Labels are parallel to the original view plane. Otherwise, look from
        // the front right and above, with the z axis pointing up.
        dvec3 z = unit(dvec3(5.0, 4.0, 3.0));
        dvec3 y = unit(dvec3(0.0, 0.0, 1.0) - z.z * z);
        if (scene.labelTransform) {
            const glm::dmat3 label(*scene.labelTransform);
            const dvec3 normal = unit(glm::cross(label[0], label[1]));
            if (glm::length(normal) > 0.5) {
                z = normal;
                y = unit(glm::cross(z, unit(label[0])));
            }
        }
        const dvec3 x = glm::cross(y, z);
        const double angle = glm::radians(30.0);
        const double fit = std::min(1.0, width / height);
        distance = radius / std::sin(0.5 * angle) / fit;
        halfVisible = distance * std::tan(0.5 * angle);
        const dvec3 eye = middle + distance * z;
        worldToEye = glm::inverse(dmat4{ dvec4(x, 0.0), dvec4(y, 0.0), dvec4(z, 0.0), dvec4(eye, 1.0) });
    }

    // The depth range has to contain the scene for every rotation around the center
    const dvec3 center{ 0.0, 0.0, -distance };
    double depth = 0.0;
    scene.forEachPoint([&](const dvec3& p) { depth = std::max(depth, glm::length(transformed(worldToEye, p) - center)); });
    depth = std::max(1.001 * depth, 1e-3 * distance);
    header.minBound.z = -distance - depth;
    header.maxBound.z = -distance + depth;
    if (!header.orthographic)
        header.maxBound.z = std::min(header.maxBound.z, -0.05 * distance);
    file->rotationCenterZ = -distance;

    header.angleOfView = 2.0 * std::atan(halfVisible / distance);
    const double front = header.orthographic ? 1.0 : -header.maxBound.z / distance;
    header.maxBound.y = front * halfVisible;
    header.maxBound.x = header.maxBound.y * width / height;
    header.minBound.x = -header.maxBound.x;
    header.minBound.y = -header.maxBound.y;

    // The default light of Asymptote. Like the headlamp in the PDF, it moves with
    // the camera, but comes from the side. The sides facing away from it would be
    // black, so a part of the light comes from everywhere in front of the scene.
    // Together, they are about as bright as the light of Asymptote alone.
    if (!view || view->lights) {
        constexpr double direct = 0.45, ambient = 0.6;
        const auto light = [&](const dvec3& direction, double brightness) {
            const float b = static_cast<float>(brightness);
            header.lights.push_back({ { direction.x, direction.y, direction.z }, { b, b, b } });
        };
        const double theta = glm::radians(42.0), phi = glm::radians(48.0);
        light({ std::sin(theta) * std::cos(phi), std::sin(theta) * std::sin(phi), std::cos(theta) }, direct);

        // Evenly distributed on the hemisphere. A surface that faces the camera
        // gets half of the sum of their brightness. They are brighter at the top
        // left, so that all visible sides of a cube look different.
        const dvec3 bright{ -0.5, std::sqrt(0.75), 0.0 };
        constexpr int count = 12;
        for (int i = 0; i < count; ++i) {
            const double z = (i + 0.5) / count, r = std::sqrt(1.0 - z * z), angle = i * pi * (3.0 - std::sqrt(5.0));
            // Every light would be visible as a highlight on shiny surfaces. In
            // the shader, the diffuse light is proportional to the length of the
            // direction, but highlights are not. So they disappear for a long
            // direction with a dark color. The shader then also removes a part of
            // the diffuse light (Fresnel), which is added here again.
            constexpr double length = 1000.0;
            const double fresnel = std::pow(1.0 - z, 5.0);
            const dvec3 direction{ r * std::cos(angle), r * std::sin(angle), z };
            const double brightness = 2.0 * ambient / count * (1.0 + 0.4 * glm::dot(direction, bright));
            light(length * direction, brightness / length / (1.0 - fresnel));
        }
    }

    // Move everything in front of the eye
    file->materials = std::move(scene.materials);
    for (const dvec3& p : scene.centers)
        file->centers.push_back(transformed(worldToEye, p));
    for (const PrcPatch& patch : scene.patches) {
        std::array<TRIPLE, 16> p;
        std::transform(patch.points.begin(), patch.points.end(), p.begin(), [&](const dvec3& q) { return transformed(worldToEye, q); });
        if (patch.colors)
            file->objects.push_back(std::make_unique<V3dBezierPatchWithCornerColors>(p, patch.center, patch.material, *patch.colors));
        else
            file->objects.push_back(std::make_unique<V3dBezierPatch>(p, patch.center, patch.material));
    }
    for (const Curve& curve : scene.curves) {
        std::array<TRIPLE, 4> p;
        std::transform(curve.points.begin(), curve.points.end(), p.begin(), [&](const dvec3& q) { return transformed(worldToEye, q); });
        file->objects.push_back(std::make_unique<V3dBezierCurve>(p, curve.center, curve.material));
    }
    for (const Line& line : scene.lines)
        file->objects.push_back(std::make_unique<V3dLineSegment>(std::array<TRIPLE, 2>{ transformed(worldToEye, line.points[0]), transformed(worldToEye, line.points[1]) }, line.center, line.material));
    for (const Point& point : scene.points)
        file->objects.push_back(std::make_unique<V3dPixel>(transformed(worldToEye, point.position), point.width, point.material));

    const glm::dmat3 rotation(worldToEye);
    const bool mirrored = glm::determinant(rotation) < 0.0;
    for (Mesh& mesh : scene.meshes) {
        for (dvec3& p : mesh.points)
            p = transformed(worldToEye, p);
        for (dvec3& n : mesh.normals)
            n = unit(rotation * n);
        if (mirrored)
            for (auto& triangle : mesh.triangles)
                std::swap(triangle[1], triangle[2]);
        file->objects.push_back(std::make_unique<V3dTriangleGroup>(std::move(mesh.points), std::move(mesh.normals), std::move(mesh.colors), std::move(mesh.triangles), mesh.center, mesh.material));
    }
    return file;
}
