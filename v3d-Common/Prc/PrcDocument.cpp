#include "PrcDocument.h"

#include "PrcBitStream.h"

#include <algorithm>
#include <cmath>
#include <functional>

namespace {

enum : uint32_t {
    TYPE_ROOT = 0,

    TYPE_CONTEXT = 141,
    TYPE_WIRE_EDGE = 145,
    TYPE_FACE = 149,
    TYPE_SHELL = 150,
    TYPE_CONNEX = 151,
    TYPE_SINGLE_WIRE_BODY = 153,
    TYPE_BREP_DATA = 154,
    TYPE_SINGLE_WIRE_BODY_COMPRESS = 155,
    TYPE_BREP_DATA_COMPRESS = 156,

    TYPE_TESS_3D = 172,
    TYPE_TESS_3D_COMPRESSED = 173,
    TYPE_TESS_FACE = 174,
    TYPE_TESS_WIRE = 175,
    TYPE_TESS_MARKUP = 176,

    TYPE_ATTRIBUTE = 201,
    TYPE_CARTESIAN_TRANSFORMATION = 202,
    TYPE_GENERAL_TRANSFORMATION = 207,

    TYPE_MODEL_FILE = 301,
    TYPE_FILE_STRUCTURE = 302,
    TYPE_GLOBALS = 303,
    TYPE_TREE = 304,
    TYPE_TESSELLATION = 305,
    TYPE_GEOMETRY = 306,
    TYPE_EXTRA_GEOMETRY = 307,
    TYPE_PRODUCT = 310,
    TYPE_PART = 311,

    TYPE_STYLE = 701,
    TYPE_MATERIAL = 702,
    TYPE_PICTURE = 703,
    TYPE_TEXTURE_APPLICATION = 711,
    TYPE_TEXTURE_DEFINITION = 712,
    TYPE_LINE_PATTERN = 721,
};

enum : uint32_t {
    TRANSLATE = 0x01,
    ROTATE = 0x02,
    MIRROR = 0x04,
    SCALE = 0x08,
    NON_UNIFORM_SCALE = 0x10,
    NON_ORTHO = 0x20,
    HOMOGENEOUS = 0x40,
};

// Bounds the memory for vertices that small files can refer to many times.
constexpr std::size_t maxTriangles = 20000000;

[[noreturn]] void unsupported(const std::string& what, uint32_t type) {
    throw PrcError(what + " of type " + std::to_string(type) + " is not supported");
}

glm::dmat4 matrix(const glm::dvec3& x, const glm::dvec3& y, const glm::dvec3& z, const glm::dvec3& origin) {
    return { glm::dvec4(x, 0.0), glm::dvec4(y, 0.0), glm::dvec4(z, 0.0), glm::dvec4(origin, 1.0) };
}

// Reads one section of the file.
class Reader {
public:
    Reader(PrcBitStream& stream)
        : in(stream) { }

    void globals(PrcStructure& s) {
        schemas();
        expect(TYPE_GLOBALS, "globals");
        base(false);
        for (uint32_t i = 0, n = in.count(4); i < n; ++i)
            uniqueId();
        in.real();  // Tessellation chord height ratio and angle
        in.real();

        in.string();
        for (uint32_t i = 0, n = in.count(3); i < n; ++i) {
            in.string();
            in.unsignedInteger();
            for (uint32_t j = 0, keys = in.count(9); j < keys; ++j) {
                in.unsignedInteger();
                in.character();
            }
        }

        for (uint32_t i = 0, n = in.count(6); i < n; ++i)
            s.colors.push_back(glm::clamp(glm::vec3(in.vec3()), 0.0f, 1.0f));
        for (uint32_t i = 0, n = in.count(); i < n; ++i)
            picture();
        for (uint32_t i = 0, n = in.count(); i < n; ++i)
            textureDefinition();
        for (uint32_t i = 0, n = in.count(); i < n; ++i)
            s.materials.push_back(material());
        for (uint32_t i = 0, n = in.count(); i < n; ++i)
            linePattern();
        for (uint32_t i = 0, n = in.count(); i < n; ++i)
            s.styles.push_back(style());
        if (in.unsignedInteger() > 0)
            throw PrcError("fill patterns are not supported");
        for (uint32_t i = 0, n = in.count(); i < n; ++i)
            s.coordinateSystems.push_back(item(0).transform);
    }

    void tree(PrcStructure& s) {
        expect(TYPE_TREE, "tree");
        base(false);
        for (uint32_t i = 0, n = in.count(); i < n; ++i)
            s.parts.push_back(part());
        for (uint32_t i = 0, n = in.count(); i < n; ++i)
            s.products.push_back(product());
    }

    void tessellations(PrcStructure& s) {
        expect(TYPE_TESSELLATION, "tessellation");
        base(false);
        for (uint32_t i = 0, n = in.count(); i < n; ++i)
            s.tessellations.push_back(tessellation());
    }

    void geometry(PrcStructure& s) {
        expect(TYPE_GEOMETRY, "geometry");
        base(false);
        for (uint32_t i = 0, n = in.count(); i < n; ++i) {
            // Filled in place, to keep the bodies before one that cannot be read
            s.contexts.emplace_back();
            context(s.contexts.back());
        }
    }

    void extraGeometry(PrcStructure& s) {
        expect(TYPE_EXTRA_GEOMETRY, "extra geometry");
        base(false);
        const uint32_t n = in.count();
        for (uint32_t i = 0; i < n && i < s.contexts.size(); ++i) {
            for (uint32_t j = 0, bodies = in.count(); j < bodies; ++j) {
                const uint32_t type = in.unsignedInteger();
                if (type == TYPE_BREP_DATA_COMPRESS || type == TYPE_SINGLE_WIRE_BODY_COMPRESS || type == TYPE_TESS_3D_COMPRESSED)
                    in.real();
            }

            std::vector<PrcFace*> faces;
            for (PrcBody& body : s.contexts[i])
                for (PrcFace& face : body.faces)
                    faces.push_back(&face);

            current = { };
            for (uint32_t j = 0, types = in.count(); j < types; ++j) {
                const uint32_t type = in.unsignedInteger();
                for (uint32_t k = 0, elements = in.count(); k < elements; ++k) {
                    if (!in.bit())
                        continue;
                    const PrcGraphics g = graphics();
                    if (type == TYPE_FACE && k < faces.size())
                        faces[k]->graphics = g;
                }
            }
        }
    }

    void modelFile(PrcDocument& document) {
        schemas();
        expect(TYPE_MODEL_FILE, "model file");
        base(false);
        in.bit();   // Unit
        in.real();
        for (uint32_t i = 0, n = in.count(); i < n; ++i) {
            const auto structure = document.structureIndex.find(uniqueId());
            const uint32_t product = index();
            const bool active = in.bit();
            if (active && structure != document.structureIndex.end())
                document.roots.push_back({ structure->second, product });
        }
    }

private:
    PrcBitStream& in;
    std::string currentName;
    PrcGraphics current;

    // ----- Basic elements -----

    void expect(uint32_t type, const char* what) {
        if (in.unsignedInteger() != type)
            throw PrcError(std::string("expected ") + what);
    }

    // Indices are stored plus 1, with 0 for none
    uint32_t index() { return in.unsignedInteger() - 1; }

    PrcId uniqueId() {
        PrcId id;
        for (uint32_t& word : id)
            word = in.unsignedInteger();
        return id;
    }

    void schemas() {
        if (in.unsignedInteger() != 0)
            throw PrcError("files with schemas are not supported");
    }

    void userData() { in.skipBits(in.unsignedInteger()); }

    std::string name() {
        if (!in.bit())
            currentName = in.string();
        return currentName;
    }

    void attributeTitle() {
        if (in.bit())
            in.unsignedInteger();
        else
            in.string();
    }

    void attributes() {
        for (uint32_t i = 0, n = in.count(); i < n; ++i) {
            expect(TYPE_ATTRIBUTE, "attribute");
            attributeTitle();
            for (uint32_t j = 0, keys = in.count(); j < keys; ++j) {
                attributeTitle();
                switch (const uint32_t type = in.unsignedInteger()) {
                case 0: break;
                case 1: in.integer(); break;
                case 2: in.real(); break;
                case 3: in.unsignedInteger(); break;
                case 4: in.string(); break;
                default: unsupported("attribute", type);
                }
            }
        }
    }

    // referable: entities that references can point to have three identifiers
    std::string base(bool referable) {
        attributes();
        const std::string result = name();
        if (referable) {
            in.unsignedInteger();
            in.unsignedInteger();
            in.unsignedInteger();
        }
        return result;
    }

    PrcGraphics graphics() {
        if (!in.bit()) {
            current.layer = index();
            current.style = index();
            current.behaviour = in.character();
            current.behaviour |= uint32_t(in.character()) << 8;
        }
        return current;
    }

    // Topological and geometrical entities
    void baseInformation() {
        if (in.bit()) {
            attributes();
            name();
            in.unsignedInteger();
        }
    }

    // ----- Transformations -----

    glm::dmat4 transformation3d() {
        const uint32_t type = in.unsignedInteger();
        glm::dmat4 m{ 1.0 };
        if (type == TYPE_GENERAL_TRANSFORMATION) {
            for (int column = 0; column < 4; ++column)
                for (int row = 0; row < 4; ++row)
                    m[column][row] = in.real();
            return m;
        }
        if (type != TYPE_CARTESIAN_TRANSFORMATION)
            unsupported("transformation", type);

        const uint32_t behaviour = in.character();
        glm::dvec3 origin{ 0.0 }, x{ 1.0, 0.0, 0.0 }, y{ 0.0, 1.0, 0.0 }, z{ 0.0, 0.0, 1.0 }, scale{ 1.0 };
        if (behaviour & TRANSLATE)
            origin = in.vec3();
        if (behaviour & NON_ORTHO) {
            x = in.vec3();
            y = in.vec3();
            z = in.vec3();
        } else if (behaviour & ROTATE) {
            x = in.vec3();
            y = in.vec3();
            z = glm::cross(x, y);
        }
        if (behaviour & MIRROR)
            z = -z;
        if (behaviour & NON_UNIFORM_SCALE)
            scale = in.vec3();
        else if (behaviour & SCALE)
            scale = glm::dvec3(in.real());
        if (behaviour & HOMOGENEOUS)
            for (int i = 0; i < 4; ++i)
                in.real();
        return matrix(scale.x * x, scale.y * y, scale.z * z, origin);
    }

    // The placement of a curve or surface
    glm::dmat4 placement(bool is3d) {
        if (!in.bit())
            return glm::dmat4{ 1.0 };
        const uint32_t behaviour = in.character();
        const auto vector = [&] { return is3d ? in.vec3() : glm::dvec3(in.vec2(), 0.0); };
        glm::dvec3 origin{ 0.0 }, x{ 1.0, 0.0, 0.0 }, y{ 0.0, 1.0, 0.0 };
        double scale = 1.0;
        if (behaviour & TRANSLATE)
            origin = vector();
        if (behaviour & ROTATE) {
            x = vector();
            y = vector();
        }
        if (behaviour & SCALE)
            scale = in.real();
        return matrix(scale * x, scale * y, scale * glm::cross(x, y), origin);
    }

    // ----- Globals -----

    void picture() {
        expect(TYPE_PICTURE, "picture");
        base(false);
        in.integer();
        in.unsignedInteger();
        in.unsignedInteger();
        in.unsignedInteger();
    }

    void textureDefinition() {
        expect(TYPE_TEXTURE_DEFINITION, "texture definition");
        base(true);
        in.unsignedInteger();
        const uint32_t dimension = in.character();
        if (in.integer() != 1)
            throw PrcError("texture mapping is not supported");
        in.unsignedInteger();
        for (uint32_t i = 0, n = in.count(); i < n; ++i)
            in.real();
        for (uint32_t i = 0, n = in.count(); i < n; ++i)
            in.character();
        const int32_t function = in.integer();
        if (function == 3)      // Blend with a color
            for (int i = 0; i < 4; ++i)
                in.real();
        if (in.integer() != 0)
            in.integer();
        if (in.integer() != 0)
            in.integer();
        if (in.character() & 0x02) {    // Alpha test
            in.integer();
            in.real();
        }
        for (uint32_t i = 0; i < std::clamp(dimension, 1u, 3u); ++i)
            in.integer();
        if (in.bit())
            throw PrcError("texture transformation is not supported");
    }

    PrcMaterial material() {
        PrcMaterial m;
        const uint32_t type = in.unsignedInteger();
        base(true);
        if (type == TYPE_TEXTURE_APPLICATION) {
            m.isTexture = true;
            m.base = index();
            in.unsignedInteger();
            in.unsignedInteger();
            in.unsignedInteger();
        } else if (type == TYPE_MATERIAL) {
            color();    // Ambient
            m.diffuse = color();
            m.emissive = color();
            m.specular = color();
            m.shininess = in.real();
            in.real();
            m.alpha = in.real();
            in.real();
            in.real();
        } else {
            unsupported("material", type);
        }
        return m;
    }

    // Colors are referred to by the index of their first component
    uint32_t color() {
        const uint32_t i = index();
        return i == prcNone ? prcNone : i / 3;
    }

    void linePattern() {
        expect(TYPE_LINE_PATTERN, "line pattern");
        base(true);
        for (uint32_t i = 0, n = in.count(); i < n; ++i)
            in.real();
        in.real();
        in.bit();
    }

    PrcStyle style() {
        expect(TYPE_STYLE, "style");
        base(true);
        PrcStyle s;
        s.lineWidth = in.real();
        in.bit();
        in.unsignedInteger();
        s.isMaterial = in.bit();
        s.color = s.isMaterial ? index() : color();
        if (in.bit()) {
            const uint32_t alpha = in.character();
            s.alpha = alpha == 255 ? 1.0 : alpha / 256.0;
        }
        for (int i = 0; i < 3; ++i)
            if (in.bit())
                in.character();
        return s;
    }

    // ----- Tree -----

    void noMarkups(int counts) {
        for (int i = 0; i < counts; ++i)
            if (in.unsignedInteger() != 0)
                throw PrcError("markups, views and filters are not supported");
    }

    PrcItem item(int depth) {
        if (depth > 100)
            throw PrcError("items are nested too deeply");
        PrcItem r;
        r.type = in.unsignedInteger();
        r.name = base(true);
        r.graphics = graphics();
        r.coordinateSystem = index();
        r.tessellation = index();
        switch (r.type) {
        case PRC_ITEM_BREP:
        case PRC_ITEM_CURVE:
            if (in.bit()) {
                r.context = index();
                r.body = index();
            }
            if (r.type == PRC_ITEM_BREP)
                in.bit();
            break;
        case PRC_ITEM_POINTS:
            for (uint32_t i = 0, n = in.count(6); i < n; ++i)
                r.points.push_back(in.vec3());
            break;
        case PRC_ITEM_POLY_BREP:
            in.bit();
            break;
        case PRC_ITEM_POLY_WIRE:
            break;
        case PRC_ITEM_SET:
            for (uint32_t i = 0, n = in.count(); i < n; ++i)
                r.children.push_back(item(depth + 1));
            break;
        case PRC_ITEM_COORDINATE_SYSTEM:
            r.transform = transformation3d();
            break;
        default:
            unsupported("item", r.type);
        }
        userData();
        return r;
    }

    PrcPart part() {
        expect(TYPE_PART, "part");
        PrcPart p;
        p.name = base(true);
        p.graphics = graphics();
        in.vec3();  // Bounding box
        in.vec3();
        for (uint32_t i = 0, n = in.count(); i < n; ++i)
            p.items.push_back(item(0));
        noMarkups(5);
        userData();
        return p;
    }

    PrcReference reference() {
        PrcReference r;
        r.index = index();
        if (r.index != prcNone) {
            r.sameStructure = in.bit();
            if (!r.sameStructure)
                r.structure = uniqueId();
        }
        return r;
    }

    PrcProduct product() {
        expect(TYPE_PRODUCT, "product");
        PrcProduct p;
        p.name = base(true);
        p.graphics = graphics();
        p.part = index();
        p.prototype = reference();
        p.external = reference();
        for (uint32_t i = 0, n = in.count(); i < n; ++i)
            p.children.push_back(in.unsignedInteger());
        in.character();
        in.bit();   // Unit
        in.real();
        in.character();
        in.integer();
        if (in.bit())
            p.transform = transformation3d();
        noMarkups(6);
        if (in.bit())
            throw PrcError("filters are not supported");
        noMarkups(2);
        userData();
        return p;
    }

    // ----- Tessellation -----

    std::vector<double> reals() {
        std::vector<double> values;
        for (uint32_t i = 0, n = in.count(2); i < n; ++i)
            values.push_back(in.real());
        return values;
    }

    std::vector<uint32_t> integers() {
        std::vector<uint32_t> values;
        for (uint32_t i = 0, n = in.count(); i < n; ++i)
            values.push_back(in.unsignedInteger());
        return values;
    }

    static std::vector<glm::dvec3> vectors(const std::vector<double>& values) {
        std::vector<glm::dvec3> result;
        for (std::size_t i = 0; i + 2 < values.size(); i += 3)
            result.push_back({ values[i], values[i + 1], values[i + 2] });
        return result;
    }

    // Colors that repeat the one before are stored in one bit
    std::vector<glm::vec4> colors(std::size_t count, bool alpha) {
        if (in.bit())
            throw PrcError("compressed vertex colors are not supported");
        in.checkedCount(count, 1);
        std::vector<glm::vec4> result;
        glm::vec4 value{ 1.0f };
        for (std::size_t i = 0; i < count; ++i) {
            if (i == 0 || !in.bit())
                for (int j = 0; j < (alpha ? 4 : 3); ++j)
                    value[j] = in.character() / 255.0f;
            result.push_back(value);
        }
        return result;
    }

    PrcTessellation tessellation() {
        PrcTessellation t;
        const uint32_t type = in.unsignedInteger();
        if (type == TYPE_TESS_3D_COMPRESSED)
            throw PrcError("highly compressed tessellations are not supported");
        if (type != TYPE_TESS_3D && type != TYPE_TESS_WIRE && type != TYPE_TESS_MARKUP)
            unsupported("tessellation", type);

        in.bit();
        t.points = vectors(reals());

        if (type == TYPE_TESS_MARKUP) {
            integers();
            for (uint32_t i = 0, n = in.count(); i < n; ++i)
                in.string();
            in.string();
            in.character();
        } else if (type == TYPE_TESS_WIRE) {
            wires(t);
        } else {
            in.bit();
            in.bit();
            if (in.bit()) {
                in.character();
                t.creaseAngle = in.real();
            }
            const std::vector<glm::dvec3> normals = vectors(reals());
            integers();     // Wire indices: the edges of the faces are not drawn
            const std::vector<uint32_t> indices = integers();
            for (uint32_t i = 0, n = in.count(); i < n; ++i)
                tessellatedFace(t, normals, indices);
            reals();        // Texture coordinates
        }
        return t;
    }

    void wires(PrcTessellation& t) {
        const std::vector<uint32_t> indices = integers();
        std::size_t segments = 0;
        for (std::size_t i = 0; i < indices.size();) {
            const uint32_t flags = indices[i];
            const std::size_t count = flags & 0x0fffffff;
            ++i;
            if (count > indices.size() - i)
                throw PrcError("invalid wire");
            PrcTessellation::Line line;
            if (flags & 0x20000000 && !t.lines.empty() && !t.lines.back().points.empty())
                line.points.push_back(t.lines.back().points.back());    // Continues the last wire
            for (std::size_t j = 0; j < count; ++j)
                line.points.push_back(pointIndex(t, indices[i + j]));
            if (flags & 0x10000000 && !line.points.empty())
                line.points.push_back(line.points.front());
            i += count;
            if (line.points.size() > 1)
                segments += line.points.size() - 1;
            t.lines.push_back(std::move(line));
        }

        if (in.bit()) {
            const bool alpha = in.bit();
            const bool perSegment = in.bit();
            if (!perSegment)
                segments += std::count_if(t.lines.begin(), t.lines.end(), [](const auto& line) { return !line.points.empty(); });
            const std::vector<glm::vec4> all = colors(segments, alpha);
            std::size_t next = 0;
            for (auto& line : t.lines) {
                if (line.points.empty())
                    continue;
                for (std::size_t i = 0; i + 1 < line.points.size(); ++i, ++next)
                    line.colors.push_back(perSegment ? all[next] : 0.5f * (all[next] + all[next + 1]));
                if (!perSegment)
                    ++next;
            }
        }
    }

    static uint32_t pointIndex(const PrcTessellation& t, uint32_t index) {
        if (index / 3 >= t.points.size())
            throw PrcError("invalid point index");
        return index / 3;
    }

    void tessellatedFace(PrcTessellation& t, const std::vector<glm::dvec3>& normals, const std::vector<uint32_t>& indices) {
        expect(TYPE_TESS_FACE, "tessellated face");
        std::vector<uint32_t> styles;
        for (uint32_t i = 0, n = in.count(); i < n; ++i)
            styles.push_back(index());
        in.unsignedInteger();
        integers();
        const uint32_t entities = in.unsignedInteger();
        std::size_t next = in.unsignedInteger();
        const std::vector<uint32_t> sizes = integers();
        const uint32_t textures = in.unsignedInteger();
        if (textures > 16)
            throw PrcError("too many texture coordinates");

        const bool hasNormals = !normals.empty();
        const std::size_t firstTriangle = t.triangles.size();

        struct Vertex {
            uint32_t point;
            glm::dvec3 normal;
        };
        std::vector<Vertex> vertices;                       // In the order of their colors
        std::vector<std::array<std::size_t, 3>> corners;    // Indices into vertices

        const auto nextIndex = [&] {
            if (next >= indices.size())
                throw PrcError("invalid triangle index");
            return indices[next++];
        };
        const auto readNormal = [&] {
            const uint32_t i = nextIndex() / 3;
            if (i >= normals.size())
                throw PrcError("invalid normal index");
            return normals[i];
        };
        const auto addTriangle = [&](std::size_t a, std::size_t b, std::size_t c) {
            if (firstTriangle + corners.size() >= maxTriangles)
                throw PrcError("too many triangles");
            corners.push_back({ a, b, c });
        };

        std::size_t size = 0;
        const auto nextSize = [&] {
            if (size >= sizes.size())
                throw PrcError("invalid number of triangles");
            return sizes[size++];
        };
        // One bit for each way to store triangles: each of triangles, fans and
        // stripes with one normal per vertex or one normal in total, and all of
        // them without and with texture coordinates.
        for (int kind = 0; kind < 16; ++kind) {
            if (!(entities & (1u << kind)))
                continue;
            const int shape = kind % 4;
            if (shape == 0)
                throw PrcError("polygons are not supported");
            const bool oneNormal = (kind / 4) % 2 == 1;
            const uint32_t textureIndices = kind >= 8 ? std::max(textures, 1u) : 0;

            // Appends a triangle, fan or stripe with this number of vertices
            const auto read = [&](std::size_t count, bool single) {
                const std::size_t first = vertices.size();
                glm::dvec3 normal{ 0.0 };
                if (hasNormals && single)
                    normal = readNormal();
                for (std::size_t i = 0; i < count; ++i) {
                    if (hasNormals && !single)
                        normal = readNormal();
                    for (uint32_t j = 0; j < textureIndices; ++j)
                        nextIndex();
                    vertices.push_back({ pointIndex(t, nextIndex()), normal });
                }
                for (std::size_t i = 2; i < count; ++i) {
                    if (shape == 2)
                        addTriangle(first, first + i - 1, first + i);
                    else if (i % 2 == 0)
                        addTriangle(first + i - 2, first + i - 1, first + i);
                    else
                        addTriangle(first + i - 1, first + i - 2, first + i);
                }
            };

            const uint32_t count = nextSize();
            for (uint32_t i = 0; i < count; ++i) {
                if (shape == 1) {
                    read(3, oneNormal);
                } else {
                    const uint32_t length = nextSize();
                    read(length & 0x3fffffff, oneNormal && (length & 0x40000000));
                }
            }
        }

        std::vector<glm::vec4> vertexColors;
        if (in.bit()) {
            const bool alpha = in.bit();
            vertexColors = colors(vertices.size(), alpha);
        }
        if (!styles.empty())
            in.unsignedInteger();

        // Either all triangles have colors or none
        const bool hasColors = !vertexColors.empty() || !t.colors.empty();
        if (hasColors)
            t.colors.resize(firstTriangle, { glm::vec4(1.0f), glm::vec4(1.0f), glm::vec4(1.0f) });
        for (std::size_t i = 0; i < corners.size(); ++i) {
            const auto& c = corners[i];
            t.triangles.push_back({ vertices[c[0]].point, vertices[c[1]].point, vertices[c[2]].point });
            if (hasNormals)
                t.normals.push_back({ vertices[c[0]].normal, vertices[c[1]].normal, vertices[c[2]].normal });
            if (!vertexColors.empty())
                t.colors.push_back({ vertexColors[c[0]], vertexColors[c[1]], vertexColors[c[2]] });
            else if (hasColors)
                t.colors.push_back({ glm::vec4(1.0f), glm::vec4(1.0f), glm::vec4(1.0f) });
            t.styles.push_back(styles.size() == corners.size() ? styles[i] : styles.empty() ? prcNone : styles[0]);
        }
    }

    // ----- Geometry -----

    // Entities that are shared are stored once and referred to by an index. This
    // happens for the edges between faces, which are not supported anyway.
    bool pointer(uint32_t& type) {
        if (in.bit())
            throw PrcError("shared geometry is not supported");
        type = in.unsignedInteger();
        return type != TYPE_ROOT;
    }

    void context(std::vector<PrcBody>& bodies) {
        expect(TYPE_CONTEXT, "context");
        base(false);
        in.character();
        in.real();
        in.real();
        if (in.bit())
            in.real();
        if (in.bit())
            in.real();
        for (uint32_t i = 0, n = in.count(); i < n; ++i)
            bodies.push_back(body());
    }

    PrcBody body() {
        PrcBody b;
        const uint32_t type = in.unsignedInteger();
        if (type != TYPE_SINGLE_WIRE_BODY && type != TYPE_BREP_DATA && type != TYPE_BREP_DATA_COMPRESS)
            unsupported("body", type);
        baseInformation();
        const uint32_t behaviour = in.character();

        if (type == TYPE_SINGLE_WIRE_BODY) {
            uint32_t edge;
            if (pointer(edge)) {
                if (edge != TYPE_WIRE_EDGE)
                    unsupported("wire", edge);
                baseInformation();
                b.curve = curve(0);
                if (in.bit()) {
                    const glm::dvec2 interval = in.vec2();
                    if (b.curve)
                        b.curve->interval = interval;
                }
            }
        } else if (type == TYPE_BREP_DATA) {
            for (uint32_t i = 0, n = in.count(); i < n; ++i)
                connex(b);
            if (behaviour != 0) {
                in.vec3();
                in.vec3();
            }
        } else {
            compressedFaces(b);
        }
        return b;
    }

    void connex(PrcBody& b) {
        uint32_t type;
        if (!pointer(type))
            return;
        if (type != TYPE_CONNEX)
            unsupported("region", type);
        baseInformation();
        for (uint32_t i = 0, shells = in.count(); i < shells; ++i) {
            if (!pointer(type))
                continue;
            if (type != TYPE_SHELL)
                unsupported("shell", type);
            baseInformation();
            in.bit();
            for (uint32_t j = 0, faces = in.count(); j < faces; ++j) {
                if (pointer(type)) {
                    if (type != TYPE_FACE)
                        unsupported("face", type);
                    b.faces.push_back(face());
                }
                in.character();
            }
        }
    }

    PrcFace face() {
        PrcFace f;
        baseInformation();
        f.surface = surface();
        if (in.bit()) {
            const glm::dvec2 min = in.vec2();
            const glm::dvec2 max = in.vec2();
            if (f.surface) {
                f.surface->domainMin = min;
                f.surface->domainMax = max;
            }
        }
        if (in.bit())
            in.real();
        const uint32_t loops = in.unsignedInteger();
        in.integer();
        if (loops > 0)
            throw PrcError("trimmed faces are not supported");
        return f;
    }

    std::vector<double> knots(uint32_t highest) {
        std::vector<double> result;
        for (uint32_t i = 0, n = in.checkedCount(uint64_t(highest) + 1, 2); i < n; ++i) {
            result.push_back(in.real());
            if (i > 0 && result[i] < result[i - 1])
                throw PrcError("knots are not sorted");
        }
        return result;
    }

    static void checkDegree(uint32_t degree, uint32_t highestPoint, uint32_t highestKnot) {
        if (degree < 1 || degree > 30 || highestPoint < degree || uint64_t(highestKnot) != uint64_t(highestPoint) + degree + 1)
            throw PrcError("invalid NURBS");
    }

    glm::dvec4 controlPoint(bool is3d, bool rational) {
        glm::dvec4 p{ 0.0, 0.0, 0.0, 1.0 };
        p.x = in.real();
        p.y = in.real();
        if (is3d)
            p.z = in.real();
        if (rational)
            p.w = in.real();
        return p;
    }

    void parameterization(PrcCurve& c) {
        c.interval = in.vec2();
        c.coefficientA = in.real();
        c.coefficientB = in.real();
    }

    std::shared_ptr<PrcCurve> curve(int depth) {
        if (depth > 20)
            throw PrcError("curves are nested too deeply");
        uint32_t type;
        if (!pointer(type))
            return nullptr;
        auto c = std::make_shared<PrcCurve>();
        c->type = type;
        baseInformation();
        in.unsignedInteger();
        const bool is3d = in.bit();

        if (type == PRC_CURVE_NURBS) {
            c->rational = in.bit();
            c->degree = in.unsignedInteger();
            const uint32_t highestPoint = in.unsignedInteger();
            const uint32_t highestKnot = in.unsignedInteger();
            checkDegree(c->degree, highestPoint, highestKnot);
            for (uint32_t i = 0, n = in.checkedCount(uint64_t(highestPoint) + 1, 4); i < n; ++i)
                c->points.push_back(controlPoint(is3d, c->rational));
            c->knots = knots(highestKnot);
            c->interval = { c->knots[c->degree], c->knots[highestPoint + 1] };
            in.unsignedInteger();
            in.unsignedInteger();
            return c;
        }

        if (type != PRC_CURVE_POLYLINE && type != PRC_CURVE_CIRCLE && type != PRC_CURVE_LINE && type != PRC_CURVE_COMPOSITE)
            unsupported("curve", type);
        c->transform = placement(is3d);
        parameterization(*c);
        if (type == PRC_CURVE_POLYLINE) {
            for (uint32_t i = 0, n = in.count(4); i < n; ++i)
                c->points.push_back(controlPoint(is3d, false));
        } else if (type == PRC_CURVE_CIRCLE) {
            c->radius = in.real();
        } else if (type == PRC_CURVE_COMPOSITE) {
            for (uint32_t i = 0, n = in.count(); i < n; ++i) {
                if (auto part = curve(depth + 1))
                    c->parts.push_back(part);
                in.bit();
            }
            in.bit();
        }
        return c;
    }

    std::shared_ptr<PrcSurface> surface() {
        uint32_t type;
        if (!pointer(type))
            return nullptr;
        auto s = std::make_shared<PrcSurface>();
        s->type = type;
        baseInformation();
        in.unsignedInteger();

        if (type == PRC_SURFACE_NURBS) {
            s->rational = in.bit();
            s->degreeU = in.unsignedInteger();
            s->degreeV = in.unsignedInteger();
            const uint32_t highestU = in.unsignedInteger();
            const uint32_t highestV = in.unsignedInteger();
            const uint32_t highestKnotU = in.unsignedInteger();
            const uint32_t highestKnotV = in.unsignedInteger();
            checkDegree(s->degreeU, highestU, highestKnotU);
            checkDegree(s->degreeV, highestV, highestKnotV);
            s->countU = highestU + 1;
            s->countV = highestV + 1;
            for (uint32_t i = 0, n = in.checkedCount(uint64_t(s->countU) * s->countV, 6); i < n; ++i)
                s->points.push_back(controlPoint(true, s->rational));
            s->knotsU = knots(highestKnotU);
            s->knotsV = knots(highestKnotV);
            in.unsignedInteger();
            in.unsignedInteger();
            return s;
        }

        if (type != PRC_SURFACE_SPHERE && type != PRC_SURFACE_CYLINDER && type != PRC_SURFACE_CONE && type != PRC_SURFACE_TORUS &&
            type != PRC_SURFACE_PLANE && type != PRC_SURFACE_RULED && type != PRC_SURFACE_BLEND01)
            unsupported("surface", type);
        s->transform = placement(true);
        in.bit();   // Whether u and v are swapped only concerns the orientation
        s->domainMin = in.vec2();
        s->domainMax = in.vec2();
        s->coefficientA = in.vec2();
        s->coefficientB = in.vec2();
        switch (type) {
        case PRC_SURFACE_SPHERE:
        case PRC_SURFACE_CYLINDER:
            s->radius = in.real();
            break;
        case PRC_SURFACE_CONE:
            s->radius = in.real();
            s->angle = in.real();
            break;
        case PRC_SURFACE_TORUS:
            s->radius = in.real();
            s->minorRadius = in.real();
            break;
        case PRC_SURFACE_RULED:
            s->firstCurve = curve(0);
            s->secondCurve = curve(0);
            break;
        case PRC_SURFACE_BLEND01:
            s->firstCurve = curve(0);
            s->secondCurve = curve(0);
            curve(0);   // Tangent curve
            break;
        default:
            break;
        }
        return s;
    }

    // ----- Compressed geometry -----

    uint32_t lengthPrefixedInteger() { return in.bits(in.bits(5)); }

    void compressedFaces(PrcBody& b) {
        const double tolerance = in.real();
        const uint32_t referenceBits = lengthPrefixedInteger();
        if (in.bits(referenceBits) != 0 || in.bits(referenceBits) != 0)
            throw PrcError("compressed bodies with edges are not supported");
        if (!in.bit())
            throw PrcError("compressed bodies with several shells are not supported");
        const uint32_t faces = in.bit() ? 1 : in.checkedCount(lengthPrefixedInteger(), 1);
        for (uint32_t i = 0; i < faces; ++i) {
            PrcFace f;
            f.surface = compressedSurface(0.2 * tolerance);
            b.faces.push_back(std::move(f));
        }
        for (uint32_t i = 0; i < faces; ++i)
            in.bit();
        for (uint32_t i = 0; i < faces; ++i)
            baseInformation();
    }

    uint32_t compressedDegree(uint32_t degree) {
        // Only one Bezier patch: two different knots, both degree + 1 times
        if (in.bits(16) != 2)
            throw PrcError("compressed surfaces with several patches are not supported");
        unsigned width = 0;
        while ((1u << width) < degree + 2)
            ++width;
        const bool stored = in.bit();
        if (stored || in.bits(degree ? width : 2) != degree + 1 || !in.bit())
            throw PrcError("compressed surfaces with several patches are not supported");
        return degree;
    }

    // Decodes the control points, which are stored as rounded differences to
    // their neighbors (see PRCCompressedFace::serializeCompressedNurbs).
    std::shared_ptr<PrcSurface> compressedSurface(double tolerance) {
        const bool isCurve = in.bit();
        const uint32_t type = in.bits(4);
        if (isCurve || type != 13)
            unsupported("compressed surface", type);
        in.bit();
        if (in.bit())
            throw PrcError("trimmed faces are not supported");

        auto s = std::make_shared<PrcSurface>();
        s->type = PRC_SURFACE_NURBS;
        const uint32_t degreeU = in.bits(5);
        const uint32_t degreeV = in.bits(5);
        if (degreeU < 1 || degreeV < 1)
            throw PrcError("invalid NURBS");
        s->degreeU = compressedDegree(degreeU);
        s->degreeV = compressedDegree(degreeV);
        const uint32_t nu = s->countU = s->degreeU + 1;
        const uint32_t nv = s->countV = s->degreeV + 1;
        for (auto [knots, n] : { std::pair(&s->knotsU, nu), std::pair(&s->knotsV, nv) }) {
            knots->assign(2 * n, 0.0);
            std::fill(knots->begin() + n, knots->end(), 1.0);
        }
        in.bit();
        in.bit();

        const unsigned edgeBits = in.bits(20) + 1;
        const unsigned restBits = in.bits(20) + 1;
        std::vector<glm::dvec3> points(nu * nv);
        const auto P = [&](uint32_t i, uint32_t j) -> glm::dvec3& { return points[i * nv + j]; };
        const auto delta = [&](unsigned bits) { return tolerance * in.signedBits(bits); };
        const auto delta3 = [&](unsigned bits) {
            const double x = delta(bits);
            const double y = delta(bits);
            const double z = delta(bits);
            return glm::dvec3{ x, y, z };
        };

        P(0, 0) = in.vec3();
        for (uint32_t j = 1; j < nv; ++j)
            P(0, j) = P(0, j - 1) + delta3(edgeBits);
        for (uint32_t i = 1; i < nu; ++i)
            P(i, 0) = P(i - 1, 0) + delta3(edgeBits);
        for (uint32_t i = 1; i < nu; ++i) {
            for (uint32_t j = 1; j < nv; ++j) {
                const glm::dvec3 u = P(i, j - 1) - P(i - 1, j - 1);
                const glm::dvec3 v = P(i - 1, j) - P(i - 1, j - 1);
                const auto unit = [](const glm::dvec3& a) {
                    const double length = glm::length(a);
                    return length > 0.0 ? a / length : a;
                };
                const glm::dvec3 ue = unit(u);
                const glm::dvec3 ne = unit(glm::cross(u, v));
                P(i, j) = P(i - 1, j - 1) + u + v;
                switch (in.bits(2)) {
                case 0:
                    break;
                case 1:
                    P(i, j) += delta(restBits) * ne;
                    break;
                case 2: {
                    const double x = delta(restBits);
                    const double y = delta(restBits);
                    P(i, j) += x * ue + y * glm::cross(ne, ue);
                    break;
                }
                case 3:
                    P(i, j) += delta3(restBits);
                    break;
                }
            }
        }
        if (!in.bit() || !in.bit() || in.bit())
            throw PrcError("compressed surfaces with weights or knots are not supported");

        for (const glm::dvec3& p : points)
            s->points.push_back(glm::dvec4(p, 1.0));
        return s;
    }
};

// Reads the uncompressed parts of the file.
class Header {
public:
    Header(const uint8_t* data, std::size_t size, std::size_t position)
        : m_Data(data), m_Size(size), m_Position(position) { }

    uint32_t integer() {
        if (m_Position > m_Size || m_Size - m_Position < 4)
            throw PrcError("unexpected end of file");
        const uint8_t* p = m_Data + m_Position;
        m_Position += 4;
        return p[0] | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24;
    }

    PrcId id() {
        PrcId id;
        for (uint32_t& word : id)
            word = integer();
        return id;
    }

private:
    const uint8_t* m_Data;
    std::size_t m_Size;
    std::size_t m_Position;
};

}

bool PrcGraphics::hidden() const {
    // Removed, or neither shown nor inheriting whether it is shown
    return (behaviour & 0x2000) || !(behaviour & (0x0001 | 0x0002 | 0x0004));
}

bool PrcDocument::isPrc(const uint8_t* data, std::size_t size) {
    return size >= 3 && data[0] == 'P' && data[1] == 'R' && data[2] == 'C';
}

PrcDocument::PrcDocument(const uint8_t* data, std::size_t size) {
    if (!isPrc(data, size))
        throw PrcError("not a PRC file");

    Header header(data, size, 3);
    header.integer();   // Versions
    header.integer();
    header.id();        // File and application
    header.id();

    struct Location {
        PrcId id;
        std::vector<uint32_t> offsets;  // One per section, and the end
    };
    std::vector<Location> locations;
    const uint32_t structureCount = header.integer();
    if (structureCount > size / 24)
        throw PrcError("invalid number of file structures");
    for (uint32_t i = 0; i < structureCount; ++i) {
        Location location;
        location.id = header.id();
        header.integer();
        const uint32_t sections = header.integer();
        if (sections != 6)
            throw PrcError("invalid number of sections");
        for (uint32_t j = 0; j < sections; ++j)
            location.offsets.push_back(header.integer());
        locations.push_back(std::move(location));
    }
    const uint32_t modelStart = header.integer();
    const uint32_t modelEnd = header.integer();

    const auto section = [&](const std::string& name, uint32_t start, uint32_t end, const std::function<void(Reader&)>& read) {
        try {
            if (start >= size)
                throw PrcError("section is outside of the file");
            // The end is only a hint, as the compressed data knows its own end
            const std::size_t stop = end > start && end <= size ? end : size;
            PrcBitStream stream(data + start, stop - start);
            Reader reader(stream);
            read(reader);
        } catch (const PrcError& e) {
            warnings.push_back(name + ": " + e.what());
        }
    };

    structures.resize(locations.size());
    for (std::size_t i = 0; i < locations.size(); ++i) {
        structureIndex.emplace(locations[i].id, i);
        PrcStructure& s = structures[i];
        std::vector<uint32_t> offsets = locations[i].offsets;
        offsets.push_back(i + 1 < locations.size() ? locations[i + 1].offsets[0] : modelStart);
        section("globals", offsets[1], offsets[2], [&](Reader& r) { r.globals(s); });
        section("tree", offsets[2], offsets[3], [&](Reader& r) { r.tree(s); });
        section("tessellation", offsets[3], offsets[4], [&](Reader& r) { r.tessellations(s); });
        section("geometry", offsets[4], offsets[5], [&](Reader& r) { r.geometry(s); });
        section("extra geometry", offsets[5], offsets[6], [&](Reader& r) { r.extraGeometry(s); });
    }
    section("model file", modelStart, modelEnd, [&](Reader& r) { r.modelFile(*this); });
}
