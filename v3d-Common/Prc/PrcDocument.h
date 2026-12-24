#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <glm/glm.hpp>

// The contents of a PRC file (ISO 14739-1), as far as they are needed to draw
// it. Indices are 0-based; prcNone means that there is none.

constexpr uint32_t prcNone = 0xffffffff;

enum PrcType : uint32_t {
    PRC_CURVE_NURBS = 13,
    PRC_CURVE_CIRCLE = 14,
    PRC_CURVE_COMPOSITE = 15,
    PRC_CURVE_LINE = 22,
    PRC_CURVE_POLYLINE = 25,

    PRC_SURFACE_BLEND01 = 77,
    PRC_SURFACE_NURBS = 80,
    PRC_SURFACE_CONE = 81,
    PRC_SURFACE_CYLINDER = 82,
    PRC_SURFACE_PLANE = 86,
    PRC_SURFACE_RULED = 87,
    PRC_SURFACE_SPHERE = 88,
    PRC_SURFACE_TORUS = 92,

    PRC_ITEM_BREP = 232,
    PRC_ITEM_CURVE = 233,
    PRC_ITEM_POINTS = 236,
    PRC_ITEM_POLY_BREP = 237,
    PRC_ITEM_POLY_WIRE = 238,
    PRC_ITEM_SET = 239,
    PRC_ITEM_COORDINATE_SYSTEM = 240,
};

struct PrcGraphics {
    uint32_t layer{ prcNone };
    uint32_t style{ prcNone };
    uint32_t behaviour{ 1 };

    bool hidden() const;
};

struct PrcMaterial {
    bool isTexture{ false };
    uint32_t base{ prcNone };       // The material below a texture

    uint32_t diffuse{ prcNone };    // Colors
    uint32_t emissive{ prcNone };
    uint32_t specular{ prcNone };
    double shininess{ 0.0 };
    double alpha{ 1.0 };
};

struct PrcStyle {
    double lineWidth{ 1.0 };
    bool isMaterial{ false };
    uint32_t color{ prcNone };      // Color or material
    double alpha{ 1.0 };
};

struct PrcCurve {
    uint32_t type{ 0 };
    glm::dmat4 transform{ 1.0 };

    glm::dvec2 interval{ 0.0, 1.0 };
    double coefficientA{ 1.0 };
    double coefficientB{ 0.0 };

    double radius{ 0.0 };           // Circle
    bool rational{ false };         // NURBS
    uint32_t degree{ 0 };
    std::vector<glm::dvec4> points; // NURBS (multiplied by the weight w), polyline
    std::vector<double> knots;
    std::vector<std::shared_ptr<PrcCurve>> parts;   // Composite
};

struct PrcSurface {
    uint32_t type{ 0 };
    glm::dmat4 transform{ 1.0 };

    glm::dvec2 domainMin{ 0.0 };
    glm::dvec2 domainMax{ 1.0 };
    glm::dvec2 coefficientA{ 1.0 };
    glm::dvec2 coefficientB{ 0.0 };

    double radius{ 0.0 };           // Sphere, cylinder, cone (at the bottom), torus
    double minorRadius{ 0.0 };      // Torus
    double angle{ 0.0 };            // Cone

    bool rational{ false };         // NURBS
    uint32_t degreeU{ 0 };
    uint32_t degreeV{ 0 };
    uint32_t countU{ 0 };
    uint32_t countV{ 0 };
    std::vector<glm::dvec4> points; // countV points for every u, multiplied by the weight w
    std::vector<double> knotsU;
    std::vector<double> knotsV;

    std::shared_ptr<PrcCurve> firstCurve;   // Ruled: both edges; blend: center and origin
    std::shared_ptr<PrcCurve> secondCurve;
};

struct PrcFace {
    std::shared_ptr<PrcSurface> surface;
    PrcGraphics graphics;
};

struct PrcBody {
    std::vector<PrcFace> faces;
    std::shared_ptr<PrcCurve> curve;
};

struct PrcTessellation {
    // One value per corner of the triangles, and one style per triangle.
    // The normals and colors are empty if there are none.
    std::vector<glm::dvec3> points;
    std::vector<std::array<uint32_t, 3>> triangles;
    std::vector<std::array<glm::dvec3, 3>> normals;
    std::vector<std::array<glm::vec4, 3>> colors;
    std::vector<uint32_t> styles;
    double creaseAngle{ 30.0 };     // Degrees, to calculate the missing normals

    struct Line {
        std::vector<uint32_t> points;
        std::vector<glm::vec4> colors;  // One per segment, or empty
    };
    std::vector<Line> lines;
};

struct PrcItem {
    uint32_t type{ 0 };
    std::string name;
    PrcGraphics graphics;
    uint32_t coordinateSystem{ prcNone };
    uint32_t tessellation{ prcNone };
    uint32_t context{ prcNone };
    uint32_t body{ prcNone };
    std::vector<glm::dvec3> points;
    std::vector<PrcItem> children;
    glm::dmat4 transform{ 1.0 };        // Only for coordinate systems
};

struct PrcPart {
    std::string name;
    PrcGraphics graphics;
    std::vector<PrcItem> items;
};

using PrcId = std::array<uint32_t, 4>;

struct PrcReference {
    uint32_t index{ prcNone };
    bool sameStructure{ true };
    PrcId structure{ };
};

struct PrcProduct {
    std::string name;
    PrcGraphics graphics;
    uint32_t part{ prcNone };
    PrcReference prototype;
    PrcReference external;
    std::vector<uint32_t> children;
    glm::dmat4 transform{ 1.0 };
};

struct PrcStructure {
    std::vector<glm::vec3> colors;
    std::vector<PrcMaterial> materials;
    std::vector<PrcStyle> styles;
    std::vector<glm::dmat4> coordinateSystems;
    std::vector<PrcPart> parts;
    std::vector<PrcProduct> products;
    std::vector<PrcTessellation> tessellations;
    std::vector<std::vector<PrcBody>> contexts;
};

struct PrcRoot {
    std::size_t structure{ 0 };
    uint32_t product{ prcNone };
};

struct PrcDocument {
    // Throws PrcError if the file cannot be read at all. Parts of the file that
    // are corrupt or not supported are skipped, and described in warnings.
    PrcDocument(const uint8_t* data, std::size_t size);

    static bool isPrc(const uint8_t* data, std::size_t size);

    std::vector<PrcStructure> structures;
    std::map<PrcId, std::size_t> structureIndex;
    std::vector<PrcRoot> roots;
    std::vector<std::string> warnings;
};
