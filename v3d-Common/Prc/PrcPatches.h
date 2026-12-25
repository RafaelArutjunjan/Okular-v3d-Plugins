#pragma once

#include "V3dFile/V3dObjects.h"

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

// A bicubic patch of a scene from a PRC file. The corners are the control points
// 0, 12, 15 and 3.
struct PrcPatch {
    std::array<glm::dvec3, 16> points;
    uint32_t material, center;
    std::optional<std::array<glm::vec4, 4>> colors{ };  // Of the corners, instead of the diffuse color
};

// Surfaces consist of many patches in PRC files, which know nothing about each
// other. This finds the patches with a common edge, and restores two things that
// get lost in the file:
//
// - Coordinates are rounded, differently for every patch. This leaves tiny gaps
//   between them, where the background is visible. Common edges become equal.
// - A patch only has one color. For a surface with smooth colors, Asymptote writes
//   the mean of the colors at the corners. The colors at the corners are estimated
//   such that they have these means. Colors with sharp steps are not changed.
//
// size is the radius of the scene.
void joinPatches(std::vector<PrcPatch>& patches, const std::vector<V3dMaterial>& materials, double size);
