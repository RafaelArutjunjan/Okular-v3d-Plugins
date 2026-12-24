#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

// The initial view of a 3D annotation in a PDF file. PRC files have neither a
// camera nor lights, those are only in the PDF.
struct Pdf3dView {
    // Camera to world: the images of the x, y and z axes, and the position. The
    // camera looks along its positive z axis, with y pointing up.
    std::array<double, 12> cameraToWorld{ };
    double distance{ 0.0 };             // From the camera to the center of rotation

    enum class Fit { Width, Height, Min, Max, Absolute };

    bool orthographic{ false };
    double angleOfView{ 30.0 };         // Degrees; perspective
    double scale{ 1.0 };                // Orthographic
    Fit fit{ Fit::Width };              // The side of the annotation that the angle or scale refers to

    std::array<double, 3> background{ 1.0, 1.0, 1.0 };
    bool lights{ true };
};

struct Pdf3dAnnotation {
    std::string name;                   // The unique name of the annotation (NM)
    Pdf3dView view;
};

// Finds the views of all RichMedia annotations with an explicit camera. Poppler
// has no API for them. This is a minimal reader for the objects of a PDF file. It
// ignores everything that it does not understand, such as encrypted objects.
std::vector<Pdf3dAnnotation> findPdf3dViews(const uint8_t* data, std::size_t size);
