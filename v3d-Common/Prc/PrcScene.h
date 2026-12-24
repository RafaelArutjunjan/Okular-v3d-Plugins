#pragma once

#include "Pdf3dView.h"
#include "V3dFile/V3dFile.h"

#include <memory>

// Converts a PRC file to the scene of a v3d file, so that it is drawn and
// handled in the same way.
//
// view is the initial view from the PDF file. Without it (null), the camera is
// placed such that the whole scene is visible. width and height are the size of
// the annotation in points.
//
// Throws PrcError if the file cannot be read or has nothing that can be drawn.
std::unique_ptr<V3dFile> loadPrc(const uint8_t* data, std::size_t size, const Pdf3dView* view, double width, double height);
