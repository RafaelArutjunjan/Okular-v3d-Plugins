#pragma once

#include "V3dObjects.h"
#include "V3dHeaderInfo.h"
#include "Mesh.h"

#include "xstream.h"

#include <optional>

class V3dModel;

class V3dFile {
public:
    // An empty scene, to be filled by the reader of another format.
    V3dFile() = default;
    V3dFile(const std::string& fileName);
    // totalBytes is the size of the stream's buffer; load() validates the
    // file's length/count claims against it (the natural cap: EOF).
    V3dFile(xdr::memixstream& xdrFile, std::size_t totalBytes);

    UINT versionNumber{ 0 };
    V3D_BOOL doublePrecisionFlag{ 0 };

    std::vector<TRIPLE> centers;
    std::vector<V3dMaterial> materials;

    std::vector<std::unique_ptr<V3dObject>> objects;

    V3dHeaderInfo headerInfo;

    // Distance of the center of rotation in front of the camera (negative), if
    // it is not in the middle of the depth range of the scene.
    std::optional<REAL> rotationCenterZ;

    // camp::projViewMat may cover only a part of the image; fullProjViewMat
    // always covers the whole image.
    void QueueMesh(int imageWidth, int imageHeight, triple sceneMinBound, triple sceneMaxBound, bool remesh, bool orthographic, DrawMode drawMode, const glm::dmat4& fullProjViewMat);


private:
    // totalBytes is the stream's full size (file size, or buffer size); it
    // bounds every length/count claim the file makes about itself.
    void load(xdr::ixstream& xdrFile, int64_t totalBytes);
};
