#pragma once

#include <QVector3D>
#include <QString>
#include <vector>

struct ObjMeshCpu {
    std::vector<float> interleaved; // pos(3) + color(3) per vertex
    std::vector<unsigned int> triIndices;
    std::vector<unsigned int> edgeIndices; // line list (pairs)
    QVector3D minCorner{0, 0, 0};
    QVector3D maxCorner{0, 0, 0};
    bool valid = false;
};
