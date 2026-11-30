#include <cstdint>
#include "hypermotor/edt.hpp"
#include "hypermotor/types.hpp"

#include <algorithm>
#include <cmath>
#include <unordered_map>
#include <utility>
#include <vector>

namespace hypermotor {

namespace {

constexpr float INF_DIST = 1.0e20f;

void edt1d(const float* f, float* d, int n, std::vector<int>& v, std::vector<double>& z) {
    int k = 0;
    v[0] = 0;
    z[0] = -1.0e30;
    z[1] = 1.0e30;

    for (int q = 1; q < n; ++q) {
        double fq = static_cast<double>(f[q]) + static_cast<double>(q) * static_cast<double>(q);
        double s = (fq - (static_cast<double>(f[v[k]]) + static_cast<double>(v[k]) * static_cast<double>(v[k]))) /
                   (2.0 * static_cast<double>(q - v[k]));
        while (k > 0 && s <= z[k]) {
            --k;
            s = (fq - (static_cast<double>(f[v[k]]) + static_cast<double>(v[k]) * static_cast<double>(v[k]))) /
                (2.0 * static_cast<double>(q - v[k]));
        }
        ++k;
        v[k] = q;
        z[k] = s;
        z[k + 1] = 1.0e30;
    }

    k = 0;
    for (int q = 0; q < n; ++q) {
        while (z[k + 1] < static_cast<double>(q)) {
            ++k;
        }
        double dq = static_cast<double>(q - v[k]);
        d[q] = static_cast<float>(dq * dq + static_cast<double>(f[v[k]]));
    }
}

struct Segment2D {
    Point2D a;
    Point2D b;
};

bool clipSegmentToUnitDisk(const Point2D& p0, const Point2D& p1, Segment2D& out) {
    double dx = p1.x - p0.x;
    double dy = p1.y - p0.y;
    double a = dx * dx + dy * dy;
    double c = p0.x * p0.x + p0.y * p0.y - 1.0;

    if (a < 1.0e-18) {
        if (c <= 0.0) {
            out = {p0, p1};
            return true;
        }
        return false;
    }

    double b = 2.0 * (p0.x * dx + p0.y * dy);
    double disc = b * b - 4.0 * a * c;
    if (disc <= 0.0) {
        return false;
    }

    double sqrtDisc = std::sqrt(disc);
    double t0 = std::max(0.0, (-b - sqrtDisc) / (2.0 * a));
    double t1 = std::min(1.0, (-b + sqrtDisc) / (2.0 * a));
    if (t1 <= t0 + 1.0e-12) {
        return false;
    }

    out.a = {p0.x + t0 * dx, p0.y + t0 * dy};
    out.b = {p0.x + t1 * dx, p0.y + t1 * dy};
    return true;
}

Point2D interpEdge(int edge,
                   double x0, double x1, double y0, double y1,
                   float v00, float v10, float v11, float v01,
                   float iso) {
    auto frac = [iso](float va, float vb) -> double {
        float denom = vb - va;
        if (std::abs(denom) < 1.0e-12f) {
            return 0.5;
        }
        return std::clamp(static_cast<double>((iso - va) / denom), 0.0, 1.0);
    };

    switch (edge) {
        case 0: return {x0 + frac(v00, v10) * (x1 - x0), y0};
        case 1: return {x1, y0 + frac(v10, v11) * (y1 - y0)};
        case 2: return {x0 + frac(v01, v11) * (x1 - x0), y1};
        case 3: return {x0, y0 + frac(v00, v01) * (y1 - y0)};
        default: return {0.5 * (x0 + x1), 0.5 * (y0 + y1)};
    }
}

void marchingSquaresSegments(const EdtField& field, float iso, std::vector<Segment2D>& outSegs) {
    outSegs.clear();
    const int dim = field.dim;
    const auto& reg = field.regressionMap;

    for (int y = 0; y < dim - 1; ++y) {
        double y0 = field.coordAt(y);
        double y1 = field.coordAt(y + 1);
        const int row0 = y * dim;
        const int row1 = (y + 1) * dim;

        for (int x = 0; x < dim - 1; ++x) {
            float v00 = reg[row0 + x];
            float v10 = reg[row0 + x + 1];
            float v11 = reg[row1 + x + 1];
            float v01 = reg[row1 + x];

            int idx = ((v00 > iso) ? 1 : 0) |
                      ((v10 > iso) ? 2 : 0) |
                      ((v11 > iso) ? 4 : 0) |
                      ((v01 > iso) ? 8 : 0);
            if (idx == 0 || idx == 15) {
                continue;
            }

            double x0 = field.coordAt(x);
            double x1 = field.coordAt(x + 1);

            auto emit = [&](int eA, int eB) {
                Point2D pA = interpEdge(eA, x0, x1, y0, y1, v00, v10, v11, v01, iso);
                Point2D pB = interpEdge(eB, x0, x1, y0, y1, v00, v10, v11, v01, iso);
                Segment2D clipped;
                if (clipSegmentToUnitDisk(pA, pB, clipped)) {
                    outSegs.push_back(clipped);
                }
            };

            switch (idx) {
                case 1:  emit(3, 0); break;
                case 2:  emit(0, 1); break;
                case 3:  emit(3, 1); break;
                case 4:  emit(1, 2); break;
                case 5: {
                    float center = 0.25f * (v00 + v10 + v11 + v01);
                    if (center > iso) {
                        emit(3, 2);
                        emit(0, 1);
                    } else {
                        emit(3, 0);
                        emit(1, 2);
                    }
                    break;
                }
                case 6:  emit(0, 2); break;
                case 7:  emit(3, 2); break;
                case 8:  emit(2, 3); break;
                case 9:  emit(0, 2); break;
                case 10: {
                    float center = 0.25f * (v00 + v10 + v11 + v01);
                    if (center > iso) {
                        emit(0, 3);
                        emit(2, 1);
                    } else {
                        emit(0, 1);
                        emit(2, 3);
                    }
                    break;
                }
                case 11: emit(2, 1); break;
                case 12: emit(1, 3); break;
                case 13: emit(1, 0); break;
                case 14: emit(0, 3); break;
                default: break;
            }
        }
    }
}

uint64_t packQuantizedPoint(const Point2D& p) {
    auto qx = static_cast<int32_t>(std::llround(p.x * 1.0e5));
    auto qy = static_cast<int32_t>(std::llround(p.y * 1.0e5));
    return (static_cast<uint64_t>(static_cast<uint32_t>(qx)) << 32) |
           static_cast<uint64_t>(static_cast<uint32_t>(qy));
}

std::vector<Polyline2D> chainSegments(const std::vector<Segment2D>& segs) {
    std::vector<Polyline2D> polylines;
    if (segs.empty()) {
        return polylines;
    }

    std::unordered_map<uint64_t, std::vector<size_t>> adj;
    adj.reserve(segs.size() * 2);

    std::vector<uint64_t> keyA(segs.size());
    std::vector<uint64_t> keyB(segs.size());
    for (size_t i = 0; i < segs.size(); ++i) {
        keyA[i] = packQuantizedPoint(segs[i].a);
        keyB[i] = packQuantizedPoint(segs[i].b);
        adj[keyA[i]].push_back(i);
        adj[keyB[i]].push_back(i);
    }

    std::vector<uint8_t> used(segs.size(), 0);

    auto findNext = [&](uint64_t curKey, Point2D& nextPt, uint64_t& nextKey) -> bool {
        auto it = adj.find(curKey);
        if (it == adj.end()) {
            return false;
        }
        for (size_t idx : it->second) {
            if (used[idx]) {
                continue;
            }
            used[idx] = 1;
            if (keyA[idx] == curKey) {
                nextPt = segs[idx].b;
                nextKey = keyB[idx];
            } else {
                nextPt = segs[idx].a;
                nextKey = keyA[idx];
            }
            return true;
        }
        return false;
    };

    for (size_t i = 0; i < segs.size(); ++i) {
        if (used[i]) {
            continue;
        }
        used[i] = 1;

        std::vector<Point2D> forward;
        forward.push_back(segs[i].b);
        uint64_t fwdKey = keyB[i];
        Point2D nextPt;
        uint64_t nextKey = 0;
        while (findNext(fwdKey, nextPt, nextKey)) {
            forward.push_back(nextPt);
            fwdKey = nextKey;
        }

        std::vector<Point2D> backward;
        backward.push_back(segs[i].a);
        uint64_t bwdKey = keyA[i];
        while (findNext(bwdKey, nextPt, nextKey)) {
            backward.push_back(nextPt);
            bwdKey = nextKey;
        }

        Polyline2D line;
        line.reserve(backward.size() + forward.size());
        for (auto it = backward.rbegin(); it != backward.rend(); ++it) {
            line.push_back(*it);
        }
        for (const auto& pt : forward) {
            line.push_back(pt);
        }
        if (line.size() >= 2) {
            polylines.push_back(std::move(line));
        }
    }

    return polylines;
}

} // namespace

void EdtField::init(int gridDim, double grainDiameterM) {
    dim = std::max(16, gridDim);
    diameterM = grainDiameterM;
    const size_t total = static_cast<size_t>(dim) * static_cast<size_t>(dim);
    coreMap.assign(total, 1);
    mask.assign(total, 0);
    regressionMap.assign(total, 0.0f);
    maxNormDist = 0.0;

    for (int y = 0; y < dim; ++y) {
        double ny = coordAt(y);
        for (int x = 0; x < dim; ++x) {
            double nx = coordAt(x);
            if (nx * nx + ny * ny > 1.0) {
                mask[static_cast<size_t>(y) * dim + x] = 1;
            }
        }
    }
}

double EdtField::coordAt(int idx) const {
    return -1.0 + 2.0 * static_cast<double>(idx) / static_cast<double>(dim - 1);
}

double EdtField::normalize(double meters) const {
    return (diameterM > 0.0) ? (meters / diameterM) : 0.0;
}

double EdtField::unNormalize(double normVal) const {
    return normVal * diameterM;
}

void EdtField::computeRegressionTables() {
    const size_t total = static_cast<size_t>(dim) * static_cast<size_t>(dim);
    bool hasPort = false;
    int validDiskPixels = 0;

    for (size_t i = 0; i < total; ++i) {
        if (coreMap[i] == 0) {
            hasPort = true;
        }
        if (mask[i] == 0) {
            ++validDiskPixels;
        }
    }

    const double diskAreaM2 = 0.25 * PI * diameterM * diameterM;
    const double pixelAreaM2 = (validDiskPixels > 0)
                                   ? (diskAreaM2 / static_cast<double>(validDiskPixels))
                                   : 0.0;

    if (!hasPort) {
        std::fill(regressionMap.begin(), regressionMap.end(), 0.0f);
        maxNormDist = 0.0;
        sampleRegM = {0.0};
        faceAreaM2 = {diskAreaM2};
        perimeterM = {0.0};
        return;
    }

    std::vector<float> pass1(total, 0.0f);
    std::vector<float> sqDist(total, 0.0f);

    std::vector<float> colIn(static_cast<size_t>(dim));
    std::vector<float> colOut(static_cast<size_t>(dim));
    std::vector<int> v(static_cast<size_t>(dim));
    std::vector<double> z(static_cast<size_t>(dim + 1));

    // Pass 1: 1D EDT along each column
    for (int x = 0; x < dim; ++x) {
        for (int y = 0; y < dim; ++y) {
            colIn[static_cast<size_t>(y)] =
                (coreMap[static_cast<size_t>(y) * dim + x] == 0) ? 0.0f : INF_DIST;
        }
        edt1d(colIn.data(), colOut.data(), dim, v, z);
        for (int y = 0; y < dim; ++y) {
            pass1[static_cast<size_t>(y) * dim + x] = colOut[static_cast<size_t>(y)];
        }
    }

    // Pass 2: 1D EDT along each row
    for (int y = 0; y < dim; ++y) {
        const size_t rowOffset = static_cast<size_t>(y) * dim;
        edt1d(&pass1[rowOffset], &sqDist[rowOffset], dim, v, z);
    }

    // Convert pixel distances to normalized diameter units (2*R = 1.0)
    const double cellNorm = 1.0 / static_cast<double>(dim - 1);
    maxNormDist = 0.0;
    for (size_t i = 0; i < total; ++i) {
        if (coreMap[i] == 0) {
            regressionMap[i] = 0.0f;
        } else {
            double distPx = std::sqrt(static_cast<double>(std::max(0.0f, sqDist[i])));
            double normD = std::max(0.0, (distPx - 0.5) * cellNorm);
            regressionMap[i] = static_cast<float>(normD);
            if (mask[i] == 0) {
                maxNormDist = std::max(maxNormDist, normD);
            }
        }
    }

    const int numSteps = std::clamp(static_cast<int>(maxNormDist * static_cast<double>(dim)) + 2,
                                    64, 512);
    sampleRegM.resize(static_cast<size_t>(numSteps));
    faceAreaM2.resize(static_cast<size_t>(numSteps));
    perimeterM.resize(static_cast<size_t>(numSteps));

    std::vector<Segment2D> segs;
    segs.reserve(static_cast<size_t>(dim * 4));

    for (int s = 0; s < numSteps; ++s) {
        double frac = static_cast<double>(s) / static_cast<double>(numSteps - 1);
        double normThresh = frac * maxNormDist;
        sampleRegM[static_cast<size_t>(s)] = unNormalize(normThresh);

        if (s == numSteps - 1) {
            faceAreaM2[static_cast<size_t>(s)] = 0.0;
            perimeterM[static_cast<size_t>(s)] = 0.0;
            continue;
        }

        float fThresh = static_cast<float>(normThresh);
        int propCount = 0;
        for (size_t i = 0; i < total; ++i) {
            if (mask[i] == 0 && regressionMap[i] > fThresh) {
                ++propCount;
            }
        }
        faceAreaM2[static_cast<size_t>(s)] = static_cast<double>(propCount) * pixelAreaM2;

        float iso = (s == 0) ? static_cast<float>(0.25 * cellNorm) : fThresh;
        marchingSquaresSegments(*this, iso, segs);
        double normPerim = 0.0;
        for (const auto& seg : segs) {
            double dx = seg.b.x - seg.a.x;
            double dy = seg.b.y - seg.a.y;
            normPerim += std::sqrt(dx * dx + dy * dy);
        }
        perimeterM[static_cast<size_t>(s)] = normPerim * (0.5 * diameterM);
    }

    // Light 3-point smoothing on interior perimeter samples to suppress grid anisotropy
    if (numSteps >= 4) {
        std::vector<double> smoothed = perimeterM;
        for (int s = 1; s < numSteps - 1; ++s) {
            smoothed[static_cast<size_t>(s)] =
                0.25 * perimeterM[static_cast<size_t>(s - 1)] +
                0.50 * perimeterM[static_cast<size_t>(s)] +
                0.25 * perimeterM[static_cast<size_t>(s + 1)];
        }
        perimeterM = std::move(smoothed);
    }
}

double EdtField::lookupFaceArea(double regM) const {
    if (sampleRegM.empty() || faceAreaM2.empty()) {
        return 0.0;
    }
    if (regM <= sampleRegM.front()) {
        return faceAreaM2.front();
    }
    if (regM >= sampleRegM.back()) {
        return 0.0;
    }

    auto it = std::upper_bound(sampleRegM.begin(), sampleRegM.end(), regM);
    size_t idx1 = static_cast<size_t>(std::distance(sampleRegM.begin(), it));
    size_t idx0 = idx1 - 1;
    double span = sampleRegM[idx1] - sampleRegM[idx0];
    double t = (span > 1.0e-15) ? ((regM - sampleRegM[idx0]) / span) : 0.0;
    return faceAreaM2[idx0] + t * (faceAreaM2[idx1] - faceAreaM2[idx0]);
}

double EdtField::lookupPerimeter(double regM) const {
    if (sampleRegM.empty() || perimeterM.empty()) {
        return 0.0;
    }
    if (regM <= sampleRegM.front()) {
        return perimeterM.front();
    }
    if (regM >= sampleRegM.back()) {
        return 0.0;
    }

    auto it = std::upper_bound(sampleRegM.begin(), sampleRegM.end(), regM);
    size_t idx1 = static_cast<size_t>(std::distance(sampleRegM.begin(), it));
    size_t idx0 = idx1 - 1;
    double span = sampleRegM[idx1] - sampleRegM[idx0];
    double t = (span > 1.0e-15) ? ((regM - sampleRegM[idx0]) / span) : 0.0;
    return perimeterM[idx0] + t * (perimeterM[idx1] - perimeterM[idx0]);
}

std::vector<std::vector<Polyline2D>> EdtField::extractContours(int numContours) const {
    std::vector<std::vector<Polyline2D>> allContours;
    if (maxNormDist <= 0.0 || numContours <= 0) {
        return allContours;
    }

    allContours.reserve(static_cast<size_t>(numContours));
    const double cellNorm = 1.0 / static_cast<double>(dim - 1);
    std::vector<Segment2D> segs;

    for (int c = 0; c < numContours; ++c) {
        double frac = static_cast<double>(c) / static_cast<double>(numContours);
        float iso = (c == 0)
                        ? static_cast<float>(0.25 * cellNorm)
                        : static_cast<float>(frac * maxNormDist);
        marchingSquaresSegments(*this, iso, segs);
        allContours.push_back(chainSegments(segs));
    }

    return allContours;
}

} // namespace hypermotor
