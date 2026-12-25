// TinyLuaPhysics2D native acceleration library (C ABI, LuaJIT FFI friendly).
#include <cmath>
#include <cstdint>
#include <cstring>
#include <algorithm>
#include <unordered_map>
#include <vector>

namespace {
struct Grid {
    double cellSize = 50.0;
    std::unordered_map<int64_t, std::vector<int>> cells;
    std::unordered_map<int, std::vector<int64_t>> elementCells;
    std::unordered_map<int, double> bounds; // 4 doubles stored flat per id
    std::unordered_map<int, double> bminx, bminy, bmaxx, bmaxy;
    std::unordered_map<int, int> seen;
    int stamp = 0;
    static int64_t key(int64_t cx, int64_t cy) {
        return (int64_t)((uint64_t)(uint32_t)cx << 32 | (uint32_t)cy);
    }
    void cellsFor(double minX, double minY, double maxX, double maxY,
                  std::vector<int64_t>& out) const {
        out.clear();
        double gx0 = std::floor(minX / cellSize), gx1 = std::floor(maxX / cellSize);
        double gy0 = std::floor(minY / cellSize), gy1 = std::floor(maxY / cellSize);
        if (!(gx1 - gx0 + 1 <= 100000.0 && gy1 - gy0 + 1 <= 100000.0 &&
              (gx1 - gx0 + 1) * (gy1 - gy0 + 1) <= 100000.0)) return;
        for (int64_t gx = (int64_t)gx0; gx <= (int64_t)gx1; ++gx)
            for (int64_t gy = (int64_t)gy0; gy <= (int64_t)gy1; ++gy)
                out.push_back(key(gx, gy));
    }
    void removeElement(int id) {
        auto it = elementCells.find(id);
        if (it == elementCells.end()) return;
        for (int64_t k : it->second) {
            auto ci = cells.find(k);
            if (ci == cells.end()) continue;
            auto& vec = ci->second;
            vec.erase(std::remove(vec.begin(), vec.end(), id), vec.end());
            if (vec.empty()) cells.erase(ci);
        }
        elementCells.erase(it);
        bounds.erase(id);
        bminx.erase(id); bminy.erase(id); bmaxx.erase(id); bmaxy.erase(id);
    }
    void insertRaw(int id, double minX, double minY, double maxX, double maxY) {
        removeElement(id);
        std::vector<int64_t> ks;
        ks.reserve(16);
        cellsFor(minX, minY, maxX, maxY, ks);
        for (int64_t k : ks) cells[k].push_back(id);
        elementCells[id] = ks;
        bminx[id] = minX; bminy[id] = minY; bmaxx[id] = maxX; bmaxy[id] = maxY;
    }
};
} // namespace

extern "C" {
__declspec(dllexport) const char* tlp_native_version() { return "0.13.0"; }
__declspec(dllexport) void* tlp_grid_create(double cellSize) {
    if (!(cellSize > 0.0) || !std::isfinite(cellSize)) return nullptr;
    Grid* g = new Grid();
    g->cellSize = cellSize;
    return g;
}
__declspec(dllexport) void tlp_grid_destroy(void* handle) { delete static_cast<Grid*>(handle); }
__declspec(dllexport) void tlp_grid_clear(void* handle) {
    Grid* g = static_cast<Grid*>(handle);
    if (!g) return;
    g->cells.clear(); g->elementCells.clear(); g->bminx.clear(); g->bminy.clear();
    g->bmaxx.clear(); g->bmaxy.clear(); g->seen.clear(); g->stamp = 0;
}
__declspec(dllexport) void tlp_grid_set_cell_size(void* handle, double cellSize) {
    Grid* g = static_cast<Grid*>(handle);
    if (!g || !(cellSize > 0.0) || !std::isfinite(cellSize)) return;
    if (cellSize == g->cellSize) return;
    std::vector<int> ids;
    ids.reserve(g->elementCells.size());
    for (auto& kv : g->elementCells) ids.push_back(kv.first);
    std::vector<double> mnx, mny, mxx, mxy;
    mnx.reserve(ids.size()); mny.reserve(ids.size()); mxx.reserve(ids.size()); mxy.reserve(ids.size());
    for (int id : ids) { mnx.push_back(g->bminx[id]); mny.push_back(g->bminy[id]); mxx.push_back(g->bmaxx[id]); mxy.push_back(g->bmaxy[id]); }
    g->cells.clear(); g->elementCells.clear();
    g->cellSize = cellSize;
    for (size_t i = 0; i < ids.size(); ++i) g->insertRaw(ids[i], mnx[i], mny[i], mxx[i], mxy[i]);
}
__declspec(dllexport) int tlp_grid_insert(void* handle, int id, double minX, double minY, double maxX, double maxY) {
    Grid* g = static_cast<Grid*>(handle);
    if (!g || !std::isfinite(minX) || !std::isfinite(minY) || !std::isfinite(maxX) || !std::isfinite(maxY)) return 0;
    if (minX > maxX || minY > maxY) return 0;
    g->insertRaw(id, minX, minY, maxX, maxY);
    return 1;
}
__declspec(dllexport) int tlp_grid_remove(void* handle, int id) {
    Grid* g = static_cast<Grid*>(handle);
    if (!g) return 0;
    if (g->elementCells.find(id) == g->elementCells.end()) return 0;
    g->removeElement(id);
    return 1;
}
__declspec(dllexport) int tlp_grid_query(void* handle, double minX, double minY, double maxX, double maxY, int* out, int capacity) {
    Grid* g = static_cast<Grid*>(handle);
    if (!g || !std::isfinite(minX) || !std::isfinite(minY) || !std::isfinite(maxX) || !std::isfinite(maxY)) return 0;
    if (minX > maxX || minY > maxY) return 0;
    std::vector<int64_t> ks;
    ks.reserve(16);
    g->cellsFor(minX, minY, maxX, maxY, ks);
    ++g->stamp;
    int current = g->stamp;
    if (current == 0) { g->seen.clear(); g->stamp = 1; current = 1; }
    std::vector<int> found;
    for (int64_t k : ks) {
        auto ci = g->cells.find(k);
        if (ci == g->cells.end()) continue;
        for (int id : ci->second) {
            auto it = g->seen.find(id);
            if (it != g->seen.end() && it->second == current) continue;
            g->seen[id] = current;
            found.push_back(id);
        }
    }
    std::sort(found.begin(), found.end());
    int total = (int)found.size();
    if (out && capacity > 0) {
        int n = std::min(total, capacity);
        for (int i = 0; i < n; ++i) out[i] = found[i];
    }
    return total;
}
__declspec(dllexport) int tlp_grid_element_count(void* handle) {
    Grid* g = static_cast<Grid*>(handle);
    return g ? (int)g->elementCells.size() : 0;
}
__declspec(dllexport) int tlp_grid_cell_count(void* handle) {
    Grid* g = static_cast<Grid*>(handle);
    return g ? (int)g->cells.size() : 0;
}

// Collision kernels. Normals point from shape A to shape B.
__declspec(dllexport) int tlp_collide_circle_circle(double x1, double y1, double r1, double x2, double y2, double r2, double* out) {
    if (!(r1 > 0.0) || !(r2 > 0.0)) return 0;
    double dx = x2 - x1, dy = y2 - y1;
    double rs = r1 + r2;
    double d2 = dx * dx + dy * dy;
    if (d2 >= rs * rs) return 0;
    double d = std::sqrt(d2);
    double nx = 0.0, ny = 1.0;
    if (d > 1e-12) { nx = dx / d; ny = dy / d; }
    if (out) { out[0] = rs - d; out[1] = nx; out[2] = ny; out[3] = x1 + nx * r1; out[4] = y1 + ny * r1; }
    return 1;
}
__declspec(dllexport) int tlp_collide_circle_aabb(double cx, double cy, double r, double minX, double minY, double maxX, double maxY, double* out) {
    if (!(r > 0.0)) return 0;
    double qx = cx < minX ? minX : (cx > maxX ? maxX : cx);
    double qy = cy < minY ? minY : (cy > maxY ? maxY : cy);
    double dx = qx - cx, dy = qy - cy;
    double d2 = dx * dx + dy * dy;
    if (d2 >= r * r) return 0;
    double nx, ny, depth;
    if (d2 > 1e-24) {
        double d = std::sqrt(d2);
        nx = dx / d; ny = dy / d; depth = r - d;
    } else {
        // center inside AABB: push out through nearest face
        double l = cx - minX, rr = maxX - cx, b = cy - minY, t = maxY - cy;
        double m = l; nx = -1; ny = 0;
        if (rr < m) { m = rr; nx = 1; ny = 0; }
        if (b < m) { m = b; nx = 0; ny = -1; }
        if (t < m) { m = t; nx = 0; ny = 1; }
        depth = r + m;
    }
    if (out) { out[0] = depth; out[1] = nx; out[2] = ny; out[3] = qx; out[4] = qy; }
    return 1;
}
static double axisInterval(const double* ax, const double* ay, int n, double ux, double uy, double& mn, double& mx) {
    mn = mx = ax[0] * ux + ay[0] * uy;
    for (int i = 1; i < n; ++i) {
        double p = ax[i] * ux + ay[i] * uy;
        if (p < mn) mn = p;
        if (p > mx) mx = p;
    }
    return 0.0;
}
__declspec(dllexport) int tlp_sat_convex(const double* ax, const double* ay, int na, const double* bx, const double* by, int nb, double* out) {
    if (!ax || !ay || !bx || !by || na < 3 || nb < 3) return 0;
    double bestDepth = 1e300, bestX = 0, bestY = 0;
    auto testAxes = [&](const double* vx, const double* vy, int n) -> bool {
        for (int i = 0; i < n; ++i) {
            int j = (i + 1) % n;
            double ex = vx[j] - vx[i], ey = vy[j] - vy[i];
            double len = std::sqrt(ex * ex + ey * ey);
            if (len <= 1e-12) continue;
            double ux = ey / len, uy = -ex / len; // outward for CCW
            double amin, amax, bmin, bmax;
            axisInterval(ax, ay, na, ux, uy, amin, amax);
            axisInterval(bx, by, nb, ux, uy, bmin, bmax);
            if (amax <= bmin || bmax <= amin) return false;
            double d = std::min(amax - bmin, bmax - amin);
            if (d < bestDepth) { bestDepth = d; bestX = ux; bestY = uy; }
        }
        return true;
    };
    if (!testAxes(ax, ay, na)) return 0;
    if (!testAxes(bx, by, nb)) return 0;
    // Ensure normal points from A to B (centroid direction).
    double cax = 0, cay = 0, cbx = 0, cby = 0;
    for (int i = 0; i < na; ++i) { cax += ax[i]; cay += ay[i]; }
    for (int i = 0; i < nb; ++i) { cbx += bx[i]; cby += by[i]; }
    cax /= na; cay /= na; cbx /= nb; cby /= nb;
    if ((cbx - cax) * bestX + (cby - cay) * bestY < 0) { bestX = -bestX; bestY = -bestY; }
    if (out) { out[0] = bestDepth; out[1] = bestX; out[2] = bestY; }
    return 1;
}
__declspec(dllexport) int tlp_aabb_pairs(const double* minX, const double* minY, const double* maxX, const double* maxY, int count, int* outA, int* outB, int capacity) {
    if (!minX || count <= 0) return 0;
    struct Item { double minX, minY, maxX, maxY; int idx; };
    std::vector<Item> items; items.reserve(count);
    for (int i = 0; i < count; ++i) items.push_back({minX[i], minY[i], maxX[i], maxY[i], i});
    std::sort(items.begin(), items.end(), [](const Item& a, const Item& b) { return a.minX < b.minX; });
    int total = 0;
    for (int i = 0; i < count; ++i) {
        const Item& a = items[i];
        for (int j = i + 1; j < count; ++j) {
            const Item& b = items[j];
            if (b.minX > a.maxX) break;
            if (b.minY > a.maxY || b.maxY < a.minY) continue;
            if (outA && outB && total < capacity) { outA[total] = a.idx; outB[total] = b.idx; }
            ++total;
        }
    }
    return total;
}
} // extern "C"
