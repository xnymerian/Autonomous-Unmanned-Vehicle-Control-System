#include "pathfinding/GridMap.h"
#include <fstream>
#include <cmath>
#include <algorithm>

GridMap::GridMap(int width, int height, float resolution)
    : width_(width), height_(height), resolution_(resolution),
      originX_(0.0f), originY_(0.0f) {
    grid_.resize(height_);
    for (int i = 0; i < height_; ++i) {
        grid_[i].resize(width_, CellType::FREE);
    }
}

CellType GridMap::getCell(int x, int y) const {
    if (!isValid(x, y)) {
        return CellType::UNKNOWN;
    }
    return grid_[y][x];
}

void GridMap::setCell(int x, int y, CellType type) {
    if (isValid(x, y)) {
        grid_[y][x] = type;
    }
}

bool GridMap::isValid(int x, int y) const {
    return x >= 0 && x < width_ && y >= 0 && y < height_;
}

Point GridMap::worldToGrid(float worldX, float worldY) const {
    int gridX = static_cast<int>((worldX - originX_) / resolution_);
    int gridY = static_cast<int>((worldY - originY_) / resolution_);
    return Point(gridX, gridY);
}

void GridMap::gridToWorld(int gridX, int gridY, float& worldX, float& worldY) const {
    worldX = gridX * resolution_ + originX_;
    worldY = gridY * resolution_ + originY_;
}

void GridMap::clear() {
    for (int y = 0; y < height_; ++y) {
        for (int x = 0; x < width_; ++x) {
            grid_[y][x] = CellType::FREE;
        }
    }
}

void GridMap::addObstacle(int x, int y, int radius) {
    for (int dy = -radius; dy <= radius; ++dy) {
        for (int dx = -radius; dx <= radius; ++dx) {
            int nx = x + dx;
            int ny = y + dy;
            if (dx * dx + dy * dy <= radius * radius && isValid(nx, ny)) {
                setCell(nx, ny, CellType::OBSTACLE);
            }
        }
    }
}

void GridMap::addRectangleObstacle(int x1, int y1, int x2, int y2) {
    int minX = std::min(x1, x2);
    int maxX = std::max(x1, x2);
    int minY = std::min(y1, y2);
    int maxY = std::max(y1, y2);
    
    for (int y = minY; y <= maxY; ++y) {
        for (int x = minX; x <= maxX; ++x) {
            if (isValid(x, y)) {
                setCell(x, y, CellType::OBSTACLE);
            }
        }
    }
}

std::vector<Point> GridMap::getNeighbors(int x, int y, bool allowDiagonal) const {
    std::vector<Point> neighbors;
    
    // 4 yönlü komşular
    int dx[] = {0, 1, 0, -1};
    int dy[] = {-1, 0, 1, 0};
    
    for (int i = 0; i < 4; ++i) {
        int nx = x + dx[i];
        int ny = y + dy[i];
        if (isValid(nx, ny)) {
            neighbors.push_back(Point(nx, ny));
        }
    }
    
    // Çapraz komşular
    if (allowDiagonal) {
        int diagDx[] = {-1, 1, 1, -1};
        int diagDy[] = {-1, -1, 1, 1};
        
        for (int i = 0; i < 4; ++i) {
            int nx = x + diagDx[i];
            int ny = y + diagDy[i];
            if (isValid(nx, ny)) {
                neighbors.push_back(Point(nx, ny));
            }
        }
    }
    
    return neighbors;
}

bool GridMap::saveToFile(const std::string& filename) const {
    std::ofstream file(filename, std::ios::binary);
    if (!file.is_open()) {
        return false;
    }
    
    file.write(reinterpret_cast<const char*>(&width_), sizeof(width_));
    file.write(reinterpret_cast<const char*>(&height_), sizeof(height_));
    file.write(reinterpret_cast<const char*>(&resolution_), sizeof(resolution_));
    
    for (int y = 0; y < height_; ++y) {
        for (int x = 0; x < width_; ++x) {
            uint8_t cell = static_cast<uint8_t>(grid_[y][x]);
            file.write(reinterpret_cast<const char*>(&cell), sizeof(cell));
        }
    }
    
    return true;
}

bool GridMap::loadFromFile(const std::string& filename) {
    std::ifstream file(filename, std::ios::binary);
    if (!file.is_open()) {
        return false;
    }
    
    file.read(reinterpret_cast<char*>(&width_), sizeof(width_));
    file.read(reinterpret_cast<char*>(&height_), sizeof(height_));
    file.read(reinterpret_cast<char*>(&resolution_), sizeof(resolution_));
    
    grid_.resize(height_);
    for (int y = 0; y < height_; ++y) {
        grid_[y].resize(width_);
        for (int x = 0; x < width_; ++x) {
            uint8_t cell;
            file.read(reinterpret_cast<char*>(&cell), sizeof(cell));
            grid_[y][x] = static_cast<CellType>(cell);
        }
    }
    
    return true;
}

