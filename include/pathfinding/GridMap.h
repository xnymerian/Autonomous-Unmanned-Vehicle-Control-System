#ifndef GRID_MAP_H
#define GRID_MAP_H

#include <vector>
#include <cstdint>

enum class CellType {
    FREE = 0,
    OBSTACLE = 1,
    UNKNOWN = 2
};

struct Point {
    int x, y;
    Point(int x = 0, int y = 0) : x(x), y(y) {}
    bool operator==(const Point& other) const {
        return x == other.x && y == other.y;
    }
};

class GridMap {
public:
    GridMap(int width, int height, float resolution = 0.1f);
    
    // Hücre erişimi
    CellType getCell(int x, int y) const;
    void setCell(int x, int y, CellType type);
    bool isValid(int x, int y) const;
    
    // Boyutlar
    int getWidth() const { return width_; }
    int getHeight() const { return height_; }
    float getResolution() const { return resolution_; }
    
    // Dünya koordinatlarından grid koordinatlarına
    Point worldToGrid(float worldX, float worldY) const;
    void gridToWorld(int gridX, int gridY, float& worldX, float& worldY) const;
    
    // Engelleri temizle/ekle
    void clear();
    void addObstacle(int x, int y, int radius = 1);
    void addRectangleObstacle(int x1, int y1, int x2, int y2);
    
    // Komşu hücreleri al
    std::vector<Point> getNeighbors(int x, int y, bool allowDiagonal = true) const;
    
    // Haritayı dosyaya kaydet/yükle
    bool saveToFile(const std::string& filename) const;
    bool loadFromFile(const std::string& filename);
    
private:
    int width_, height_;
    float resolution_;
    std::vector<std::vector<CellType>> grid_;
    
    float originX_, originY_; // Dünya koordinat sistemi orijini
};

#endif // GRID_MAP_H

