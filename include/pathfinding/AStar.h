#ifndef ASTAR_H
#define ASTAR_H

#include "GridMap.h"
#include <vector>
#include <queue>
#include <unordered_map>
#include <cmath>

struct Node {
    Point point;
    float gCost;  // Başlangıçtan bu noktaya maliyet
    float hCost;  // Bu noktadan hedefe tahmini maliyet
    float fCost() const { return gCost + hCost; }
    
    Node* parent;
    
    Node(Point p, float g, float h, Node* pParent = nullptr)
        : point(p), gCost(g), hCost(h), parent(pParent) {}
    
    bool operator>(const Node& other) const {
        return fCost() > other.fCost();
    }
};

class AStar {
public:
    AStar(GridMap* map);
    
    // Yol bulma
    std::vector<Point> findPath(const Point& start, const Point& goal);
    std::vector<Point> findPath(float startX, float startY, 
                                float goalX, float goalY);
    
    // Heuristic fonksiyonu
    float heuristic(const Point& a, const Point& b) const;
    
    // Parametreler
    void setAllowDiagonal(bool allow) { allowDiagonal_ = allow; }
    bool getAllowDiagonal() const { return allowDiagonal_; }
    
private:
    GridMap* map_;
    bool allowDiagonal_;
    
    // Yardımcı fonksiyonlar
    std::vector<Point> reconstructPath(Node* node);
    float getMoveCost(const Point& from, const Point& to) const;
    
    // Hash fonksiyonu Point için
    struct PointHash {
        size_t operator()(const Point& p) const {
            return std::hash<int>()(p.x) ^ (std::hash<int>()(p.y) << 1);
        }
    };
    
    struct PointEqual {
        bool operator()(const Point& a, const Point& b) const {
            return a.x == b.x && a.y == b.y;
        }
    };
};

#endif // ASTAR_H

