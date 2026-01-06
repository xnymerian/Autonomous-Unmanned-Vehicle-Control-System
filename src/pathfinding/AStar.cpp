#include "pathfinding/AStar.h"
#include <algorithm>
#include <limits>

AStar::AStar(GridMap* map) : map_(map), allowDiagonal_(true) {
}

std::vector<Point> AStar::findPath(const Point& start, const Point& goal) {
    if (!map_ || !map_->isValid(start.x, start.y) || 
        !map_->isValid(goal.x, goal.y)) {
        return {};
    }
    
    if (map_->getCell(start.x, start.y) == CellType::OBSTACLE ||
        map_->getCell(goal.x, goal.y) == CellType::OBSTACLE) {
        return {};
    }
    
    std::priority_queue<Node, std::vector<Node>, std::greater<Node>> openSet;
    std::unordered_map<Point, float, Node::PointHash, Node::PointEqual> gScore;
    std::unordered_map<Point, Node*, Node::PointHash, Node::PointEqual> nodeMap;
    
    Node startNode(start, 0.0f, heuristic(start, goal), nullptr);
    openSet.push(startNode);
    gScore[start] = 0.0f;
    nodeMap[start] = &startNode;
    
    while (!openSet.empty()) {
        Node current = openSet.top();
        openSet.pop();
        
        // Hedefe ulaşıldı mı?
        if (current.point == goal) {
            return reconstructPath(&current);
        }
        
        // Komşuları kontrol et
        std::vector<Point> neighbors = map_->getNeighbors(
            current.point.x, current.point.y, allowDiagonal_);
        
        for (const Point& neighbor : neighbors) {
            // Engel kontrolü
            if (map_->getCell(neighbor.x, neighbor.y) == CellType::OBSTACLE) {
                continue;
            }
            
            float tentativeG = current.gCost + 
                              getMoveCost(current.point, neighbor);
            
            auto it = gScore.find(neighbor);
            if (it == gScore.end() || tentativeG < it->second) {
                gScore[neighbor] = tentativeG;
                float h = heuristic(neighbor, goal);
                Node neighborNode(neighbor, tentativeG, h, &current);
                openSet.push(neighborNode);
                nodeMap[neighbor] = &neighborNode;
            }
        }
    }
    
    // Yol bulunamadı
    return {};
}

std::vector<Point> AStar::findPath(float startX, float startY, 
                                   float goalX, float goalY) {
    Point start = map_->worldToGrid(startX, startY);
    Point goal = map_->worldToGrid(goalX, goalY);
    return findPath(start, goal);
}

float AStar::heuristic(const Point& a, const Point& b) const {
    // Öklid mesafesi
    float dx = static_cast<float>(a.x - b.x);
    float dy = static_cast<float>(a.y - b.y);
    return std::sqrt(dx * dx + dy * dy);
}

std::vector<Point> AStar::reconstructPath(Node* node) {
    std::vector<Point> path;
    Node* current = node;
    
    while (current != nullptr) {
        path.push_back(current->point);
        current = current->parent;
    }
    
    std::reverse(path.begin(), path.end());
    return path;
}

float AStar::getMoveCost(const Point& from, const Point& to) const {
    int dx = std::abs(to.x - from.x);
    int dy = std::abs(to.y - from.y);
    
    // Çapraz hareket daha pahalı
    if (dx == 1 && dy == 1) {
        return 1.414f; // sqrt(2)
    }
    return 1.0f;
}

