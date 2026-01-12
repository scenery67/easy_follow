#include "PathFinder.h"
#include <map>
#include <algorithm>

PathFinder::PathFinder() {
}

int PathFinder::heuristicDistance(const Point& a, const Point& b) {
    // 맨하탄 거리
    return std::abs(a.x - b.x) + std::abs(a.y - b.y);
}

int PathFinder::calculateHeuristic(const Point& a, const Point& b) {
    return heuristicDistance(a, b);
}

bool PathFinder::isValidPoint(const Point& p, const cv::Mat& obstacleMap) {
    if (obstacleMap.empty()) {
        return true;
    }
    
    if (p.x < 0 || p.x >= obstacleMap.cols || p.y < 0 || p.y >= obstacleMap.rows) {
        return false;
    }
    
    // 장애물이 있으면 false (검은색 픽셀)
    cv::Vec3b pixel = obstacleMap.at<cv::Vec3b>(p.y, p.x);
    return pixel[0] > 50 || pixel[1] > 50 || pixel[2] > 50;
}

std::vector<Point> PathFinder::getNeighbors(const Point& p) {
    std::vector<Point> neighbors;
    neighbors.push_back(Point(p.x, p.y - 1)); // 상
    neighbors.push_back(Point(p.x, p.y + 1)); // 하
    neighbors.push_back(Point(p.x - 1, p.y)); // 좌
    neighbors.push_back(Point(p.x + 1, p.y)); // 우
    return neighbors;
}

std::vector<Point> PathFinder::reconstructPath(const std::map<Point, Point>& cameFrom, 
                                               const Point& current) {
    std::vector<Point> path;
    Point node = current;
    
    while (cameFrom.find(node) != cameFrom.end()) {
        path.push_back(node);
        node = cameFrom.at(node);
    }
    path.push_back(node);
    
    std::reverse(path.begin(), path.end());
    return path;
}

std::vector<Point> PathFinder::findPath(const Point& start, const Point& target, 
                                       const cv::Mat& obstacleMap) {
    std::vector<Point> path;
    
    if (start == target) {
        path.push_back(start);
        return path;
    }
    
    std::priority_queue<PathNode, std::vector<PathNode>, std::greater<PathNode>> openSet;
    std::map<Point, int> gScore;
    std::map<Point, Point> cameFrom;
    std::map<Point, bool> closedSet;
    
    PathNode startNode;
    startNode.pos = start;
    startNode.gCost = 0;
    startNode.hCost = heuristicDistance(start, target);
    startNode.parent = Point(-1, -1);
    
    openSet.push(startNode);
    gScore[start] = 0;
    
    while (!openSet.empty()) {
        PathNode current = openSet.top();
        openSet.pop();
        
        if (closedSet[current.pos]) {
            continue;
        }
        
        closedSet[current.pos] = true;
        
        if (current.pos == target) {
            return reconstructPath(cameFrom, target);
        }
        
        for (const Point& neighbor : getNeighbors(current.pos)) {
            if (closedSet[neighbor] || !isValidPoint(neighbor, obstacleMap)) {
                continue;
            }
            
            int tentativeGScore = gScore[current.pos] + 1;
            
            if (gScore.find(neighbor) == gScore.end() || 
                tentativeGScore < gScore[neighbor]) {
                cameFrom[neighbor] = current.pos;
                gScore[neighbor] = tentativeGScore;
                
                PathNode neighborNode;
                neighborNode.pos = neighbor;
                neighborNode.gCost = tentativeGScore;
                neighborNode.hCost = heuristicDistance(neighbor, target);
                neighborNode.parent = current.pos;
                
                openSet.push(neighborNode);
            }
        }
    }
    
    // 경로를 찾지 못한 경우 단순 경로 반환
    return findSimplePath(start, target);
}

std::vector<Point> PathFinder::findSimplePath(const Point& start, const Point& target) {
    std::vector<Point> path;
    Point current = start;
    
    while (current.x != target.x || current.y != target.y) {
        path.push_back(current);
        
        if (current.x < target.x) {
            current.x++;
        } else if (current.x > target.x) {
            current.x--;
        }
        
        if (current.y < target.y) {
            current.y++;
        } else if (current.y > target.y) {
            current.y--;
        }
    }
    
    path.push_back(target);
    return path;
}

std::vector<int> PathFinder::generateKeySequence(const std::vector<Point>& path) {
    std::vector<int> keySequence;
    
    if (path.size() < 2) {
        return keySequence;
    }
    
    for (size_t i = 1; i < path.size(); i++) {
        int dx = path[i].x - path[i-1].x;
        int dy = path[i].y - path[i-1].y;
        
        if (dy < 0) {
            keySequence.push_back(VK_UP);
        } else if (dy > 0) {
            keySequence.push_back(VK_DOWN);
        }
        
        if (dx < 0) {
            keySequence.push_back(VK_LEFT);
        } else if (dx > 0) {
            keySequence.push_back(VK_RIGHT);
        }
    }
    
    return keySequence;
}

