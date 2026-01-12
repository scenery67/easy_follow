#pragma once

#include <opencv2/opencv.hpp>
#include <windows.h>
#include <vector>
#include <queue>
#include <map>
#include <cmath>

struct Point {
    int x, y;
    Point(int x = 0, int y = 0) : x(x), y(y) {}
    bool operator==(const Point& other) const {
        return x == other.x && y == other.y;
    }
};

struct PathNode {
    Point pos;
    int gCost;  // 시작점부터의 비용
    int hCost;  // 목표점까지의 휴리스틱 비용
    int fCost() const { return gCost + hCost; }
    Point parent;
    
    bool operator>(const PathNode& other) const {
        return fCost() > other.fCost();
    }
};

class PathFinder {
public:
    PathFinder();
    
    // A* 알고리즘으로 경로 찾기
    std::vector<Point> findPath(const Point& start, const Point& target, 
                               const cv::Mat& obstacleMap = cv::Mat());
    
    // 단순 이동 경로 (직선 이동)
    std::vector<Point> findSimplePath(const Point& start, const Point& target);
    
    // 방향키 시퀀스 생성
    std::vector<int> generateKeySequence(const std::vector<Point>& path);
    
    // 휴리스틱 거리 계산
    int calculateHeuristic(const Point& a, const Point& b);
    
private:
    int heuristicDistance(const Point& a, const Point& b);
    bool isValidPoint(const Point& p, const cv::Mat& obstacleMap);
    std::vector<Point> getNeighbors(const Point& p);
    std::vector<Point> reconstructPath(const std::map<Point, Point>& cameFrom, 
                                      const Point& current);
};

