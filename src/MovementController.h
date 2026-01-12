#pragma once

#include <opencv2/opencv.hpp>
#include <windows.h>
#include <chrono>

struct MovementState {
    cv::Point2i currentPos;
    cv::Point2i targetPos;
    double distance;
    double angle;
    bool isMoving;
};

class MovementController {
public:
    MovementController();
    
    // PID 제어를 사용한 정밀 이동
    void moveToTargetPrecise(const cv::Point2i& currentPos, 
                            const cv::Point2i& targetPos,
                            int& keyCode, 
                            int& durationMs);
    
    // 비례 제어를 사용한 이동
    void moveToTargetProportional(const cv::Point2i& currentPos,
                                 const cv::Point2i& targetPos,
                                 int& keyCode,
                                 int& durationMs);
    
    // 거리 기반 이동 시간 계산
    int calculateMoveDuration(double distance, double maxDistance = 500.0);
    
    // 각도 계산 (라디안)
    double calculateAngle(const cv::Point2i& from, const cv::Point2i& to);
    
    // 유클리드 거리 계산
    double calculateDistance(const cv::Point2i& from, const cv::Point2i& to);
    
    // 맨하탄 거리 계산
    int calculateManhattanDistance(const cv::Point2i& from, const cv::Point2i& to);
    
    // PID 파라미터 설정
    void setPIDParams(double kp, double ki, double kd);
    
    // 이동 속도 설정 (픽셀/초)
    void setMoveSpeed(double pixelsPerSecond);
    
private:
    // PID 제어 변수
    double kp, ki, kd;
    double integralX, integralY;
    double lastErrorX, lastErrorY;
    std::chrono::steady_clock::time_point lastUpdateTime;
    
    // 이동 속도
    double moveSpeed;  // 픽셀/초
    
    // PID 제어 계산
    double calculatePID(double error, double& integral, double& lastError, 
                       double dt, double kp, double ki, double kd);
    
    // 방향키 코드 반환
    WORD getDirectionKey(double angle);
};

