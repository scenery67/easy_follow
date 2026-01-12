#include "MovementController.h"
#include <cmath>
#include <algorithm>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

MovementController::MovementController() 
    : kp(0.5), ki(0.0), kd(0.1), 
      integralX(0.0), integralY(0.0),
      lastErrorX(0.0), lastErrorY(0.0),
      moveSpeed(100.0) {  // 기본 100 픽셀/초
    lastUpdateTime = std::chrono::steady_clock::now();
}

double MovementController::calculateDistance(const cv::Point2i& from, const cv::Point2i& to) {
    double dx = static_cast<double>(to.x - from.x);
    double dy = static_cast<double>(to.y - from.y);
    return std::sqrt(dx * dx + dy * dy);
}

int MovementController::calculateManhattanDistance(const cv::Point2i& from, const cv::Point2i& to) {
    return std::abs(to.x - from.x) + std::abs(to.y - from.y);
}

double MovementController::calculateAngle(const cv::Point2i& from, const cv::Point2i& to) {
    double dx = static_cast<double>(to.x - from.x);
    double dy = static_cast<double>(to.y - from.y);
    return std::atan2(dy, dx);
}

int MovementController::calculateMoveDuration(double distance, double maxDistance) {
    if (distance <= 0 || moveSpeed <= 0) {
        return 0;
    }
    
    // 이동 시간 계산 (밀리초)
    double timeSeconds = distance / moveSpeed;
    int durationMs = static_cast<int>(timeSeconds * 1000.0);
    
    // 최소/최대 시간 제한
    durationMs = std::max(10, std::min(durationMs, 200));
    
    return durationMs;
}

double MovementController::calculatePID(double error, double& integral, double& lastError,
                                       double dt, double kp, double ki, double kd) {
    // 적분 항 업데이트
    integral += error * dt;
    
    // 적분 항 제한 (windup 방지)
    integral = std::max(-100.0, std::min(100.0, integral));
    
    // 미분 항 계산
    double derivative = (error - lastError) / (dt > 0 ? dt : 0.001);
    
    // PID 출력
    double output = kp * error + ki * integral + kd * derivative;
    
    // 출력 제한
    output = std::max(-1.0, std::min(1.0, output));
    
    lastError = error;
    
    return output;
}

WORD MovementController::getDirectionKey(double angle) {
    // 각도를 8방향으로 변환
    // 0도 = 오른쪽, 90도 = 아래, -90도 = 위, 180도/-180도 = 왼쪽
    
    // 각도를 0~2π 범위로 정규화
    while (angle < 0) angle += 2 * M_PI;
    while (angle >= 2 * M_PI) angle -= 2 * M_PI;
    
    // 8방향으로 분할
    double sector = angle / (2 * M_PI / 8);
    
    if (sector >= 7.5 || sector < 0.5) return VK_RIGHT;      // 0도
    else if (sector >= 0.5 && sector < 1.5) return VK_RIGHT; // 45도 (대각선)
    else if (sector >= 1.5 && sector < 2.5) return VK_DOWN;  // 90도
    else if (sector >= 2.5 && sector < 3.5) return VK_DOWN; // 135도 (대각선)
    else if (sector >= 3.5 && sector < 4.5) return VK_LEFT;  // 180도
    else if (sector >= 4.5 && sector < 5.5) return VK_LEFT; // 225도 (대각선)
    else if (sector >= 5.5 && sector < 6.5) return VK_UP;   // 270도
    else return VK_UP; // 315도 (대각선)
}

void MovementController::moveToTargetPrecise(const cv::Point2i& currentPos,
                                            const cv::Point2i& targetPos,
                                            int& keyCode,
                                            int& durationMs) {
    // 시간 차이 계산
    auto now = std::chrono::steady_clock::now();
    double dt = std::chrono::duration<double>(now - lastUpdateTime).count();
    lastUpdateTime = now;
    
    if (dt <= 0) dt = 0.01; // 최소 시간 간격
    
    // 오차 계산
    double errorX = static_cast<double>(targetPos.x - currentPos.x);
    double errorY = static_cast<double>(targetPos.y - currentPos.y);
    
    // 거리 계산
    double distance = std::sqrt(errorX * errorX + errorY * errorY);
    
    if (distance < 5.0) {
        // 목표 위치에 도달
        keyCode = 0;
        durationMs = 0;
        integralX = 0;
        integralY = 0;
        return;
    }
    
    // PID 제어로 출력 계산
    double outputX = calculatePID(errorX, integralX, lastErrorX, dt, kp, ki, kd);
    double outputY = calculatePID(errorY, integralY, lastErrorY, dt, kp, ki, kd);
    
    // 더 큰 출력 방향으로 이동
    if (std::abs(outputX) > std::abs(outputY)) {
        keyCode = (outputX > 0) ? VK_RIGHT : VK_LEFT;
        durationMs = calculateMoveDuration(std::abs(errorX), distance);
    } else {
        keyCode = (outputY > 0) ? VK_DOWN : VK_UP;
        durationMs = calculateMoveDuration(std::abs(errorY), distance);
    }
}

void MovementController::moveToTargetProportional(const cv::Point2i& currentPos,
                                                  const cv::Point2i& targetPos,
                                                  int& keyCode,
                                                  int& durationMs) {
    // 오차 계산
    int dx = targetPos.x - currentPos.x;
    int dy = targetPos.y - currentPos.y;
    
    // 거리 계산
    double distance = calculateDistance(currentPos, targetPos);
    
    if (distance < 5.0) {
        // 목표 위치에 도달
        keyCode = 0;
        durationMs = 0;
        return;
    }
    
    // 비례 제어: 거리에 비례하여 이동 시간 결정
    // 더 가까울수록 더 짧은 시간, 더 멀수록 더 긴 시간
    double baseDuration = 50.0; // 기본 50ms
    double proportionalFactor = std::min(distance / 100.0, 2.0); // 최대 2배
    durationMs = static_cast<int>(baseDuration * proportionalFactor);
    
    // 방향 결정 (더 큰 차이 방향으로)
    if (std::abs(dx) > std::abs(dy)) {
        keyCode = (dx > 0) ? VK_RIGHT : VK_LEFT;
    } else {
        keyCode = (dy > 0) ? VK_DOWN : VK_UP;
    }
    
    // 최소/최대 시간 제한
    durationMs = std::max(10, std::min(durationMs, 150));
}

void MovementController::setPIDParams(double kp, double ki, double kd) {
    this->kp = kp;
    this->ki = ki;
    this->kd = kd;
}

void MovementController::setMoveSpeed(double pixelsPerSecond) {
    this->moveSpeed = pixelsPerSecond;
}

