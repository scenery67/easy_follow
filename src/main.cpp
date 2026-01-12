#include <opencv2/opencv.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/highgui.hpp>
#include <iostream>
#include <vector>
#include <chrono>
#include <thread>
#include <windows.h>

#include "ScreenCapture.h"
#include "KeyboardController.h"
#include "ImageRecognizer.h"
#include "PathFinder.h"
#include "MovementController.h"

using namespace cv;
using namespace std;

class MacroProgram {
private:
    ScreenCapture screenCapture;
    KeyboardController keyboardController;
    ImageRecognizer imageRecognizer;
    PathFinder pathFinder;
    MovementController movementController;
    
    bool isRunning;
    bool isTracking;
    bool isMyCharacterLoaded;
    
    // 내 캐릭터 위치 (이미지 인식으로 찾음)
    Point2i myCharacterPosition;
    Mat myCharacterTemplate;
    string myCharacterImagePath;
    
    // 다른 캐릭터 위치 (빨간 네모 테두리로 찾음)
    Point2i targetCharacterPosition;
    RectangleResult targetCharacterRect;
    
    // 통계 정보
    chrono::steady_clock::time_point trackingStartTime;
    chrono::steady_clock::time_point lastTargetFoundTime;
    int totalMoveCount;
    double totalDistanceMoved;
    int consecutiveFailures;  // 연속 실패 횟수
    int maxConsecutiveFailures;  // 최대 허용 연속 실패 횟수
    
    // 설정
    int captureIntervalMs;
    int keyPressDurationMs;
    double templateMatchThreshold;
    int minFollowDistance;  // 최소 추적 거리
    int maxFollowDistance;  // 최대 추적 거리
    bool usePreciseMovement;  // 정밀 이동 사용 여부
    double movementTolerance;  // 목표 도달 허용 오차 (픽셀)
    int targetLossTimeoutMs;  // 타겟 손실 타임아웃 (밀리초)
    
public:
    MacroProgram() : isRunning(false), isTracking(false), isMyCharacterLoaded(false),
                     totalMoveCount(0), totalDistanceMoved(0.0), consecutiveFailures(0),
                     maxConsecutiveFailures(10),
                     captureIntervalMs(50), keyPressDurationMs(50),
                     templateMatchThreshold(0.8), minFollowDistance(10), maxFollowDistance(500),
                     usePreciseMovement(true), movementTolerance(5.0),
                     targetLossTimeoutMs(5000) {  // 5초 타임아웃
        // 정밀 이동 설정
        movementController.setPIDParams(0.8, 0.0, 0.2);  // PID 파라미터
        movementController.setMoveSpeed(150.0);  // 초당 150픽셀 이동 속도
        cout << "=== Easy Follow 게임 매크로 프로그램 ===" << endl;
        cout << "사용법:" << endl;
        cout << "  'M' 키: 내 캐릭터 이미지 로드" << endl;
        cout << "  'T' 키: 추적 시작/중지" << endl;
        cout << "  'P' 키: 현재 화면 캡처 및 저장" << endl;
        cout << "  F1 키: 긴급 정지 (즉시 중지)" << endl;
        cout << "  ESC 키: 프로그램 종료" << endl;
        cout << "\n설명:" << endl;
        cout << "  1. 먼저 'M' 키로 내 캐릭터 이미지를 로드하세요" << endl;
        cout << "  2. 'T' 키로 추적을 시작하면 빨간 네모 테두리를 가진 다른 캐릭터를 자동으로 찾아 따라갑니다" << endl;
    }
    
    void run() {
        isRunning = true;
        
        try {
            namedWindow("Easy Follow", WINDOW_AUTOSIZE);
            
            while (isRunning) {
                // 긴급 정지 확인 (F1 키)
                if (GetAsyncKeyState(VK_F1) & 0x8000) {
                    emergencyStop();
                    break;
                }
                
                // 화면 캡처
                Mat screen = screenCapture.captureScreen();
                
                if (screen.empty()) {
                    cerr << "화면을 캡처할 수 없습니다. 재시도 중..." << endl;
                    this_thread::sleep_for(chrono::milliseconds(100));
                    continue;  // break 대신 continue로 재시도
                }
                
                Mat displayFrame = screen.clone();
                
                // 내 캐릭터 위치 찾기
                if (isMyCharacterLoaded && !myCharacterTemplate.empty()) {
                    findMyCharacter(displayFrame, screen);
                }
                
                // 추적 중이면 다른 캐릭터 찾기 및 이동
                if (isTracking && isMyCharacterLoaded) {
                    processTracking(displayFrame, screen);
                }
                
                // UI 표시
                drawUI(displayFrame);
                
                imshow("Easy Follow", displayFrame);
                
                // 키 입력 처리
                handleKeyInput();
                
                waitKey(1);
                this_thread::sleep_for(chrono::milliseconds(captureIntervalMs));
            }
        } catch (const exception& e) {
            cerr << "오류 발생: " << e.what() << endl;
        } catch (...) {
            cerr << "알 수 없는 오류가 발생했습니다." << endl;
        }
        
        destroyAllWindows();
        printStatistics();
        cout << "매크로 프로그램 종료" << endl;
    }
    
private:
    void findMyCharacter(Mat& displayFrame, const Mat& screen) {
        // 템플릿 매칭으로 내 캐릭터 찾기
        MatchResult result = imageRecognizer.findTemplate(
            screen, myCharacterTemplate, templateMatchThreshold);
        
        if (result.found) {
            myCharacterPosition = result.position;
            
            // 내 캐릭터 위치 표시
            circle(displayFrame, myCharacterPosition, 15, Scalar(255, 0, 0), 3);
            putText(displayFrame, "My Character", 
                   Point(myCharacterPosition.x - 50, myCharacterPosition.y - 20),
                   FONT_HERSHEY_SIMPLEX, 0.6, Scalar(255, 0, 0), 2);
        } else {
            putText(displayFrame, "My Character Not Found", 
                   Point(10, 120),
                   FONT_HERSHEY_SIMPLEX, 0.7, Scalar(0, 0, 255), 2);
        }
    }
    
    void processTracking(Mat& displayFrame, const Mat& screen) {
        // 빨간 네모 테두리로 다른 캐릭터 찾기
        targetCharacterRect = imageRecognizer.findRedRectangle(screen, 100, 0.3, 3.0);
        
        if (targetCharacterRect.found) {
            // 타겟을 찾았으므로 실패 카운터 리셋
            consecutiveFailures = 0;
            lastTargetFoundTime = chrono::steady_clock::now();
            
            targetCharacterPosition = targetCharacterRect.center;
            
            // 다른 캐릭터 위치 표시
            rectangle(displayFrame, targetCharacterRect.boundingBox, 
                     Scalar(0, 0, 255), 2);
            circle(displayFrame, targetCharacterPosition, 10, Scalar(0, 0, 255), 2);
            putText(displayFrame, "Target Character", 
                   Point(targetCharacterPosition.x - 60, targetCharacterPosition.y - 20),
                   FONT_HERSHEY_SIMPLEX, 0.6, Scalar(0, 0, 255), 2);
            
            // 내 캐릭터 위치가 찾아졌으면 이동
            if (myCharacterPosition.x > 0 && myCharacterPosition.y > 0) {
                // 거리 정보 표시
                double distance = movementController.calculateDistance(
                    myCharacterPosition, targetCharacterPosition);
                
                moveToTarget(myCharacterPosition, targetCharacterPosition);
                
                // 통계 업데이트
                totalMoveCount++;
                totalDistanceMoved += distance;
                
                // 경로 표시
                line(displayFrame, myCharacterPosition, targetCharacterPosition, 
                    Scalar(0, 255, 255), 2);
                
                // 거리 정보 표시
                string distText = "Distance: " + to_string(static_cast<int>(distance)) + "px";
                putText(displayFrame, distText,
                       Point(10, 180),
                       FONT_HERSHEY_SIMPLEX, 0.5, Scalar(255, 255, 0), 2);
            } else {
                putText(displayFrame, "Waiting for My Character...", 
                       Point(10, 150),
                       FONT_HERSHEY_SIMPLEX, 0.6, Scalar(0, 165, 255), 2);
            }
        } else {
            // 타겟을 찾지 못함
            consecutiveFailures++;
            
            // 타겟 손실 시간 확인
            auto now = chrono::steady_clock::now();
            auto timeSinceLastFound = chrono::duration_cast<chrono::milliseconds>(
                now - lastTargetFoundTime).count();
            
            string errorMsg = "Target Character Not Found (" + 
                            to_string(consecutiveFailures) + " failures)";
            putText(displayFrame, errorMsg, 
                   Point(10, 90),
                   FONT_HERSHEY_SIMPLEX, 0.7, Scalar(0, 0, 255), 2);
            
            // 타임아웃 또는 연속 실패 시 경고
            if (timeSinceLastFound > targetLossTimeoutMs) {
                putText(displayFrame, "WARNING: Target lost for too long!", 
                       Point(10, 210),
                       FONT_HERSHEY_SIMPLEX, 0.6, Scalar(0, 0, 255), 2);
            }
            
            // 연속 실패가 너무 많으면 자동 중지
            if (consecutiveFailures >= maxConsecutiveFailures) {
                cout << "경고: 연속 " << maxConsecutiveFailures 
                     << "회 실패하여 추적을 중지합니다." << endl;
                isTracking = false;
            }
        }
    }
    
    void moveToTarget(const Point2i& start, const Point2i& target) {
        // 유클리드 거리 계산
        double distance = movementController.calculateDistance(start, target);
        
        // 거리가 너무 가까우면 이동하지 않음 (목표 도달)
        if (distance < movementTolerance) {
            return;
        }
        
        // 거리가 너무 멀면 이동하지 않음 (타겟을 잃어버린 것으로 간주)
        if (distance > maxFollowDistance) {
            return;
        }
        
        int keyCode = 0;
        int durationMs = 0;
        
        // 정밀 이동 또는 비례 이동 사용
        if (usePreciseMovement) {
            movementController.moveToTargetPrecise(start, target, keyCode, durationMs);
        } else {
            movementController.moveToTargetProportional(start, target, keyCode, durationMs);
        }
        
        // 키 입력 실행
        if (keyCode != 0 && durationMs > 0) {
            switch (keyCode) {
                case VK_UP:
                    keyboardController.pressUp(durationMs);
                    break;
                case VK_DOWN:
                    keyboardController.pressDown(durationMs);
                    break;
                case VK_LEFT:
                    keyboardController.pressLeft(durationMs);
                    break;
                case VK_RIGHT:
                    keyboardController.pressRight(durationMs);
                    break;
            }
        }
    }
    
    void drawUI(Mat& frame) {
        // 상태 표시
        string status = isTracking ? "추적 중..." : "대기 중";
        Scalar color = isTracking ? Scalar(0, 255, 0) : Scalar(0, 0, 255);
        
        putText(frame, "Easy Follow Macro", Point(10, 30),
                FONT_HERSHEY_SIMPLEX, 1, Scalar(0, 255, 0), 2);
        putText(frame, "Status: " + status, Point(10, 60),
                FONT_HERSHEY_SIMPLEX, 0.7, color, 2);
        
        if (isMyCharacterLoaded) {
            putText(frame, "My Character: Loaded", Point(10, 90),
                    FONT_HERSHEY_SIMPLEX, 0.6, Scalar(0, 255, 255), 2);
        } else {
            putText(frame, "My Character: Not Loaded (Press 'M')", Point(10, 90),
                    FONT_HERSHEY_SIMPLEX, 0.6, Scalar(0, 165, 255), 2);
        }
        
        if (isTracking) {
            putText(frame, "Following Red Rectangle Character", Point(10, 120),
                    FONT_HERSHEY_SIMPLEX, 0.6, Scalar(0, 255, 0), 2);
            
            // 통계 정보 표시
            auto now = chrono::steady_clock::now();
            auto duration = chrono::duration_cast<chrono::seconds>(
                now - trackingStartTime).count();
            string statsText = "Time: " + to_string(duration) + "s | Moves: " + 
                              to_string(totalMoveCount);
            putText(frame, statsText, Point(10, 240),
                    FONT_HERSHEY_SIMPLEX, 0.5, Scalar(255, 255, 255), 1);
        }
        
        // 긴급 정지 안내
        putText(frame, "F1: Emergency Stop", Point(10, frame.rows - 20),
                FONT_HERSHEY_SIMPLEX, 0.5, Scalar(0, 165, 255), 1);
    }
    
    void handleKeyInput() {
        char key = waitKey(1) & 0xFF;
        
        switch (key) {
            case 27: // ESC
                isRunning = false;
                break;
                
            case 'm':
            case 'M':
                loadMyCharacterImage();
                break;
                
            case 't':
            case 'T':
                if (isMyCharacterLoaded) {
                    isTracking = !isTracking;
                    if (isTracking) {
                        trackingStartTime = chrono::steady_clock::now();
                        lastTargetFoundTime = trackingStartTime;
                        totalMoveCount = 0;
                        totalDistanceMoved = 0.0;
                        consecutiveFailures = 0;
                        cout << "추적 시작" << endl;
                    } else {
                        cout << "추적 중지" << endl;
                        printStatistics();
                    }
                } else {
                    cout << "먼저 내 캐릭터 이미지를 로드하세요 (M 키)" << endl;
                }
                break;
                
            case 'p':
            case 'P':
                saveCurrentScreen();
                break;
        }
    }
    
    void loadMyCharacterImage() {
        cout << "내 캐릭터 이미지 경로를 입력하세요: ";
        string path;
        cin >> path;
        
        myCharacterTemplate = imageRecognizer.loadImage(path);
        
        if (!myCharacterTemplate.empty()) {
            isMyCharacterLoaded = true;
            myCharacterImagePath = path;
            cout << "내 캐릭터 이미지 로드 완료: " << path << endl;
            cout << "이제 'T' 키를 눌러 추적을 시작할 수 있습니다." << endl;
        } else {
            cout << "이미지를 로드할 수 없습니다: " << path << endl;
        }
    }
    
    void saveCurrentScreen() {
        Mat screen = screenCapture.captureScreen();
        if (!screen.empty()) {
            string filename = "screenshot_" + 
                             to_string(chrono::duration_cast<chrono::milliseconds>(
                                 chrono::system_clock::now().time_since_epoch()).count()) + 
                             ".png";
            imwrite(filename, screen);
            cout << "화면 저장 완료: " << filename << endl;
        }
    }
    
    void emergencyStop() {
        cout << "\n!!! 긴급 정지 !!!" << endl;
        isTracking = false;
        isRunning = false;
        printStatistics();
    }
    
    void printStatistics() {
        if (isTracking || totalMoveCount > 0) {
            auto now = chrono::steady_clock::now();
            auto duration = chrono::duration_cast<chrono::seconds>(
                now - trackingStartTime).count();
            
            cout << "\n=== 통계 정보 ===" << endl;
            cout << "추적 시간: " << duration << "초" << endl;
            cout << "이동 횟수: " << totalMoveCount << "회" << endl;
            cout << "총 이동 거리: " << static_cast<int>(totalDistanceMoved) << "픽셀" << endl;
            if (duration > 0) {
                cout << "평균 이동 속도: " 
                     << static_cast<int>(totalDistanceMoved / duration) << "픽셀/초" << endl;
            }
            cout << "연속 실패 횟수: " << consecutiveFailures << "회" << endl;
            cout << "=================" << endl;
        }
    }
};

int main(int argc, char** argv) {
    cout << "=== Easy Follow 게임 매크로 프로그램 ===" << endl;
    cout << "OpenCV 버전: " << CV_VERSION << endl;
    
    MacroProgram macro;
    macro.run();
    
    return 0;
}
