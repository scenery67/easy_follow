#pragma once

#include <windows.h>
#include <chrono>
#include <thread>

class KeyboardController {
public:
    KeyboardController();
    
    // 키 입력 시뮬레이션
    void pressKey(WORD vkCode);
    void releaseKey(WORD vkCode);
    void pressAndReleaseKey(WORD vkCode, int delayMs = 50);
    
    // 방향키 입력
    void pressUp(int durationMs = 100);
    void pressDown(int durationMs = 100);
    void pressLeft(int durationMs = 100);
    void pressRight(int durationMs = 100);
    
    // 여러 키 조합
    void pressKeys(const std::vector<WORD>& keys, int delayMs = 50);
    
    // 지연 시간 설정
    void setKeyDelay(int delayMs);
    
private:
    int keyDelay;
    
    void sendKeyInput(WORD vkCode, bool isKeyDown);
    void sleep(int milliseconds);
};

