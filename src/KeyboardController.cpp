#include "KeyboardController.h"
#include <vector>

KeyboardController::KeyboardController() : keyDelay(50) {
}

void KeyboardController::sendKeyInput(WORD vkCode, bool isKeyDown) {
    INPUT input = {0};
    input.type = INPUT_KEYBOARD;
    input.ki.wVk = vkCode;
    input.ki.dwFlags = isKeyDown ? 0 : KEYEVENTF_KEYUP;
    input.ki.dwExtraInfo = 0;
    input.ki.time = 0;
    
    SendInput(1, &input, sizeof(INPUT));
}

void KeyboardController::pressKey(WORD vkCode) {
    sendKeyInput(vkCode, true);
}

void KeyboardController::releaseKey(WORD vkCode) {
    sendKeyInput(vkCode, false);
}

void KeyboardController::pressAndReleaseKey(WORD vkCode, int delayMs) {
    pressKey(vkCode);
    sleep(delayMs);
    releaseKey(vkCode);
    sleep(keyDelay);
}

void KeyboardController::pressUp(int durationMs) {
    pressKey(VK_UP);
    sleep(durationMs);
    releaseKey(VK_UP);
    sleep(keyDelay);
}

void KeyboardController::pressDown(int durationMs) {
    pressKey(VK_DOWN);
    sleep(durationMs);
    releaseKey(VK_DOWN);
    sleep(keyDelay);
}

void KeyboardController::pressLeft(int durationMs) {
    pressKey(VK_LEFT);
    sleep(durationMs);
    releaseKey(VK_LEFT);
    sleep(keyDelay);
}

void KeyboardController::pressRight(int durationMs) {
    pressKey(VK_RIGHT);
    sleep(durationMs);
    releaseKey(VK_RIGHT);
    sleep(keyDelay);
}

void KeyboardController::pressKeys(const std::vector<WORD>& keys, int delayMs) {
    for (WORD key : keys) {
        pressAndReleaseKey(key, delayMs);
    }
}

void KeyboardController::setKeyDelay(int delayMs) {
    keyDelay = delayMs;
}

void KeyboardController::sleep(int milliseconds) {
    std::this_thread::sleep_for(std::chrono::milliseconds(milliseconds));
}

