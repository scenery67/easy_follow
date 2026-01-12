#pragma once

#include <opencv2/opencv.hpp>
#include <windows.h>
#include <string>

class ScreenCapture {
public:
    ScreenCapture();
    ~ScreenCapture();
    
    // 화면 전체 캡처
    cv::Mat captureScreen();
    
    // 특정 영역 캡처
    cv::Mat captureRegion(int x, int y, int width, int height);
    
    // 특정 윈도우 캡처
    cv::Mat captureWindow(HWND hwnd);
    
    // 화면 해상도 가져오기
    void getScreenSize(int& width, int& height);
    
private:
    HDC hScreenDC;
    HDC hMemoryDC;
    HBITMAP hBitmap;
    int screenWidth;
    int screenHeight;
    
    void initialize();
    void cleanup();
};

