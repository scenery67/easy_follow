#include "ScreenCapture.h"
#include <iostream>

ScreenCapture::ScreenCapture() {
    initialize();
}

ScreenCapture::~ScreenCapture() {
    cleanup();
}

void ScreenCapture::initialize() {
    hScreenDC = GetDC(NULL);
    hMemoryDC = CreateCompatibleDC(hScreenDC);
    
    screenWidth = GetSystemMetrics(SM_CXSCREEN);
    screenHeight = GetSystemMetrics(SM_CYSCREEN);
    
    hBitmap = CreateCompatibleBitmap(hScreenDC, screenWidth, screenHeight);
    SelectObject(hMemoryDC, hBitmap);
}

void ScreenCapture::cleanup() {
    if (hBitmap) {
        DeleteObject(hBitmap);
    }
    if (hMemoryDC) {
        DeleteDC(hMemoryDC);
    }
    if (hScreenDC) {
        ReleaseDC(NULL, hScreenDC);
    }
}

cv::Mat ScreenCapture::captureScreen() {
    return captureRegion(0, 0, screenWidth, screenHeight);
}

cv::Mat ScreenCapture::captureRegion(int x, int y, int width, int height) {
    BitBlt(hMemoryDC, 0, 0, screenWidth, screenHeight, hScreenDC, 0, 0, SRCCOPY);
    
    BITMAPINFOHEADER bi;
    bi.biSize = sizeof(BITMAPINFOHEADER);
    bi.biWidth = width;
    bi.biHeight = -height; // 음수로 설정하여 상하 반전 방지
    bi.biPlanes = 1;
    bi.biBitCount = 32;
    bi.biCompression = BI_RGB;
    bi.biSizeImage = 0;
    bi.biXPelsPerMeter = 0;
    bi.biYPelsPerMeter = 0;
    bi.biClrUsed = 0;
    bi.biClrImportant = 0;
    
    cv::Mat mat(height, width, CV_8UC4);
    GetDIBits(hMemoryDC, hBitmap, 0, height, mat.data, (BITMAPINFO*)&bi, DIB_RGB_COLORS);
    
    // BGRA를 BGR로 변환
    cv::Mat bgrMat;
    cv::cvtColor(mat, bgrMat, cv::COLOR_BGRA2BGR);
    
    // 특정 영역만 추출
    if (x != 0 || y != 0 || width != screenWidth || height != screenHeight) {
        cv::Rect roi(x, y, width, height);
        if (roi.x + roi.width <= bgrMat.cols && roi.y + roi.height <= bgrMat.rows) {
            return bgrMat(roi).clone();
        }
    }
    
    return bgrMat;
}

cv::Mat ScreenCapture::captureWindow(HWND hwnd) {
    RECT rect;
    if (GetWindowRect(hwnd, &rect)) {
        int width = rect.right - rect.left;
        int height = rect.bottom - rect.top;
        return captureRegion(rect.left, rect.top, width, height);
    }
    return cv::Mat();
}

void ScreenCapture::getScreenSize(int& width, int& height) {
    width = screenWidth;
    height = screenHeight;
}

