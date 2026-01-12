#include "ImageRecognizer.h"
#include <algorithm>
#include <cmath>
#include <opencv2/imgproc.hpp>

ImageRecognizer::ImageRecognizer() {
}

MatchResult ImageRecognizer::findTemplate(const cv::Mat& screen, const cv::Mat& templateImg, 
                                         double threshold) {
    MatchResult result;
    result.found = false;
    result.confidence = 0.0;
    
    if (screen.empty() || templateImg.empty()) {
        return result;
    }
    
    if (templateImg.cols > screen.cols || templateImg.rows > screen.rows) {
        return result;
    }
    
    cv::Mat resultMat;
    cv::matchTemplate(screen, templateImg, resultMat, cv::TM_CCOEFF_NORMED);
    
    double minVal, maxVal;
    cv::Point2i minLoc, maxLoc;
    cv::minMaxLoc(resultMat, &minVal, &maxVal, &minLoc, &maxLoc);
    
    if (maxVal >= threshold) {
        result.found = true;
        result.confidence = maxVal;
        result.position = cv::Point2i(maxLoc.x + templateImg.cols / 2, 
                                     maxLoc.y + templateImg.rows / 2);
    }
    
    return result;
}

std::vector<MatchResult> ImageRecognizer::findAllTemplates(const cv::Mat& screen, 
                                                           const cv::Mat& templateImg, 
                                                           double threshold) {
    std::vector<MatchResult> results;
    
    if (screen.empty() || templateImg.empty()) {
        return results;
    }
    
    cv::Mat resultMat;
    cv::matchTemplate(screen, templateImg, resultMat, cv::TM_CCOEFF_NORMED);
    
    cv::Mat mask = resultMat >= threshold;
    std::vector<cv::Point2i> locations;
    cv::findNonZero(mask, locations);
    
    for (const auto& loc : locations) {
        MatchResult result;
        result.found = true;
        result.confidence = resultMat.at<float>(loc.y, loc.x);
        result.position = cv::Point2i(loc.x + templateImg.cols / 2, 
                                     loc.y + templateImg.rows / 2);
        results.push_back(result);
    }
    
    return results;
}

bool ImageRecognizer::checkPixelColor(const cv::Mat& image, int x, int y, 
                                     const cv::Vec3b& targetColor, int tolerance) {
    if (x < 0 || x >= image.cols || y < 0 || y >= image.rows) {
        return false;
    }
    
    cv::Vec3b pixelColor = image.at<cv::Vec3b>(y, x);
    double distance = calculateColorDistance(pixelColor, targetColor);
    
    return distance <= tolerance;
}

cv::Vec3b ImageRecognizer::getAverageColor(const cv::Mat& image, cv::Rect region) {
    if (region.x < 0 || region.y < 0 || 
        region.x + region.width > image.cols || 
        region.y + region.height > image.rows) {
        return cv::Vec3b(0, 0, 0);
    }
    
    cv::Mat roi = image(region);
    cv::Scalar meanColor = cv::mean(roi);
    
    return cv::Vec3b(
        static_cast<uchar>(meanColor[0]),
        static_cast<uchar>(meanColor[1]),
        static_cast<uchar>(meanColor[2])
    );
}

std::vector<cv::Point2i> ImageRecognizer::findColorRegions(const cv::Mat& image, 
                                                           const cv::Vec3b& targetColor, 
                                                           int tolerance) {
    std::vector<cv::Point2i> points;
    
    for (int y = 0; y < image.rows; y++) {
        for (int x = 0; x < image.cols; x++) {
            cv::Vec3b pixelColor = image.at<cv::Vec3b>(y, x);
            double distance = calculateColorDistance(pixelColor, targetColor);
            
            if (distance <= tolerance) {
                points.push_back(cv::Point2i(x, y));
            }
        }
    }
    
    return points;
}

cv::Mat ImageRecognizer::loadImage(const std::string& path) {
    return cv::imread(path, cv::IMREAD_COLOR);
}

double ImageRecognizer::calculateColorDistance(const cv::Vec3b& color1, const cv::Vec3b& color2) {
    int bDiff = static_cast<int>(color1[0]) - static_cast<int>(color2[0]);
    int gDiff = static_cast<int>(color1[1]) - static_cast<int>(color2[1]);
    int rDiff = static_cast<int>(color1[2]) - static_cast<int>(color2[2]);
    
    return std::sqrt(bDiff * bDiff + gDiff * gDiff + rDiff * rDiff);
}

bool ImageRecognizer::isRectangleLike(const std::vector<cv::Point>& contour, 
                                      double minAspectRatio, double maxAspectRatio) {
    if (contour.size() < 4) {
        return false;
    }
    
    cv::Rect boundingRect = cv::boundingRect(contour);
    double aspectRatio = static_cast<double>(boundingRect.width) / boundingRect.height;
    
    if (aspectRatio < minAspectRatio || aspectRatio > maxAspectRatio) {
        return false;
    }
    
    // 사각형과의 유사도 확인 (approxPolyDP 사용)
    std::vector<cv::Point> approx;
    double epsilon = 0.02 * cv::arcLength(contour, true);
    cv::approxPolyDP(contour, approx, epsilon, true);
    
    // 4개의 꼭짓점을 가진 경우 사각형으로 간주
    return approx.size() >= 4 && approx.size() <= 8;
}

RectangleResult ImageRecognizer::findRedRectangle(const cv::Mat& image, 
                                                  int minArea,
                                                  double minAspectRatio,
                                                  double maxAspectRatio) {
    RectangleResult result;
    result.found = false;
    result.area = 0;
    
    if (image.empty()) {
        return result;
    }
    
    // BGR을 HSV로 변환 (빨간색 검출에 더 효과적)
    cv::Mat hsv;
    cv::cvtColor(image, hsv, cv::COLOR_BGR2HSV);
    
    // 빨간색 범위 (HSV에서 빨간색은 0도와 180도 근처에 있음)
    cv::Scalar lowerRed1(0, 50, 50);
    cv::Scalar upperRed1(10, 255, 255);
    cv::Scalar lowerRed2(170, 50, 50);
    cv::Scalar upperRed2(180, 255, 255);
    
    cv::Mat mask1, mask2, mask;
    cv::inRange(hsv, lowerRed1, upperRed1, mask1);
    cv::inRange(hsv, lowerRed2, upperRed2, mask2);
    cv::bitwise_or(mask1, mask2, mask);
    
    // 노이즈 제거
    cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);
    
    // Contour 찾기
    std::vector<std::vector<cv::Point>> contours;
    std::vector<cv::Vec4i> hierarchy;
    cv::findContours(mask, contours, hierarchy, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    
    // 가장 큰 사각형 형태의 contour 찾기
    double maxArea = 0;
    cv::Rect bestRect;
    
    for (const auto& contour : contours) {
        double area = cv::contourArea(contour);
        
        if (area >= minArea && isRectangleLike(contour, minAspectRatio, maxAspectRatio)) {
            if (area > maxArea) {
                maxArea = area;
                bestRect = cv::boundingRect(contour);
            }
        }
    }
    
    if (maxArea > 0) {
        result.found = true;
        result.boundingBox = bestRect;
        result.center = cv::Point2i(bestRect.x + bestRect.width / 2, 
                                   bestRect.y + bestRect.height / 2);
        result.area = maxArea;
    }
    
    return result;
}

std::vector<RectangleResult> ImageRecognizer::findAllRedRectangles(const cv::Mat& image,
                                                                    int minArea,
                                                                    double minAspectRatio,
                                                                    double maxAspectRatio) {
    std::vector<RectangleResult> results;
    
    if (image.empty()) {
        return results;
    }
    
    // BGR을 HSV로 변환
    cv::Mat hsv;
    cv::cvtColor(image, hsv, cv::COLOR_BGR2HSV);
    
    // 빨간색 범위
    cv::Scalar lowerRed1(0, 50, 50);
    cv::Scalar upperRed1(10, 255, 255);
    cv::Scalar lowerRed2(170, 50, 50);
    cv::Scalar upperRed2(180, 255, 255);
    
    cv::Mat mask1, mask2, mask;
    cv::inRange(hsv, lowerRed1, upperRed1, mask1);
    cv::inRange(hsv, lowerRed2, upperRed2, mask2);
    cv::bitwise_or(mask1, mask2, mask);
    
    // 노이즈 제거
    cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);
    
    // Contour 찾기
    std::vector<std::vector<cv::Point>> contours;
    std::vector<cv::Vec4i> hierarchy;
    cv::findContours(mask, contours, hierarchy, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    
    for (const auto& contour : contours) {
        double area = cv::contourArea(contour);
        
        if (area >= minArea && isRectangleLike(contour, minAspectRatio, maxAspectRatio)) {
            RectangleResult result;
            result.found = true;
            result.boundingBox = cv::boundingRect(contour);
            result.center = cv::Point2i(result.boundingBox.x + result.boundingBox.width / 2,
                                       result.boundingBox.y + result.boundingBox.height / 2);
            result.area = area;
            results.push_back(result);
        }
    }
    
    // 면적 순으로 정렬 (큰 것부터)
    std::sort(results.begin(), results.end(), 
              [](const RectangleResult& a, const RectangleResult& b) {
                  return a.area > b.area;
              });
    
    return results;
}

RectangleResult ImageRecognizer::findColoredRectangle(const cv::Mat& image,
                                                      const cv::Scalar& lowerBound,
                                                      const cv::Scalar& upperBound,
                                                      int minArea,
                                                      double minAspectRatio,
                                                      double maxAspectRatio) {
    RectangleResult result;
    result.found = false;
    result.area = 0;
    
    if (image.empty()) {
        return result;
    }
    
    // BGR을 HSV로 변환
    cv::Mat hsv;
    cv::cvtColor(image, hsv, cv::COLOR_BGR2HSV);
    
    // 색상 범위로 마스크 생성
    cv::Mat mask;
    cv::inRange(hsv, lowerBound, upperBound, mask);
    
    // 노이즈 제거
    cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);
    
    // Contour 찾기
    std::vector<std::vector<cv::Point>> contours;
    std::vector<cv::Vec4i> hierarchy;
    cv::findContours(mask, contours, hierarchy, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    
    // 가장 큰 사각형 형태의 contour 찾기
    double maxArea = 0;
    cv::Rect bestRect;
    
    for (const auto& contour : contours) {
        double area = cv::contourArea(contour);
        
        if (area >= minArea && isRectangleLike(contour, minAspectRatio, maxAspectRatio)) {
            if (area > maxArea) {
                maxArea = area;
                bestRect = cv::boundingRect(contour);
            }
        }
    }
    
    if (maxArea > 0) {
        result.found = true;
        result.boundingBox = bestRect;
        result.center = cv::Point2i(bestRect.x + bestRect.width / 2,
                                   bestRect.y + bestRect.height / 2);
        result.area = maxArea;
    }
    
    return result;
}

