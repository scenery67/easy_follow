#pragma once

#include <opencv2/opencv.hpp>
#include <vector>
#include <string>

struct MatchResult {
    cv::Point2i position;
    double confidence;
    bool found;
};

struct RectangleResult {
    cv::Rect boundingBox;      // 바운딩 박스
    cv::Point2i center;         // 중심점
    bool found;
    double area;                // 영역 크기
};

class ImageRecognizer {
public:
    ImageRecognizer();
    
    // 템플릿 매칭으로 이미지 찾기
    MatchResult findTemplate(const cv::Mat& screen, const cv::Mat& templateImg, 
                            double threshold = 0.8);
    
    // 여러 위치에서 템플릿 찾기
    std::vector<MatchResult> findAllTemplates(const cv::Mat& screen, 
                                             const cv::Mat& templateImg, 
                                             double threshold = 0.8);
    
    // 특정 픽셀 색상 확인
    bool checkPixelColor(const cv::Mat& image, int x, int y, 
                        const cv::Vec3b& targetColor, int tolerance = 10);
    
    // 특정 영역의 평균 색상 확인
    cv::Vec3b getAverageColor(const cv::Mat& image, cv::Rect region);
    
    // 특정 색상 영역 찾기
    std::vector<cv::Point2i> findColorRegions(const cv::Mat& image, 
                                              const cv::Vec3b& targetColor, 
                                              int tolerance = 10);
    
    // 이미지 로드
    cv::Mat loadImage(const std::string& path);
    
    // 빨간 네모 테두리 찾기 (색상 기반 검출)
    RectangleResult findRedRectangle(const cv::Mat& image, 
                                     int minArea = 100,
                                     double minAspectRatio = 0.5,
                                     double maxAspectRatio = 2.0);
    
    // 여러 빨간 네모 찾기
    std::vector<RectangleResult> findAllRedRectangles(const cv::Mat& image,
                                                       int minArea = 100,
                                                       double minAspectRatio = 0.5,
                                                       double maxAspectRatio = 2.0);
    
    // HSV 색상 범위로 사각형 찾기 (빨간색 외 다른 색상도 가능)
    RectangleResult findColoredRectangle(const cv::Mat& image,
                                        const cv::Scalar& lowerBound,
                                        const cv::Scalar& upperBound,
                                        int minArea = 100,
                                        double minAspectRatio = 0.5,
                                        double maxAspectRatio = 2.0);
    
private:
    double calculateColorDistance(const cv::Vec3b& color1, const cv::Vec3b& color2);
    bool isRectangleLike(const std::vector<cv::Point>& contour, double minAspectRatio, double maxAspectRatio);
};

