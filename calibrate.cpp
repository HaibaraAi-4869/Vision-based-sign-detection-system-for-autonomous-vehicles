#include <filesystem>
#include <opencv2/opencv.hpp>

namespace fs = std::filesystem;

const cv::Size patternSize(14, 9);
constexpr float squareSize = 0.0185f;

int main()
{
    std::vector<cv::Point3f> obj_pts;
    for (int i = 0; i < patternSize.height; ++i)
        for (int j = 0; j < patternSize.width; ++j)
            obj_pts.emplace_back(cv::Point3f(j * squareSize, i * squareSize, 0.0f));

    cv::Size img_size;
    fs::path imgs_path = ".\\imgs";
    std::vector<std::vector<cv::Point2f>> imgs_pts;
    std::vector<std::vector<cv::Point3f>> objs_pts;
    for (const auto &entry : fs::directory_iterator(imgs_path))
    {
        if (!entry.is_regular_file() || entry.path().extension() != ".jpg")
            continue;

        cv::Mat img = cv::imread(entry.path().string());
        img_size = img.size();
        std::vector<cv::Point2f> corners;
        bool found = cv::findChessboardCornersSB(img, patternSize, corners);
        cv::drawChessboardCorners(img, patternSize, corners, found);
        if (!found)
            continue;

        imgs_pts.emplace_back(corners);
        objs_pts.emplace_back(obj_pts);
    }
    cv::Mat cam_mat, dist_coeffs;
    std::vector<cv::Mat> rvecs, tvecs;
    double rms = cv::calibrateCamera(objs_pts, imgs_pts, img_size, cam_mat, dist_coeffs, rvecs, tvecs);
    std::cout << "RMS error: " << rms << std::endl;
    std::cout << "Camera Matrix:\n"
         << cam_mat << std::endl;
    std::cout << "Distortion Coefficients:\n"
         << dist_coeffs << std::endl;
}