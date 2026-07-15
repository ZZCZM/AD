/**
 * @file OpenCVRenderer.h
 * @brief OpenCV 渲染器 - 美化点云显示
 */

#ifndef OPENCVRENDERER_H
#define OPENCVRENDERER_H

#include <QVector>
#include <QPointF>
#include <QString>
#include <opencv2/opencv.hpp>

class OpenCVRenderer
{
public:
    /**
     * @brief 渲染点云为图像
     * @param points 点云数据
     * @param width 图像宽度
     * @param height 图像高度
     * @param colormap 颜色映射："rainbow", "jet", "hot", "cool"
     * @return OpenCV 图像
     */
    static cv::Mat renderPointCloud(
        const QVector<QPointF>& points,
        int width = 800,
        int height = 800,
        const QString& colormap = "rainbow"
    );
    
    /**
     * @brief 保存图像
     * @param image OpenCV 图像
     * @param path 保存路径
     */
    static void saveImage(const cv::Mat& image, const QString& path);
    
    /**
     * @brief 获取彩虹色
     * @param value 值 (0.0-1.0)
     * @return BGR 颜色
     */
    static cv::Scalar getRainbowColor(float value);
    
    /**
     * @brief 获取热力图颜色
     * @param value 值 (0.0-1.0)
     * @return BGR 颜色
     */
    static cv::Scalar getHeatmapColor(float value);
};

#endif // OPENCVRENDERER_H
