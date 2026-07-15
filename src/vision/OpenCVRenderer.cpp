/**
 * @file OpenCVRenderer.cpp
 * @brief OpenCV 渲染器实现
 */

#include "OpenCVRenderer.h"
#include <QFile>
#include <QDebug>

cv::Mat OpenCVRenderer::renderPointCloud(
    const QVector<QPointF>& points,
    int width,
    int height,
    const QString& colormap)
{
    // 创建黑色画布
    cv::Mat image(height, width, CV_8UC3, cv::Scalar(10, 10, 30));
    
    if (points.isEmpty()) {
        return image;
    }
    
    // 固定视图范围（避免自动缩放导致看不出移动）
    float viewRange = 150.0f;  // 固定视野范围 150 米
    float centerX = 0.0f;
    float centerY = 0.0f;
    float scale = qMin(width, height) / 2.0f / (viewRange / 2);
    
    // 绘制网格
    cv::Scalar gridColor(30, 30, 60);
    int gridSize = 50;
    for (int x = 0; x < width; x += gridSize) {
        cv::line(image, cv::Point(x, 0), cv::Point(x, height), gridColor, 1);
    }
    for (int y = 0; y < height; y += gridSize) {
        cv::line(image, cv::Point(0, y), cv::Point(width, y), gridColor, 1);
    }
    
    // 绘制坐标轴
    cv::Scalar axisColor(60, 60, 100);
    cv::line(image, cv::Point(width/2, 0), cv::Point(width/2, height), axisColor, 2);
    cv::line(image, cv::Point(0, height/2), cv::Point(width, height/2), axisColor, 2);
    
    // 绘制点云
    int maxRadius = qMin(width, height) / 2 - 40;
    
    for (const auto& point : points) {
        // 计算距离
        float dx = point.x() - centerX;
        float dy = point.y() - centerY;
        float distance = std::sqrt(dx * dx + dy * dy);
        
        // 归一化距离 (0.0-1.0) - 使用固定范围
        float viewRange = 150.0f;
        float normalizedDist = qBound(0.0f, distance / (viewRange / 2), 1.0f);
        
        // 获取颜色
        cv::Scalar color;
        if (colormap == "rainbow") {
            color = getRainbowColor(normalizedDist);
        } else if (colormap == "heatmap") {
            color = getHeatmapColor(normalizedDist);
        } else {
            color = cv::Scalar(0, 255, 0);  // 默认绿色
        }
        
        // 转换坐标（直接使用 scale，不再乘以 5）
        int x = width / 2 + (int)(point.x() * scale);
        int y = height / 2 - (int)(point.y() * scale);
        
        // 点大小（近处大，远处小）
        int pointSize = qBound(2, 8 - (int)(normalizedDist * 4), 8);
        
        // 绘制点
        cv::circle(image, cv::Point(x, y), pointSize, color, -1);
    }
    
    // 绘制中心点
    cv::circle(image, cv::Point(width/2, height/2), 10, cv::Scalar(0, 0, 255), -1);
    
    // 绘制距离环
    cv::Scalar ringColor(50, 50, 80);
    for (int r = maxRadius / 3; r < maxRadius; r += maxRadius / 3) {
        cv::ellipse(image, cv::Point(width/2, height/2), 
                   cv::Size(r, r), 0, 0, 360, ringColor, 1, cv::LINE_AA);
    }
    
    // 添加标题
    cv::putText(image, "LiDAR Point Cloud (OpenCV)", 
               cv::Point(20, 30), cv::FONT_HERSHEY_SIMPLEX, 0.7, 
               cv::Scalar(200, 200, 255), 2);
    
    // 添加点数统计
    QString stats = QString("Points: %1").arg(points.size());
    cv::putText(image, stats.toStdString(), 
               cv::Point(20, height - 20), cv::FONT_HERSHEY_SIMPLEX, 0.5,
               cv::Scalar(150, 150, 200), 1);
    
    return image;
}

void OpenCVRenderer::saveImage(const cv::Mat& image, const QString& path)
{
    cv::imwrite(path.toStdString(), image);
    qDebug() << "图像已保存:" << path;
}

cv::Scalar OpenCVRenderer::getRainbowColor(float value)
{
    // value: 0.0 (近) - 1.0 (远)
    // 彩虹色：红 -> 橙 -> 黄 -> 绿 -> 青 -> 蓝 -> 紫
    
    float r, g, b;
    
    if (value < 0.166) {
        r = 255;
        g = value * 6 * 255;
        b = 0;
    } else if (value < 0.333) {
        r = 255 - (value - 0.166) * 6 * 255;
        g = 255;
        b = 0;
    } else if (value < 0.5) {
        r = 0;
        g = 255;
        b = (value - 0.333) * 6 * 255;
    } else if (value < 0.666) {
        r = 0;
        g = 255 - (value - 0.5) * 6 * 255;
        b = 255;
    } else if (value < 0.833) {
        r = (value - 0.666) * 6 * 255;
        g = 0;
        b = 255;
    } else {
        r = 255;
        g = 0;
        b = 255 - (value - 0.833) * 6 * 255;
    }
    
    return cv::Scalar(b, g, r);  // OpenCV 使用 BGR 顺序
}

cv::Scalar OpenCVRenderer::getHeatmapColor(float value)
{
    // 热力图：蓝 -> 青 -> 绿 -> 黄 -> 红
    
    float r, g, b;
    
    if (value < 0.25) {
        r = 0;
        g = value * 4 * 255;
        b = 255;
    } else if (value < 0.5) {
        r = 0;
        g = 255;
        b = 255 - (value - 0.25) * 4 * 255;
    } else if (value < 0.75) {
        r = (value - 0.5) * 4 * 255;
        g = 255;
        b = 0;
    } else {
        r = 255;
        g = 255 - (value - 0.75) * 4 * 255;
        b = 0;
    }
    
    return cv::Scalar(b, g, r);
}
