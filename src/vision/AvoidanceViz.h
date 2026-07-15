/**
 * @file AvoidanceViz.h
 * @brief 避障场景可视化 - 展示决策、规划、控制
 */

#ifndef AVOIDANCEVIZ_H
#define AVOIDANCEVIZ_H

#include <QVector>
#include <QPointF>
#include <QString>
#include <opencv2/opencv.hpp>

struct Obstacle {
    QString id;
    QString type;  // "static", "dynamic", "pedestrian"
    float x, y;
    float width, length;
};

struct Decision {
    bool isAvoiding;
    int direction;  // -1: left, 1: right
    float targetSpeed;
    float targetY;
};

class AvoidanceViz
{
public:
    /**
     * @brief 渲染避障场景
     * @param points 点云数据
     * @param obstacles 障碍物列表
     * @param decision 当前决策
     * @param trajectory 规划轨迹
     * @param width 图像宽度
     * @param height 图像高度
     * @return OpenCV 图像
     */
    static cv::Mat renderScene(
        const QVector<QPointF>& points,
        const QVector<Obstacle>& obstacles,
        const Decision& decision,
        const QVector<QPointF>& trajectory,
        int width = 1280,
        int height = 720
    );
    
    /**
     * @brief 绘制自车
     */
    static void drawEgoVehicle(cv::Mat& image, float x, float y, float heading,
                               float width = 40, float length = 80);
    
    /**
     * @brief 绘制障碍物
     */
    static void drawObstacle(cv::Mat& image, const Obstacle& obs,
                            float egoX, float egoY, float scale);
    
    /**
     * @brief 绘制规划轨迹
     */
    static void drawTrajectory(cv::Mat& image, const QVector<QPointF>& traj,
                              float egoX, float egoY, float scale);
    
    /**
     * @brief 绘制实际行驶轨迹（历史路径）
     */
    static void drawActualPath(cv::Mat& image, const QVector<QPointF>& path,
                              float egoX, float egoY, float scale);
    
    /**
     * @brief 绘制图例
     */
    static void drawLegend(cv::Mat& image);
    
    /**
     * @brief 绘制决策信息面板
     */
    static void drawDecisionPanel(cv::Mat& image, const Decision& decision,
                                 int frame, float speed);
    
    /**
     * @brief 获取障碍物颜色
     */
    static cv::Scalar getObstacleColor(const QString& type);
};

#endif // AVOIDANCEVIZ_H
