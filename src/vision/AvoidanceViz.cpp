/**
 * @file AvoidanceViz.cpp
 * @brief 避障场景可视化实现
 */

#include "AvoidanceViz.h"
#include <cmath>

cv::Mat AvoidanceViz::renderScene(
    const QVector<QPointF>& points,
    const QVector<Obstacle>& obstacles,
    const Decision& decision,
    const QVector<QPointF>& trajectory,
    int width,
    int height)
{
    // 创建深色画布
    cv::Mat image(height, width, CV_8UC3, cv::Scalar(15, 15, 35));
    
    float scale = qMin(width, height) / 300.0f;  // 300 米视野
    float egoX = 0, egoY = 0;
    
    // 1. 绘制网格
    cv::Scalar gridColor(40, 40, 70);
    int gridSize = 50;
    for (int x = 0; x < width; x += gridSize) {
        cv::line(image, cv::Point(x, 0), cv::Point(x, height), gridColor, 1);
    }
    for (int y = 0; y < height; y += gridSize) {
        cv::line(image, cv::Point(0, y), cv::Point(width, y), gridColor, 1);
    }
    
    // 2. 绘制道路边界
    cv::Scalar roadColor(60, 60, 100);
    int roadHalfWidth = int(7.5 * scale);
    cv::line(image, cv::Point(0, height/2 - roadHalfWidth),
             cv::Point(width, height/2 - roadHalfWidth), roadColor, 2);
    cv::line(image, cv::Point(0, height/2 + roadHalfWidth),
             cv::Point(width, height/2 + roadHalfWidth), roadColor, 2);
    
    // 3. 绘制车道中心线
    cv::Scalar laneColor(80, 80, 120);
    for (int x = 0; x < width; x += 40) {
        cv::line(image, cv::Point(x, height/2),
                 cv::Point(x + 20, height/2), laneColor, 2);
    }
    
    // 4. 绘制规划轨迹
    if (!trajectory.isEmpty()) {
        drawTrajectory(image, trajectory, egoX, egoY, scale);
    }
    
    // 5. 绘制障碍物
    for (const auto& obs : obstacles) {
        drawObstacle(image, obs, egoX, egoY, scale);
    }
    
    // 6. 绘制自车
    drawEgoVehicle(image, egoX, egoY, 0, 30, 60);
    
    // 6.5 绘制实际行驶轨迹（历史路径）- 在自车之前绘制，避免遮挡
    static QVector<QPointF> actualPathHistory;
    actualPathHistory.append(QPointF(egoX, egoY));
    if (actualPathHistory.size() > 200) {
        actualPathHistory.removeFirst();
    }
    drawActualPath(image, actualPathHistory, egoX, egoY, scale);
    
    // 7. 绘制点云（带颜色映射）
    for (const auto& point : points) {
        float dist = std::sqrt(point.x()*point.x() + point.y()*point.y());
        float normalizedDist = qBound(0.0f, dist / 150.0f, 1.0f);
        
        // 彩虹色
        uchar r, g, b;
        if (normalizedDist < 0.5) {
            r = 255;
            g = normalizedDist * 2 * 255;
            b = 0;
        } else {
            r = 255 - (normalizedDist - 0.5) * 2 * 255;
            g = 255;
            b = (normalizedDist - 0.5) * 2 * 255;
        }
        
        int x = width/2 + int(point.x() * scale);
        int y = height/2 - int(point.y() * scale);
        int pointSize = qBound(2, 6 - int(normalizedDist * 3), 6);
        
        cv::circle(image, cv::Point(x, y), pointSize, cv::Scalar(b, g, r), -1);
    }
    
    // 8. 绘制决策信息面板
    drawDecisionPanel(image, decision, 0, 10.0);
    
    // 9. 绘制标题
    cv::putText(image, "EmbedAuto - Autonomous Avoidance Demo",
               cv::Point(20, 30), cv::FONT_HERSHEY_SIMPLEX, 0.7,
               cv::Scalar(255, 255, 255), 2);
    
    // 10. 绘制图例
    drawLegend(image);
    
    return image;
}

void AvoidanceViz::drawEgoVehicle(cv::Mat& image, float x, float y,
                                  float heading, float width, float length)
{
    Q_UNUSED(x); Q_UNUSED(y); Q_UNUSED(heading);
    
    int cx = image.cols / 2;
    int cy = image.rows / 2;
    
    // 自车：用三角形箭头表示，明确车头方向（向上）
    cv::Scalar egoColor(0, 255, 255);  // 青色 - 更醒目
    
    // 绘制三角形车身（箭头向上表示车头）
    int triangleSize = 35;
    std::vector<cv::Point> triangle = {
        cv::Point(cx, cy - triangleSize),      // 车顶（车头）
        cv::Point(cx - triangleSize/2, cy + triangleSize/2),  // 左下
        cv::Point(cx + triangleSize/2, cy + triangleSize/2)   // 右下
    };
    cv::fillConvexPoly(image, triangle, egoColor);
    cv::polylines(image, triangle, true, cv::Scalar(0, 0, 0), 2);
    
    // 车头高光点
    cv::circle(image, cv::Point(cx, cy - triangleSize + 5), 4, cv::Scalar(255, 255, 255), -1);
}

void AvoidanceViz::drawObstacle(cv::Mat& image, const Obstacle& obs,
                               float egoX, float egoY, float scale)
{
    // 转换到自车坐标系
    float relX = obs.x - egoX;
    float relY = obs.y - egoY;
    
    // 只绘制视野内的障碍物
    if (relX < -50 || relX > 150 || relY < -30 || relY > 30) {
        return;
    }
    
    int x = image.cols/2 + int(relX * scale);
    int y = image.rows/2 - int(relY * scale);
    
    cv::Scalar color = getObstacleColor(obs.type);
    
    if (obs.type == "pedestrian") {
        // 行人：红色圆形 + 外圈光晕
        cv::circle(image, cv::Point(x, y), 18, cv::Scalar(0, 0, 200), -1);  // 深红填充
        cv::circle(image, cv::Point(x, y), 18, cv::Scalar(0, 100, 255), 3);  // 橙色外圈
        cv::circle(image, cv::Point(x, y), 6, cv::Scalar(255, 255, 255), -1);  // 白色中心点
    } else {
        // 车辆：矩形 + 粗边框
        int w = int(obs.width * scale);
        int l = int(obs.length * scale);
        cv::Rect rect(x - w/2, y - l/2, w, l);
        cv::rectangle(image, rect, color, -1);  // 填充
        cv::rectangle(image, rect, cv::Scalar(0, 0, 0), 3);  // 加粗黑边
        
        // 车头方向指示（小圆点）
        cv::circle(image, cv::Point(x, y - l/4), 4, cv::Scalar(255, 255, 255), -1);
    }
    
    // 障碍物 ID 标签 - 加大加粗
    QString label = obs.id + QString(" [%1]").arg(obs.type);
    int baseline;
    cv::Size textSize = cv::getTextSize(label.toStdString(), cv::FONT_HERSHEY_SIMPLEX,
                                        0.7, 2, &baseline);
    // 黑色背景衬托
    cv::rectangle(image, 
                  cv::Point(x - textSize.width/2 - 3, y - textSize.height - 8),
                  cv::Point(x + textSize.width/2 + 3, y),
                  cv::Scalar(0, 0, 0), -1);
    cv::putText(image, label.toStdString(),
               cv::Point(x - textSize.width/2, y - 5),
               cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(255, 255, 255), 2);
}

void AvoidanceViz::drawTrajectory(cv::Mat& image, const QVector<QPointF>& traj,
                                  float egoX, float egoY, float scale)
{
    if (traj.size() < 2) return;
    
    // 规划轨迹：蓝色虚线（期望路径）- 加粗
    cv::Scalar planColor(255, 200, 100);  // 蓝绿色
    
    for (int i = 0; i < traj.size() - 1; i++) {
        float relX1 = traj[i].x() - egoX;
        float relY1 = traj[i].y() - egoY;
        float relX2 = traj[i+1].x() - egoX;
        float relY2 = traj[i+1].y() - egoY;
        
        int x1 = image.cols/2 + int(relX1 * scale);
        int y1 = image.rows/2 - int(relY1 * scale);
        int x2 = image.cols/2 + int(relX2 * scale);
        int y2 = image.rows/2 - int(relY2 * scale);
        
        // 虚线绘制 - 加粗线段
        float dist = std::sqrt((x2-x1)*(x2-x1) + (y2-y1)*(y2-y1));
        int segments = int(dist / 15);
        for (int j = 0; j < segments; j += 2) {
            float t1 = float(j) / segments;
            float t2 = float(j + 1) / segments;
            int sx1 = x1 + int((x2 - x1) * t1);
            int sy1 = y1 + int((y2 - y1) * t1);
            int sx2 = x1 + int((x2 - x1) * t2);
            int sy2 = y1 + int((y2 - y1) * t2);
            cv::line(image, cv::Point(sx1, sy1), cv::Point(sx2, sy2), planColor, 5);
        }
    }
    
    // 轨迹终点标记 - 加大
    QPointF end = traj.last();
    int ex = image.cols/2 + int((end.x() - egoX) * scale);
    int ey = image.rows/2 - int((end.y() - egoY) * scale);
    cv::circle(image, cv::Point(ex, ey), 12, planColor, -1);
    cv::circle(image, cv::Point(ex, ey), 12, cv::Scalar(0, 0, 0), 2);
}

void AvoidanceViz::drawDecisionPanel(cv::Mat& image, const Decision& decision,
                                     int frame, float speed)
{
    Q_UNUSED(frame);
    
    // 面板背景 - 加大
    cv::Rect panel(15, 50, 320, 160);
    cv::rectangle(image, panel, cv::Scalar(30, 30, 50), -1);
    cv::rectangle(image, panel, cv::Scalar(100, 100, 150), 2);
    
    // 标题
    cv::putText(image, "Decision Module",
               cv::Point(25, 75), cv::FONT_HERSHEY_SIMPLEX, 0.7,
               cv::Scalar(255, 255, 255), 2);
    
    // 避障状态 - 加大加粗
    QString avoidStatus = decision.isAvoiding ? "[!] AVOIDING" : "[OK] CRUISING";
    cv::Scalar avoidColor = decision.isAvoiding ?
                           cv::Scalar(0, 0, 255) : cv::Scalar(0, 255, 0);
    cv::putText(image, avoidStatus.toStdString(),
               cv::Point(25, 105), cv::FONT_HERSHEY_SIMPLEX, 0.65,
               avoidColor, 2);
    
    // 速度
    QString speedText = QString("Speed: %1 m/s (%2 km/h)").arg(speed, 4, 'f', 1)
                                                    .arg(speed * 3.6, 5, 'f', 0);
    cv::putText(image, speedText.toStdString(),
               cv::Point(25, 130), cv::FONT_HERSHEY_SIMPLEX, 0.55,
               cv::Scalar(200, 255, 200), 1);
    
    // 方向
    QString dirText;
    if (decision.direction < 0) {
        dirText = "Direction: <<< LEFT";
    } else if (decision.direction > 0) {
        dirText = "Direction: RIGHT >>>";
    } else {
        dirText = "Direction: CENTER";
    }
    cv::putText(image, dirText.toStdString(),
               cv::Point(25, 155), cv::FONT_HERSHEY_SIMPLEX, 0.55,
               cv::Scalar(200, 200, 255), 1);
    
    // 目标速度
    QString targetSpeed = QString("Target: %1 m/s").arg(decision.targetSpeed, 4, 'f', 1);
    cv::putText(image, targetSpeed.toStdString(),
               cv::Point(25, 180), cv::FONT_HERSHEY_SIMPLEX, 0.55,
               cv::Scalar(200, 200, 255), 1);
}

cv::Scalar AvoidanceViz::getObstacleColor(const QString& type)
{
    if (type == "static") {
        return cv::Scalar(0, 255, 255);  // 黄色 - 静态障碍
    } else if (type == "dynamic") {
        return cv::Scalar(0, 165, 255);  // 橙色 - 动态障碍
    } else if (type == "pedestrian") {
        return cv::Scalar(0, 0, 255);    // 红色 - 行人
    }
    return cv::Scalar(255, 255, 255);    // 白色 - 未知
}

void AvoidanceViz::drawActualPath(cv::Mat& image, const QVector<QPointF>& path,
                                  float egoX, float egoY, float scale)
{
    if (path.size() < 2) return;
    
    // 实际行驶轨迹：红色实线（历史路径）- 加粗 + 渐变
    cv::Scalar pathColor(0, 0, 255);  // 红色
    
    for (int i = 0; i < path.size() - 1; i++) {
        float relX1 = path[i].x() - egoX;
        float relY1 = path[i].y() - egoY;
        float relX2 = path[i+1].x() - egoX;
        float relY2 = path[i+1].y() - egoY;
        
        int x1 = image.cols/2 + int(relX1 * scale);
        int y1 = image.rows/2 - int(relY1 * scale);
        int x2 = image.cols/2 + int(relX2 * scale);
        int y2 = image.rows/2 - int(relY2 * scale);
        
        // 加粗线条，带白色外边框增强对比
        cv::line(image, cv::Point(x1, y1), cv::Point(x2, y2), cv::Scalar(200, 200, 255), 7);  // 白色底
        cv::line(image, cv::Point(x1, y1), cv::Point(x2, y2), pathColor, 5);  // 红色覆盖
    }
    
    // 起点标记（绿色大圆点）
    if (!path.isEmpty()) {
        QPointF start = path.first();
        int sx = image.cols/2 + int((start.x() - egoX) * scale);
        int sy = image.rows/2 - int((start.y() - egoY) * scale);
        cv::circle(image, cv::Point(sx, sy), 10, cv::Scalar(0, 255, 0), -1);
        cv::circle(image, cv::Point(sx, sy), 10, cv::Scalar(0, 0, 0), 2);
    }
    
    // 终点标记（当前位置，黄色）
    if (path.size() > 1) {
        QPointF end = path.last();
        int ex = image.cols/2 + int((end.x() - egoX) * scale);
        int ey = image.rows/2 - int((end.y() - egoY) * scale);
        cv::circle(image, cv::Point(ex, ey), 8, cv::Scalar(0, 255, 255), -1);
        cv::circle(image, cv::Point(ex, ey), 8, cv::Scalar(0, 0, 0), 2);
    }
}

void AvoidanceViz::drawLegend(cv::Mat& image)
{
    // 图例背景 - 加大
    cv::Rect legend(15, image.rows - 140, 380, 125);
    cv::rectangle(image, legend, cv::Scalar(30, 30, 50), -1);
    cv::rectangle(image, legend, cv::Scalar(80, 80, 120), 2);
    
    // 图例标题
    cv::putText(image, "Legend",
               cv::Point(25, image.rows - 120), cv::FONT_HERSHEY_SIMPLEX, 0.7,
               cv::Scalar(255, 255, 255), 2);
    
    // 图例项 1: 自车（三角形）
    std::vector<cv::Point> triangle = {
        cv::Point(35, image.rows - 105),
        cv::Point(25, image.rows - 95),
        cv::Point(45, image.rows - 95)
    };
    cv::fillConvexPoly(image, triangle, cv::Scalar(0, 255, 255));
    cv::polylines(image, triangle, true, cv::Scalar(0, 0, 0), 2);
    cv::putText(image, "Ego Vehicle (Triangle)",
               cv::Point(55, image.rows - 100), cv::FONT_HERSHEY_SIMPLEX, 0.5,
               cv::Scalar(255, 255, 255), 1);
    
    // 图例项 2: 规划路径（蓝色虚线 - 加粗）
    cv::line(image, cv::Point(25, image.rows - 80), cv::Point(55, image.rows - 80),
             cv::Scalar(255, 200, 100), 4);
    cv::putText(image, "Planned Path (Dashed)",
               cv::Point(65, image.rows - 75), cv::FONT_HERSHEY_SIMPLEX, 0.5,
               cv::Scalar(255, 255, 255), 1);
    
    // 图例项 3: 实际轨迹（红色实线 - 加粗）
    cv::line(image, cv::Point(25, image.rows - 60), cv::Point(55, image.rows - 60),
             cv::Scalar(0, 0, 255), 5);
    cv::putText(image, "Actual Path (Solid)",
               cv::Point(65, image.rows - 55), cv::FONT_HERSHEY_SIMPLEX, 0.5,
               cv::Scalar(255, 255, 255), 1);
    
    // 图例项 4: 障碍物颜色
    cv::circle(image, cv::Point(35, image.rows - 40), 6, cv::Scalar(0, 255, 255), -1);  // 静态
    cv::putText(image, "Static Obstacle",
               cv::Point(50, image.rows - 35), cv::FONT_HERSHEY_SIMPLEX, 0.5,
               cv::Scalar(255, 255, 255), 1);
    
    cv::circle(image, cv::Point(200, image.rows - 40), 6, cv::Scalar(0, 165, 255), -1);  // 动态
    cv::putText(image, "Dynamic Obstacle",
               cv::Point(215, image.rows - 35), cv::FONT_HERSHEY_SIMPLEX, 0.5,
               cv::Scalar(255, 255, 255), 1);
    
    cv::circle(image, cv::Point(35, image.rows - 22), 6, cv::Scalar(0, 0, 255), -1);  // 行人
    cv::putText(image, "Pedestrian",
               cv::Point(50, image.rows - 17), cv::FONT_HERSHEY_SIMPLEX, 0.5,
               cv::Scalar(255, 255, 255), 1);
}
