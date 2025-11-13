/*******************************************************************************
 * Software License Agreement (BSD License)
 *
 * Copyright (c) 2022 Zhang Zhimeng
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice,
 *    this list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice,
 *    this list of conditions and the following disclaimer in the documentation
 *    and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY
 * EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES
 * OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT
 * SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED
 * TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR
 * BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY
 * WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 ******************************************************************************/

#ifndef HYBRID_A_STAR_HYBRID_A_STAR_H
#define HYBRID_A_STAR_HYBRID_A_STAR_H

#include "rs_path.h"             // 参考路径
#include "state_node.h"          // 状态节点类，存储车辆位置、角度、代价等信息。

#include <glog/logging.h>        // 日志库

#include <map>
#include <memory>

class HybridAStar {
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW    // Eigen 库内存对齐宏，避免内存错误

    // 禁用默认构造函数，必须通过带参构造函数初始化
    HybridAStar() = delete;

    // 构造函数：初始化算法关键参数
    // 参数说明：
    // steering_angle: 最大转向角（度）
    // steering_angle_discrete_num: 转向角离散数量（将连续转向角离散化，减少搜索空间）
    // segment_length: 每段路径长度（车辆运动的步长总长度）
    // segment_length_discrete_num: 每段路径的离散步数（将segment_length拆分为多步小移动）
    // wheel_base: 车辆轴距（前后轴距离，用于运动学模型）
    // steering_penalty: 转向代价惩罚（鼓励少转向的路径）
    // reversing_penalty: 倒车代价惩罚（鼓励前进，避免频繁倒车）
    // steering_change_penalty: 转向角变化代价惩罚（鼓励转向平滑）
    // shot_distance: 启发式搜索中“射击”（直接连接到目标）的距离阈值
    // grid_size_phi: 角度维度的网格数量（将360度分为多少份，离散化角度）
    HybridAStar(double steering_angle, int steering_angle_discrete_num, double segment_length,
                int segment_length_discrete_num, double wheel_base, double steering_penalty,
                double reversing_penalty, double steering_change_penalty, double shot_distance,
                int grid_size_phi = 72);

    // 析构函数、释放内存
    ~HybridAStar();

    // 初始化地图和网格参
    // 参数：地图边界（x_lower/x_upper/y_lower/y_upper）、状态网格分辨率、地图网格分辨率数
    void Init(double x_lower, double x_upper, double y_lower, double y_upper,
              double state_grid_resolution, double map_grid_resolution = 0.1);
    
    // 核心函数：从起点到终点搜索路径
    // 参数：start_state（起点：x, y, 角度）、goal_state（终点：x, y, 角度）
    // 返回值：是否找到可行路径
    bool Search(const Vec3d &start_state, const Vec3d &goal_state);

    // 获取搜索过程中生成的树（用于可视化）
    VectorVec4d GetSearchedTree();

    // 获取最终路径（x, y, 角度）
    VectorVec3d GetPath() const;

    // 辅助函数：获取访问过的节点数量（调试用）
    __attribute__((unused)) int GetVisitedNodesNumber() const { return visited_node_number_; }
    
    // 辅助函数：获取路径总长度
    __attribute__((unused)) double GetPathLength() const;
    
    // 坐标四舍五入（辅助函数）
    __attribute__((unused)) Vec2d CoordinateRounding(const Vec2d &pt) const;

    // 将物理坐标（x, y）转换为地图网格索引（用于碰撞检测）
    Vec2i Coordinate2MapGridIndex(const Vec2d &pt) const;

    // 设置障碍物（物理坐标或网格索引）
    void SetObstacle(double pt_x, double pt_y);

    void SetObstacle(unsigned int x, unsigned int y);

    /*!
     * Set vehicle shape
     * Consider the shape of the vehicle as a rectangle.
     * @param length vehicle length (a to c)
     * @param width vehicle width (a to d)
     * 后轮到车尾的距离
     * @param rear_axle_dist Length from rear axle to rear (a to b)
     *
     *         b
     *  a  ---------------- c
     *    |    |          |    Front
     *    |    |          |
     *  d  ----------------
     */
    // 设置车辆形状
    void SetVehicleShape(double length, double width, double rear_axle_dist);

    // 重置算法状态（清空节点、路径等，准备下次搜索）
    void Reset();

private:
    // 检查网格索引处是否有障碍物
    inline bool HasObstacle(int grid_index_x, int grid_index_y) const;

    inline bool HasObstacle(const Vec2i &grid_index) const;
    
    // 检查车辆（x ,y, theda）位置是否碰撞
    // 原理：将车辆矩形的四个顶点通过角度theta旋转后，检查边缘是否与障碍物碰撞
    bool CheckCollision(const double &x, const double &y, const double &theta);

    // 线段碰撞检测（基于Bresenham算法）
    // 检查从（x0,y0）到（x1,y1）的线段是否穿过障碍物
    inline bool LineCheck(double x0, double y0, double x1, double y1);
    
    // 解析扩展：尝试直接从当前节点生成到目标的可行路径（加速搜索）
    bool AnalyticExpansions(const StateNode::Ptr &current_node_ptr,
                            const StateNode::Ptr &goal_node_ptr, double &length);

    // 计算代价g（从起点到当前节点的实际代价）
    inline double ComputeG(const StateNode::Ptr &current_node_ptr, const StateNode::Ptr &neighbor_node_ptr) const;

    // 计算启发式代价h（当前节点到目标的估计代价，影响搜索效率）
    inline double ComputeH(const StateNode::Ptr &current_node_ptr, const StateNode::Ptr &terminal_node_ptr);
    
    // 将车辆状态（x, y, theta）转换为网格索引（用于节点去重）
    inline Vec3i State2Index(const Vec3d &state) const;

    // 将地图网格索引转换为物理坐标
    inline Vec2d MapGridIndex2Coordinate(const Vec2i &grid_index) const;

    // 生成当前节点的所有邻居节点（基于车辆运动模型）
    void GetNeighborNodes(const StateNode::Ptr &curr_node_ptr, std::vector<StateNode::Ptr> &neighbor_nodes);

    /*!
     * Simplified car model. Center of the rear axle
     * refer to: http://planning.cs.uiuc.edu/node658.html
     * @param step_size Length of discrete steps
     * @param phi Car steering angle
     * @param x Car position (world frame)
     * @param y Car position (world frame)
     * @param theta Car yaw (world frame)
     */
    // 车辆运动学模型（简化的自行车模型）
    // 参考：http://planning.cs.uiuc.edu/node658.html
    // 参数：step_size（单步移动距离）、phi（转向角）、当前x,y,theta，输出新的x,y,theta
    inline void DynamicModel(const double &step_size, const double &phi, double &x, double &y, double &theta) const;

    // 将角度归一化到[-pi, pi]
    static inline double Mod2Pi(const double &x);
    
    // 检查点是否超出地图边界
    bool BeyondBoundary(const Vec2d &pt) const;
    
    // 释放动态分配的内存
    void ReleaseMemory();

private:
    // 地图数据（0：自由空间，1：障碍物）
    uint8_t *map_data_ = nullptr;
    // 网格分辨率（状态网格：用于节点存储；地图网格：用于碰撞检测）
    double STATE_GRID_RESOLUTION_{}, MAP_GRID_RESOLUTION_{};
    // 角度分辨率（每格角度大小，单位：弧度）
    double ANGULAR_RESOLUTION_{};
    // 网格尺寸（x, y, 角度三个维度的网格数量）
    int STATE_GRID_SIZE_X_{}, STATE_GRID_SIZE_Y_{}, STATE_GRID_SIZE_PHI_{};
    int MAP_GRID_SIZE_X_{}, MAP_GRID_SIZE_Y_{};
    
    // 地图边界（物理坐标）
    double map_x_lower_{}, map_x_upper_{}, map_y_lower_{}, map_y_upper_{};
    // 目标节点指针
    StateNode::Ptr terminal_node_ptr_ = nullptr;
    // 三维网格地图：存储已访问的节点（x网格, y网格, 角度网格）-> 节点指针
    StateNode::Ptr ***state_node_map_ = nullptr;
    // 优先队列（openset）：按代价（f = g + h）排序，每次扩展代价最小的节点
    std::multimap<double, StateNode::Ptr> openset_;
    
    // 车辆参数
    double wheel_base_;         // 轴距
    double segment_length_;     // 每段路径总长度
    double move_step_size_;     // 单步移动距离（segment_length_ / 离散步数）
    double steering_radian_step_size_;  // 转向角离散步长（弧度）
    double steering_radian_;    // 最大转向角（弧度）
    double tie_breaker_;        // 打破平局的系数（避免算法在相同代价节点间震荡）

    // 算法参数
    double shot_distance_;              // 解析扩展的距离阈值
    int segment_length_discrete_num_;   // 每段路径的离散步数
    int steering_discrete_num_;         // 转向角离散数量
    double steering_penalty_;           // 转向代价惩罚系数
    double reversing_penalty_;          // 倒车代价惩罚系数
    double steering_change_penalty_;    // 转向角变化代价惩罚系数
    
    // 路径信息
    double path_length_ = 0.0;          // 路径总长度
    // Reeds-Shepp路径指针（用于生成平滑路径）
    std::shared_ptr<RSPath> rs_path_ptr_;
    
    // 车辆形状（矩形顶点坐标，相对于后轴中心）
    VecXd vehicle_shape_;
    MatXd vehicle_shape_discrete_;

    // 调试信息
    double check_collision_use_time = 0.0;  // 碰撞检测总耗时
    int num_check_collision = 0;            // 碰撞检测次数
    int visited_node_number_ = 0;           // 访问过的节点总数
};

#endif //HYBRID_A_STAR_HYBRID_A_STAR_H
