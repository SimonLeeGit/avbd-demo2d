/*
* Copyright (c) 2025 Chris Giles
*
* Permission to use, copy, modify, distribute and sell this software
* and its documentation for any purpose is hereby granted without fee,
* provided that the above copyright notice appear in all copies.
* Chris Giles makes no representations about the suitability
* of this software for any purpose.
* It is provided "as is" without express or implied warranty.
*/

/**
 * 关节约束模块
 * 实现刚体之间的关节连接，包括位置约束和角度约束
 * 支持可断裂关节和可变刚度设置
 * 
 * 关节约束包含3个自由度：
 * - X轴位置约束
 * - Y轴位置约束
 * - 角度约束（旋转）
 */

#include "solver.h"

/**
 * 关节构造函数
 * @param solver 求解器指针
 * @param bodyA 物体A（可为null，表示连接到世界空间）
 * @param bodyB 物体B（必须非null）
 * @param rA 关节在物体A局部坐标系中的位置
 * @param rB 关节在物体B局部坐标系中的位置
 * @param stiffness 三个自由度的刚度(x,y,angle)，inf表示硬约束
 * @param fracture 断裂阈值（角度约束的最大力矩）
 */
Joint::Joint(Solver* solver, Rigid* bodyA, Rigid* bodyB, float2 rA, float2 rB, float3 stiffness, float fracture)
    : Force(solver, bodyA, bodyB), rA(rA), rB(rB)
{
    // 设置三个自由度的刚度
    this->stiffness[0] = stiffness.x;  // X轴位置刚度
    this->stiffness[1] = stiffness.y;  // Y轴位置刚度
    this->stiffness[2] = stiffness.z;  // 角度刚度
    
    // 设置角度约束的断裂参数
    this->fmax[2] = fracture;      // 最大力矩
    this->fmin[2] = -fracture;     // 最小力矩
    this->fracture[2] = fracture;  // 断裂阈值
    
    // 计算初始相对角度（静止角度）
    this->restAngle = (bodyA ? bodyA->position.z : 0.0f) - bodyB->position.z;
    
    // 计算力矩臂的平方（用于角度约束的缩放）
    // 使用物体尺寸的平方和作为特征长度
    this->torqueArm = lengthSq((bodyA ? bodyA->size : float2{ 0, 0 }) + bodyB->size);
}

/**
 * 初始化约束
 * 在时间步开始时调用，存储初始约束函数值C(x-)
 * @return 如果至少有一个自由度有刚度则返回true
 */
bool Joint::initialize()
{
    // 存储时间步开始时的约束函数值 C(x-)
    // 注意：如果bodyA为null，则假设关节将物体连接到世界空间位置rA
    
    // 计算位置约束（X和Y方向）
    // C_pos = posA - posB（两个关节点之间的距离向量）
    C0.xy() = (bodyA ? transform(bodyA->position, rA) : rA) - transform(bodyB->position, rB);
    
    // 计算角度约束
    // C_angle = (angleA - angleB - restAngle) * torqueArm
    // 乘以torqueArm是为了将角度约束缩放到与位置约束相同的量级
    C0.z = ((bodyA ? bodyA->position.z : 0) - bodyB->position.z - restAngle) * torqueArm;
    
    // 如果所有刚度都为0，则约束无效
    return stiffness[0] != 0 || stiffness[1] != 0 || stiffness[2] != 0;
}

/**
 * 计算当前状态的约束函数
 * @param alpha 稳定化参数（用于硬约束的Baumgarte稳定化）
 */
void Joint::computeConstraint(float alpha)
{
    // 计算当前状态的约束函数值 C(x)
    float3 Cn;
    
    // 当前位置约束
    Cn.xy() = (bodyA ? transform(bodyA->position, rA) : rA) - transform(bodyB->position, rB);
    
    // 当前角度约束
    Cn.z = ((bodyA ? bodyA->position.z : 0) - bodyB->position.z - restAngle) * torqueArm;

    // 对每个自由度应用稳定化
    for (int i = 0; i < rows(); i++)
    {
        // 如果是硬约束（刚度为无穷大），应用Baumgarte稳定化（公式18）
        // C_stabilized = C(x) - alpha * C(x-)
        // 这会在求解时引入一个修正项，逐步消除初始误差
        if (isinf(stiffness[i]))
            C[i] = Cn[i] - C0[i] * alpha;
        else
            // 软约束直接使用当前约束值
            C[i] = Cn[i];
    }
}

/**
 * 计算约束的雅可比矩阵和海森矩阵
 * @param body 要计算导数的物体（bodyA或bodyB）
 * 
 * 雅可比矩阵 J = ∂C/∂q，其中q = (x, y, θ)
 * 海森矩阵 H = ∂²C/∂q²（这里只需要关于角度的二阶导数）
 */
void Joint::computeDerivatives(Rigid* body)
{
    // 为指定物体计算一阶和二阶导数
    if (body == bodyA)
    {
        // 将局部坐标rA旋转到世界坐标系
        float2 r = rotate(bodyA->position.z, rA);
        
        // 雅可比矩阵（3行×3列，对应3个约束和3个自由度）
        // J[0]: X位置约束对(x,y,θ)的导数
        // ∂C_x/∂x = 1, ∂C_x/∂y = 0, ∂C_x/∂θ = -r.y
        J[0] = { 1.0f, 0.0f, -r.y };
        
        // J[1]: Y位置约束对(x,y,θ)的导数
        // ∂C_y/∂x = 0, ∂C_y/∂y = 1, ∂C_y/∂θ = r.x
        J[1] = { 0.0f, 1.0f, r.x };
        
        // J[2]: 角度约束对(x,y,θ)的导数
        // ∂C_θ/∂x = 0, ∂C_θ/∂y = 0, ∂C_θ/∂θ = torqueArm
        J[2] = { 0.0f, 0.0f, torqueArm };
        
        // 海森矩阵（3×9，展平的3×3×3张量）
        // H[i][j*3+k] = ∂²C_i/∂q_j∂q_k
        // 只有关于角度的二阶导数非零
        H[0] = { 0, 0, 0, 0, 0, 0, 0, 0, -r.x };  // ∂²C_x/∂θ² = -r.x
        H[1] = { 0, 0, 0, 0, 0, 0, 0, 0, -r.y };  // ∂²C_y/∂θ² = -r.y
        H[2] = { 0, 0, 0, 0, 0, 0, 0, 0, 0 };     // ∂²C_θ/∂θ² = 0
    }
    else  // body == bodyB
    {
        // 物体B的导数符号相反（因为约束是posA - posB）
        float2 r = rotate(bodyB->position.z, rB);
        
        // 雅可比矩阵（符号相反）
        J[0] = { -1.0f, 0.0f, r.y };
        J[1] = { 0.0f, -1.0f, -r.x };
        J[2] = { 0.0f, 0.0f, -torqueArm };
        
        // 海森矩阵（符号相反）
        H[0] = { 0, 0, 0, 0, 0, 0, 0, 0, r.x };
        H[1] = { 0, 0, 0, 0, 0, 0, 0, 0, r.y };
        H[2] = { 0, 0, 0, 0, 0, 0, 0, 0, 0 };
    }
}

/**
 * 绘制关节的可视化表示
 * 用红色线段连接两个关节点
 */
void Joint::draw() const
{
    // 计算两个关节点的世界坐标
    float2 v0 = bodyA ? transform(bodyA->position, rA) : rA;  // 物体A的关节点（或世界空间点）
    float2 v1 = transform(bodyB->position, rB);               // 物体B的关节点

    // 使用深红色绘制
    glColor3f(0.75f, 0.0f, 0.0f);
    glBegin(GL_LINES);
    glVertex2f(v0.x, v0.y);
    glVertex2f(v1.x, v1.y);
    glEnd();
}
