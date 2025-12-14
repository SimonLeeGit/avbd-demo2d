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
 * 弹簧约束模块
 * 实现两个刚体之间的弹簧连接，约束两点之间的距离
 * 
 * 弹簧约束是一个标量约束：
 * C(x) = ||posA - posB|| - rest_length
 * 
 * 特点：
 * - 只约束距离，不约束方向
 * - 通常使用软约束（有限刚度）
 * - 可以模拟弹性材料、布料、绳索等
 * - 涉及非线性几何（距离的平方根）
 */

#include "solver.h"

/**
 * 弹簧构造函数
 * @param solver 求解器指针
 * @param bodyA 物体A（弹簧的一端）
 * @param bodyB 物体B（弹簧的另一端）
 * @param rA 弹簧连接点在物体A局部坐标系中的位置
 * @param rB 弹簧连接点在物体B局部坐标系中的位置
 * @param stiffness 弹簧刚度（通常为有限值，表示软约束）
 * @param rest 弹簧的静止长度（<0时自动计算为当前距离）
 */
Spring::Spring(Solver* solver, Rigid* bodyA, Rigid* bodyB, float2 rA, float2 rB, float stiffness, float rest)
    : Force(solver, bodyA, bodyB), rA(rA), rB(rB), rest(rest)
{
    // 设置弹簧刚度（只有一个自由度：距离）
    this->stiffness[0] = stiffness;
    
    // 如果静止长度为负，自动计算为当前两点之间的距离
    // 这样可以方便地创建"当前状态为静止状态"的弹簧
    if (this->rest < 0)
        this->rest = length(transform(bodyA->position, rA) - transform(bodyB->position, rB));
}

/**
 * 计算当前状态的约束函数
 * @param alpha 稳定化参数（弹簧约束通常不使用稳定化）
 * 
 * 约束函数：C(x) = ||d|| - L₀
 * 其中：d = posA - posB（两点之间的向量）
 *      L₀ = rest（静止长度）
 * 
 * C > 0: 弹簧被拉伸
 * C < 0: 弹簧被压缩
 * C = 0: 弹簧处于静止长度
 */
void Spring::computeConstraint(float alpha)
{
    // 计算当前状态的约束函数值 C(x)
    // ||posA - posB|| - rest_length
    C[0] = length(transform(bodyA->position, rA) - transform(bodyB->position, rB)) - rest;
}

/**
 * 计算约束的雅可比矩阵和海森矩阵
 * @param body 要计算导数的物体（bodyA或bodyB）
 * 
 * 数学推导：
 * 约束函数：C = ||d|| - L₀，其中 d = posA - posB
 * 
 * 一阶导数（雅可比）：
 * ∂C/∂pos = d/||d|| = n（单位方向向量）
 * ∂C/∂θ = n·(∂d/∂θ) = n·(S·r)，其中S是旋转矩阵的导数
 * 
 * 二阶导数（海森）：
 * ∂²C/∂pos² = (I - n⊗n)/||d||（投影到垂直于n的平面）
 * ∂²C/∂pos∂θ = dxx·(S·r)
 * ∂²C/∂θ² = -2·n·r（旋转的二阶效应）
 */
void Spring::computeDerivatives(Rigid* body)
{
    // 计算指定物体的一阶和二阶导数
    
    // S: 2D旋转矩阵的导数（逆时针90度旋转）
    // S = [0 -1; 1 0]，用于计算 ∂(rotate(θ,r))/∂θ = rotate(θ, S·r)
    float2x2 S = { 0, -1, 1, 0 };
    
    // I: 单位矩阵
    float2x2 I = { 1, 0, 0, 1 };

    // d: 两个弹簧端点之间的向量
    float2 d = transform(bodyA->position, rA) - transform(bodyB->position, rB);
    
    // dlen2: 距离的平方
    float dlen2 = dot(d, d);
    
    // 特殊情况：两点重合，导数未定义
    if (dlen2 == 0)
        return;

    // dlen: 当前距离 ||d||
    float dlen = sqrtf(dlen2);
    
    // n: 单位方向向量 d/||d||
    float2 n = d / dlen;
    
    // dxx: 二阶导数矩阵 ∂²||d||/∂pos² = (I - n⊗n)/||d||
    // 这是距离函数的海森矩阵，表示垂直于n方向的曲率
    // outer(n,n) 是外积，产生投影矩阵
    float2x2 dxx = (I - outer(n, n)) / dlen;

    // === 物体A的导数计算 ===
    if (body == bodyA)
    {
        // Sr = ∂(rotate(θ,rA))/∂θ = rotate(θ, S·rA)
        // 表示局部坐标rA随角度变化的速度
        float2 Sr = rotate(bodyA->position.z, S * rA);
        
        // r: 局部坐标rA在世界坐标系中的位置
        float2 r = rotate(bodyA->position.z, rA);

        // dxr: 混合二阶导数 ∂²C/∂pos∂θ = dxx·Sr
        // 表示位置和角度的耦合效应
        float2 dxr = dxx * Sr;
        
        // drr: 纯角度二阶导数 ∂²C/∂θ²
        // = -2·n·r（因为旋转会改变r的方向）
        float drr = -dot(n, r) - dot(n, r);

        // === 雅可比矩阵 J（1×3）===
        // J = [∂C/∂x, ∂C/∂y, ∂C/∂θ]
        J[0].xy() = n;              // ∂C/∂pos = n（方向导数）
        J[0].z = dot(n, Sr);        // ∂C/∂θ = n·Sr（角度导数）
        
        // === 海森矩阵 H（3×3，展平为9元素数组）===
        // H = [∂²C/∂x²    ∂²C/∂x∂y   ∂²C/∂x∂θ  ]
        //     [∂²C/∂y∂x   ∂²C/∂y²    ∂²C/∂y∂θ  ]
        //     [∂²C/∂θ∂x   ∂²C/∂θ∂y   ∂²C/∂θ²   ]
        H[0] = {
            dxx.row[0].x, dxx.row[0].y, dxr.x,  // 第一行：关于x的二阶导数
            dxx.row[1].x, dxx.row[1].y, dxr.y,  // 第二行：关于y的二阶导数
            dxr.x,          dxr.y,        drr   // 第三行：关于θ的二阶导数
        };
    }
    // === 物体B的导数计算 ===
    else  // body == bodyB
    {
        // 物体B的计算与物体A类似，但符号相反
        // 因为约束是 d = posA - posB，对B求导会产生负号
        
        float2 Sr = rotate(bodyB->position.z, S * rB);
        float2 r = rotate(bodyB->position.z, rB);
        float2 dxr = dxx * Sr;
        
        // 注意：drr的符号与物体A相反
        float drr = dot(n, r) + dot(n, r);

        // 雅可比矩阵（符号相反）
        J[0].xy() = -n;             // ∂C/∂posB = -n
        J[0].z = dot(n, -Sr);       // ∂C/∂θB = -n·Sr
        
        // 海森矩阵（dxx相同，但dxr和drr的符号处理不同）
        H[0] = {
            dxx.row[0].x, dxx.row[0].y, dxr.x,
            dxx.row[1].x, dxx.row[1].y, dxr.y,
            dxr.x,          dxr.y,        drr
        };
    }
}

/**
 * 绘制弹簧的可视化表示
 * 用深红色线段连接两个弹簧端点
 */
void Spring::draw() const
{
    // 计算两个弹簧端点的世界坐标
    float2 v0 = transform(bodyA->position, rA);  // 物体A的连接点
    float2 v1 = transform(bodyB->position, rB);  // 物体B的连接点

    // 使用深红色绘制弹簧
    glColor3f(0.75f, 0.0f, 0.0f);
    glBegin(GL_LINES);
    glVertex2f(v0.x, v0.y);
    glVertex2f(v1.x, v1.y);
    glEnd();
}
