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
 * 电机（马达）约束模块
 * 实现两个刚体之间的角速度驱动，模拟电机的旋转效果
 * 
 * 电机约束是一个标量约束，控制两个物体之间的相对角速度：
 * C(x) = Δθ - ω·dt
 * 
 * 特点：
 * - 只约束角度，不约束位置
 * - 驱动相对角速度达到目标值
 * - 有最大扭矩限制（力矩饱和）
 * - 可以单向驱动（bodyA可为空，表示相对世界坐标系）
 * 
 * 应用场景：
 * - 电机驱动的机械装置
 * - 齿轮传动系统
 * - 旋转平台和转盘
 * - 风扇、螺旋桨等旋转部件
 */

#include "solver.h"

/**
 * 电机构造函数
 * @param solver 求解器指针
 * @param bodyA 物体A（驱动端，可为nullptr表示相对世界坐标系）
 * @param bodyB 物体B（被驱动端，必须存在）
 * @param speed 目标角速度（弧度/秒，正值为逆时针）
 * @param maxTorque 最大扭矩限制（防止无限大的力）
 * 
 * 工作原理：
 * 电机会施加扭矩使两物体的相对角速度趋向于目标值speed
 * 扭矩被限制在[-maxTorque, +maxTorque]范围内
 */
Motor::Motor(Solver* solver, Rigid* bodyA, Rigid* bodyB, float speed, float maxTorque)
    : Force(solver, bodyA, bodyB), speed(speed)
{
    // 设置扭矩的上下限（对称限制）
    // 这实现了力矩饱和：当需要的力矩超过maxTorque时，电机会"失速"
    fmax[0] = maxTorque;   // 最大正向扭矩
    fmin[0] = -maxTorque;  // 最大反向扭矩
}

/**
 * 计算电机约束函数
 * @param alpha 稳定化参数（电机约束通常不使用）
 * 
 * 约束方程推导：
 * 目标：使相对角速度 ω_rel = ω_target
 * 
 * 在时间步dt内，期望的角度变化为：
 * Δθ_desired = ω_target · dt
 * 
 * 实际的角度变化为：
 * Δθ_actual = (θA - θA₀) - (θB - θB₀)
 * 
 * 约束函数：
 * C = Δθ_actual - Δθ_desired
 * 
 * 当C=0时，相对角速度等于目标值
 * C>0时，转得太快，需要施加反向扭矩
 * C<0时，转得太慢，需要施加正向扭矩
 */
void Motor::computeConstraint(float alpha)
{
    // 计算物体A相对于初始状态的角度变化
    // 如果bodyA为空（相对世界坐标系），则dAngleA=0
    float dAngleA = (bodyA ? (bodyA->position.z - bodyA->initial.z) : 0.0f);
    
    // 计算物体B相对于初始状态的角度变化
    float dAngleB = bodyB->position.z - bodyB->initial.z;
    
    // 计算相对角度变化 Δθ = ΔθA - ΔθB
    float deltaAngle = dAngleA - dAngleB;

    // 约束函数：实际角度变化 - 期望角度变化
    // C = Δθ - ω·dt
    // 求解器会调整角度使C趋向于0，从而实现目标角速度
    C[0] = deltaAngle - speed * solver->dt;
}

/**
 * 计算约束的雅可比矩阵和海森矩阵
 * @param body 要计算导数的物体（bodyA或bodyB）
 * 
 * 数学推导：
 * 约束函数：C = (θA - θA₀) - (θB - θB₀) - ω·dt
 * 
 * 一阶导数（雅可比矩阵）：
 * ∂C/∂xA = 0, ∂C/∂yA = 0, ∂C/∂θA = +1
 * ∂C/∂xB = 0, ∂C/∂yB = 0, ∂C/∂θB = -1
 * 
 * 二阶导数（海森矩阵）：
 * ∂²C/∂x² = 0（所有项都为0，因为约束是线性的）
 * 
 * 物理意义：
 * - 电机只产生纯扭矩，不产生力
 * - 约束对角度是线性的，所以海森矩阵为零
 * - 这使得电机约束在数值上非常稳定
 */
void Motor::computeDerivatives(Rigid* body)
{
    // 计算指定物体的一阶和二阶导数
    
    // === 物体A的导数 ===
    if (body == bodyA)
    {
        // 雅可比矩阵 J = [∂C/∂x, ∂C/∂y, ∂C/∂θ]
        // 电机只影响角度，不影响位置
        J[0] = { 0.0f, 0.0f, 1.0f };  // ∂C/∂θA = +1
        
        // 海森矩阵 H（3×3，展平为9元素数组）
        // 约束是线性的，所以所有二阶导数都为0
        H[0] = { 0, 0, 0, 0, 0, 0, 0, 0, 0 };
    }
    // === 物体B的导数 ===
    else  // body == bodyB
    {
        // 雅可比矩阵（符号相反）
        // 因为约束是 C = θA - θB - ...
        J[0] = { 0.0f, 0.0f, -1.0f };  // ∂C/∂θB = -1
        
        // 海森矩阵（同样全为0）
        H[0] = { 0, 0, 0, 0, 0, 0, 0, 0, 0 };
    }
}
