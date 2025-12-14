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

#include "solver.h"

// 构造函数：初始化求解器
Solver::Solver()
    : bodies(0), forces(0)
{
    defaultParams();
}

// 析构函数：清理所有资源
Solver::~Solver()
{
    clear();
}

/**
 * 拾取功能：在给定点查找刚体
 * @param at 世界坐标系中的点
 * @param local 输出参数，返回刚体局部坐标系中的点
 * @return 找到的刚体指针，未找到则返回nullptr
 */
Rigid* Solver::pick(float2 at, float2& local)
{
    // 遍历所有刚体，查找包含给定点的刚体
    for (Rigid* body = bodies; body != 0; body = body->next)
    {
        // 将世界坐标转换为刚体局部坐标
        float2x2 Rt = rotation(-body->position.z);  // 逆旋转矩阵
        local = Rt * (at - body->position.xy());    // 平移+旋转变换
        
        // 检查点是否在刚体的AABB包围盒内
        if (local.x >= -body->size.x * 0.5f && local.x <= body->size.x * 0.5f &&
            local.y >= -body->size.y * 0.5f && local.y <= body->size.y * 0.5f)
            return body;
    }
    return 0;
}

/**
 * 清空求解器：删除所有刚体和力
 * 注意：Force和Rigid的析构函数会自动从链表中移除自己
 */
void Solver::clear()
{
    // 删除所有力/约束
    while (forces)
        delete forces;

    // 删除所有刚体
    while (bodies)
        delete bodies;
}

/**
 * 设置默认参数：配置AVBD求解器的关键参数
 */
void Solver::defaultParams()
{
    dt = 1.0f / 60.0f;      // 时间步长：60 FPS
    gravity = -10.0f;       // 重力加速度（负值表示向下）
    iterations = 10;        // 每个时间步的求解迭代次数

    // beta：惩罚参数增长速率（论文建议范围[1, 1000]）
    // 最佳值取决于模拟的长度、质量和约束函数的尺度（即单位）
    // 以及惩罚参数的递增策略
    // 如果值不在合适范围内，复杂场景的收敛速度会变慢
    beta = 100000.0f;

    // alpha：稳定化参数，控制约束误差修正的程度
    // 较高值：更慢、更平滑的误差修正
    // 较低值：更快速、更有活力的响应
    // 根据期望的约束误差响应进行调整
    alpha = 0.99f;

    // gamma：热启动衰减参数，控制惩罚参数和lambda值的衰减
    // 应始终 < 1，以便惩罚值可以减小
    // （除非使用不需要衰减的其他惩罚参数策略）
    gamma = 0.99f;

    // postStabilize：后稳定化开关
    // 应用额外的迭代来修正位置误差
    // 这消除了对alpha参数的需求，使调参更容易
    postStabilize = true;
}

/**
 * 核心函数：推进模拟一个时间步
 * 实现AVBD算法的完整流程
 */
void Solver::step()
{
    // ========== 阶段1：宽相碰撞检测 ==========
    // 使用简单的O(n^2)方法，适用于少量刚体的场景
    // 对于大规模场景，应使用空间分割结构（如BVH、网格等）
    for (Rigid* bodyA = bodies; bodyA != 0; bodyA = bodyA->next)
    {
        for (Rigid* bodyB = bodyA->next; bodyB != 0; bodyB = bodyB->next)
        {
            // 计算两个刚体中心的距离
            float2 dp = bodyA->position.xy() - bodyB->position.xy();
            float r = bodyA->radius + bodyB->radius;
            
            // 如果包围球相交且两刚体之间没有约束，创建碰撞流形
            if (dot(dp, dp) <= r * r && !bodyA->constrainedTo(bodyB))
                new Manifold(this, bodyA, bodyB);
        }
    }

    // ========== 阶段2：初始化和热启动力/约束 ==========
    for (Force* force = forces; force != 0;)
    {
        // 初始化可以包括缓存在时间步内保持不变的任何内容
        if (!force->initialize())
        {
            // 如果force返回false，表示它已失效（如碰撞分离），从求解器中移除
            Force* next = force->next;
            delete force;
            force = next;
        }
        else
        {
            // 对每个约束行进行热启动
            for (int i = 0; i < force->rows(); i++)
            {
                if (postStabilize)
                {
                    // 使用后稳定化时，可以重用上一步的完整lambda值
                    // 只需要减小惩罚参数
                    force->penalty[i] = clamp(force->penalty[i] * gamma, PENALTY_MIN, PENALTY_MAX);
                }
                else
                {
                    // 热启动对偶变量和惩罚参数（公式19）
                    // 惩罚参数安全地限制在最小值和最大值之间
                    force->lambda[i] = force->lambda[i] * alpha * gamma;
                    force->penalty[i] = clamp(force->penalty[i] * gamma, PENALTY_MIN, PENALTY_MAX);
                }

                // 如果不是硬约束（刚度有限），不让惩罚参数超过材料刚度
                force->penalty[i] = min(force->penalty[i], force->stiffness[i]);
            }

            force = force->next;
        }
    }

    // ========== 阶段3：初始化和热启动刚体（即原变量） ==========
    for (Rigid* body = bodies; body != 0; body = body->next)
    {
        // 限制旋转速度，防止数值不稳定
        body->velocity.z = clamp(body->velocity.z, -50.0f, 50.0f);

        // 计算惯性位置（公式2）：无约束情况下的预测位置
        body->inertial = body->position + body->velocity * dt;
        if (body->mass > 0)
            body->inertial += float3{ 0, gravity, 0 } * (dt * dt);

        // 自适应热启动（参见原始VBD论文）
        // 根据外力加速度调整热启动权重
        float3 accel = (body->velocity - body->prevVelocity) / dt;
        float accelExt = accel.y * sign(gravity);  // 提取重力方向的加速度
        float accelWeight = clamp(accelExt / abs(gravity), 0.0f, 1.0f);
        if (!isfinite(accelWeight)) accelWeight = 0.0f;

        // 保存初始位置(x-)并计算热启动位置（参见原始VBD论文）
        body->initial = body->position;
        body->position = body->position + body->velocity * dt + float3{ 0, gravity, 0 } * (accelWeight * dt * dt);
    }

    // ========== 阶段4：主求解循环 ==========
    // 如果使用后稳定化，将使用一次额外的迭代进行稳定化
    int totalIterations = iterations + (postStabilize ? 1 : 0);

    for (int it = 0; it < totalIterations; it++)
    {
        // 如果使用后稳定化，要么完全移除预存在的约束误差，要么完全不移除
        // 正常迭代：alpha=1.0（不修正误差），后稳定化迭代：alpha=0.0（完全修正误差）
        float currentAlpha = alpha;
        if (postStabilize)
            currentAlpha = it < iterations ? 1.0f : 0.0f;

        // ========== 步骤4.1：原变量更新（位置更新） ==========
        for (Rigid* body = bodies; body != 0; body = body->next)
        {
            // 跳过静态/运动学刚体（质量<=0表示无限质量）
            if (body->mass <= 0)
                continue;

            // 初始化线性系统的左侧和右侧（公式5, 6）
            // M是质量矩阵（对角矩阵：[mass, mass, moment]）
            float3x3 M = diagonal(body->mass, body->mass, body->moment);
            float3x3 lhs = M / (dt * dt);  // 左侧：质量项
            float3 rhs = M / (dt * dt) * (body->position - body->inertial);  // 右侧：惯性项

            // 遍历作用在该刚体上的所有力/约束
            for (Force* force = body->forces; force != 0; force = (force->bodyA == body) ? force->nextA : force->nextB)
            {
                // 计算约束值及其导数
                force->computeConstraint(currentAlpha);
                force->computeDerivatives(body);

                for (int i = 0; i < force->rows(); i++)
                {
                    // 如果不是硬约束（刚度有限），lambda使用0
                    float lambda = isinf(force->stiffness[i]) ? force->lambda[i] : 0.0f;

                    // 计算限制后的力大小（第3.2节）
                    // f = clamp(ρC + λ, fmin, fmax)
                    float f = clamp(force->penalty[i] * force->C[i] + lambda, force->fmin[i], force->fmax[i]);

                    // 计算对角集中的几何刚度项（第3.5节）
                    // 这是海森矩阵H的对角近似，用于稳定性
                    float3x3 G = diagonal(length(force->H[i].col(0)), length(force->H[i].col(1)), length(force->H[i].col(2))) * abs(f);

                    // 累积力（公式13）和海森矩阵（公式17）
                    rhs += force->J[i] * f;  // 右侧加上约束力
                    lhs += outer(force->J[i], force->J[i] * force->penalty[i]) + G;  // 左侧加上约束刚度
                }
            }

            // 使用LDL分解求解SPD（对称正定）线性系统并应用更新（公式4）
            // 求解：lhs * Δx = rhs，然后更新位置：x = x - Δx
            body->position -= solve(lhs, rhs);
        }

        // ========== 步骤4.2：对偶变量更新（lambda和惩罚参数更新） ==========
        // 仅在非稳定化迭代中执行（后稳定化情况下）
        // 如果执行多次后稳定化迭代，仍可以进行对偶更新，
        // 但要确保不将稳定化迭代期间的惩罚或lambda更新持久化到下一帧
        if (it < iterations)
        {
            for (Force* force = forces; force != 0; force = force->next)
            {
                // 重新计算约束值（使用更新后的位置）
                force->computeConstraint(currentAlpha);

                for (int i = 0; i < force->rows(); i++)
                {
                    // 如果不是硬约束，lambda使用0
                    float lambda = isinf(force->stiffness[i]) ? force->lambda[i] : 0.0f;

                    // 更新拉格朗日乘子lambda（公式11）
                    // λ = clamp(ρC + λ, fmin, fmax)
                    force->lambda[i] = clamp(force->penalty[i] * force->C[i] + lambda, force->fmin[i], force->fmax[i]);

                    // 如果力超过断裂阈值，禁用该约束（模拟材料断裂）
                    if (fabsf(force->lambda[i]) >= force->fracture[i])
                        force->disable();

                    // 更新惩罚参数（公式16）
                    // 如果在力边界内，增加惩罚参数以加速收敛
                    // ρ = min(ρ + β|C|, min(ρ_max, k))
                    if (force->lambda[i] > force->fmin[i] && force->lambda[i] < force->fmax[i])
                        force->penalty[i] = min(force->penalty[i] + beta * abs(force->C[i]), min(PENALTY_MAX, force->stiffness[i]));
                }
            }
        }

        // ========== 步骤4.3：速度计算 ==========
        // 如果是后稳定化之前的最后一次迭代，计算速度（使用BDF1向后差分）
        if (it == iterations - 1)
        {
            for (Rigid* body = bodies; body != 0; body = body->next)
            {
                body->prevVelocity = body->velocity;  // 保存上一帧速度
                if (body->mass > 0)
                    // 使用一阶向后差分计算速度：v = (x - x_initial) / dt
                    body->velocity = (body->position - body->initial) / dt;
            }
        }
    }
}

/**
 * 绘制函数：可视化所有刚体和力/约束
 */
void Solver::draw()
{
    // 绘制所有刚体
    for (Rigid* body = bodies; body != 0; body = body->next)
        body->draw();
    
    // 绘制所有力/约束（如关节、弹簧、接触点等）
    for (Force* force = forces; force != 0; force = force->next)
        force->draw();
}
