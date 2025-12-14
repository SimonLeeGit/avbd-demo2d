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
 * 碰撞流形（Manifold）模块
 * 处理两个刚体之间的接触约束，包括法向接触力和切向摩擦力
 * 
 * 核心功能：
 * 1. 碰撞检测与接触点生成（最多2个接触点）
 * 2. 接触持久化（Contact Persistence）- 跨帧追踪接触点
 * 3. 摩擦力模拟（库伦摩擦模型）
 * 4. 静摩擦特殊处理（Stick状态）
 * 5. 截断泰勒级数近似（提高性能）
 * 
 * 约束结构：
 * 每个接触点产生2个约束：
 * - 法向约束（Normal）：防止穿透，单向不等式约束 C_n ≥ 0
 * - 切向约束（Tangent）：摩擦力，双向不等式约束 |C_t| ≤ μ|λ_n|
 * 
 * 数学模型：
 * C_n = (pA - pB)·n + margin ≥ 0  （法向距离）
 * C_t = (pA - pB)·t              （切向位移）
 * |f_t| ≤ μ|f_n|                 （库伦摩擦锥）
 * 
 * 关键技术：
 * - 特征对匹配（Feature Pair）：通过边/顶点ID追踪接触点
 * - 静摩擦粘滞：当切向位移很小时保持接触点不变
 * - 碰撞边距（Margin）：提前激活约束，提高稳定性
 * - 预计算雅可比：使用截断泰勒级数避免重复计算
 */

#include "solver.h"

/**
 * 碰撞流形构造函数
 * @param solver 求解器指针
 * @param bodyA 碰撞物体A
 * @param bodyB 碰撞物体B
 * 
 * 初始化约束力的上下界：
 * - 法向力：单向约束 [0, +∞)，只能推开不能拉近
 * - 切向力：双向约束 [-μf_n, +μf_n]，由摩擦系数动态确定
 */
Manifold::Manifold(Solver* solver, Rigid* bodyA, Rigid* bodyB)
    : Force(solver, bodyA, bodyB), numContacts(0)
{
    // 法向约束的力界限（索引0和2对应两个接触点的法向）
    fmax[0] = fmax[2] = 0.0f;        // 法向最大力为0（实际上是单向约束，只能≥0）
    fmin[0] = fmin[2] = -INFINITY;   // 法向最小力为-∞（表示可以施加任意大的推力）
    
    // 注意：切向约束的力界限（索引1和3）会在computeConstraint()中动态更新
    // 因为摩擦力界限依赖于法向力的大小：|f_t| ≤ μ|f_n|
}

/**
 * 初始化碰撞流形
 * 执行碰撞检测并实现接触持久化（Contact Persistence）
 * 
 * @return true 如果存在接触点，false 如果没有碰撞
 * 
 * 接触持久化的重要性：
 * 1. 热启动（Warm Starting）：复用上一帧的拉格朗日乘子λ和惩罚参数
 * 2. 静摩擦稳定性：保持粘滞状态的接触点位置不变
 * 3. 收敛加速：避免约束求解从零开始
 * 
 * 特征对匹配（Feature Pair Matching）：
 * 通过比较接触点的特征ID（边/顶点组合）来识别同一个接触点
 * 这比简单的位置匹配更可靠，因为接触点可能在表面滑动
 */
bool Manifold::initialize()
{
    // === 第1步：计算组合摩擦系数 ===
    // 使用几何平均（而非算术平均）：μ = √(μA · μB)
    // 这样当一个物体无摩擦时（μ=0），组合摩擦也为0
    friction = sqrtf(bodyA->friction * bodyB->friction);

    // === 第2步：保存上一帧的接触状态 ===
    // 这些数据将用于接触持久化
    Contact oldContacts[2] = { contacts[0], contacts[1] };           // 旧接触点（包含特征ID）
    float oldPenalty[4] = { penalty[0], penalty[1], penalty[2], penalty[3] };  // 旧惩罚参数
    float oldLambda[4] = { lambda[0], lambda[1], lambda[2], lambda[3] };       // 旧拉格朗日乘子
    bool oldStick[2] = { contacts[0].stick, contacts[1].stick };     // 旧静摩擦状态
    int oldNumContacts = numContacts;                                // 旧接触点数量

    // === 第3步：执行碰撞检测 ===
    // collide()函数使用SAT和Sutherland-Hodgman算法生成新的接触点
    // 返回值：0（无碰撞）、1（单点接触）或2（双点接触）
    numContacts = collide(bodyA, bodyB, contacts);

    // === 第4步：接触持久化 - 合并新旧接触数据 ===
    // 通过特征对匹配，将上一帧的求解状态传递给新接触点
    for (int i = 0; i < numContacts; i++)
    {
        // 默认初始化为零（冷启动）
        penalty[i * 2 + 0] = penalty[i * 2 + 1] = 0.0f;  // 法向和切向惩罚参数
        lambda[i * 2 + 0] = lambda[i * 2 + 1] = 0.0f;    // 法向和切向拉格朗日乘子

        // 遍历旧接触点，寻找匹配的特征对
        for (int j = 0; j < oldNumContacts; j++)
        {
            // 特征对匹配：比较边/顶点的组合ID
            // feature.value 是一个32位整数，编码了两个物体的接触特征
            if (contacts[i].feature.value == oldContacts[j].feature.value)
            {
                // 找到匹配！复用上一帧的求解状态（热启动）
                penalty[i * 2 + 0] = oldPenalty[j * 2 + 0];  // 法向惩罚参数
                penalty[i * 2 + 1] = oldPenalty[j * 2 + 1];  // 切向惩罚参数
                lambda[i * 2 + 0] = oldLambda[j * 2 + 0];    // 法向λ（接触力）
                lambda[i * 2 + 1] = oldLambda[j * 2 + 1];    // 切向λ（摩擦力）
                contacts[i].stick = oldStick[j];              // 静摩擦状态

                // 静摩擦特殊处理：如果上一帧处于粘滞状态
                // 保持接触点的局部坐标不变，防止

    // === 第5步：预计算约束和导数（截断泰勒级数优化）===
    // 为了提高性能，我们在初始位置 x⁻ 处预计算雅可比矩阵
    // 然后在求解过程中使用一阶泰勒展开近似：C(x) ≈ C(x⁻) + J·Δx
    for (int i = 0; i < numContacts; i++)
    {
        // 构建接触坐标系（Contact Basis）
        // 法向（normal）：指向物体A的方向，垂直于接触面
        // 切向（tangent）：沿着接触面，法向逆时针旋转90°
        float2 normal = contacts[i].normal;
        float2 tangent = { normal.y, -normal.x };  // 2D中的垂直向量
        
        // 接触基矩阵（2x2）：将世界坐标转换到接触坐标系
        // basis = [n_x  n_y ]  第一行：法向
        //         [t_x  t_y ]  第二行：切向
        float2x2 basis = {
            normal.x, normal.y,
            tangent.x, tangent.y
        };

        // 将接触点的局部坐标转换到世界坐标系
        // rAW = R(θA) · rA  （旋转矩阵作用于局部坐标）
        float2 rAW = rotate(bodyA->position.z, contacts[i].rA);
        float2 rBW = rotate(bodyB->position.z, contacts[i].rB);

        // === 预计算雅可比矩阵（一阶导数）===
        // 雅可比矩阵 J = ∂C/∂q，其中 q = [x, y, θ]
        // 
        // 法向约束的雅可比：
        // J_An = [n_x, n_y, rA × n]  （物体A）
        // J_Bn = [-n_x, -n_y, -rB × n]  （物体B，符号相反）
        contacts[i].JAn = { basis[0][0], basis[0][1], cross(rAW, normal) };
        contacts[i].JBn = { -basis[0][0], -basis[0][1], -cross(rBW, normal) };
        
        // 切向约束的雅可比：
        // J_At = [t_x, t_y, rA × t]  （物体A）
        // J_Bt = [-t_x, -t_y, -rB × t]  （物体B）
        contacts[i].JAt = { basis[1][0], basis[1][1], cross(rAW, tangent) };
        contacts[i].JBt = { -basis[1][0], -basis[1][1], -cross(rBW, tangent) };

        // === 预计算约束函数在初始位置的值 C(x⁻) ===
        // C0 = basis · (pA - pB) + [margin, 0]
        // C0.x：法向距离（加上碰撞边距）
        // C0.y：切向位移（初始为0）
        // 
        // 碰撞边距（COLLISION_MARGIN）的作用：
        // - 提前激活约束，在物体真正接触前就开始施加力
        // - 防止深度穿透
        // - 提高数值稳定性
        contacts[i].C0 = basis * (bodyA->position.xy() + rAW - bodyB->position.xy() - rBW) + float2{ COLLISION_MARGIN, 0 };
        
        // 注意：我们丢弃了二阶项（海森矩阵），因为对于接触约束来说
        // 二阶项的影响很小，而计算成本很高
        // 这是论文第4节中提到的截断泰勒级数近似
    }

    // 返回是否存在接触点
    return numContacts > 0;
}

/**
 * 计算约束函数值
 * @param alpha Baumgarte稳定化参数（0到1之间）
 * 
 * 使用截断泰勒级数近似约束函数：
 * C(x) ≈ C(x⁻)·(1-α) + J·Δx
 * 
 * 其中：
 * - C(x⁻)：初始位置的约束值（预计算）
 * - J：雅可比矩阵（预计算）
 * - Δx = x - x⁻：位置变化量
 * - α：稳定化参数，用于逐渐消除初始穿透
 * 
 * 这个近似的优点：
 * 1. 避免每次迭代重新计算旋转和叉乘
 * 2. 对于小位移非常精确
 * 3. 大幅提高性能（约2-3倍加速）
 */
void Manifold::computeConstraint(float alpha)
{
    for (int i = 0; i < numContacts; i++)
    {
        // === 计算位置变化量 Δx ===
        // dpA = xA - xA⁻  （物体A从初始位置到当前位置的变化）
        // dpB = xB - xB⁻  （物体B从初始位置到当前位置的变化）
        float3 dpA = bodyA->position - bodyA->initial;
        float3 dpB = bodyB->position - bodyB->initial;
        
        // === 泰勒级数近似约束函数 ===
        // 法向约束：C_n(x) ≈ C0_n·(1-α) + J_An·dpA + J_Bn·dpB
        // - C0.x * (1-α)：初始穿透深度，乘以(1-α)实现Baumgarte稳定化
        // - J·dp：位置变化导致的约束变化（一阶项）
        C[i * 2 + 0] = contacts[i].C0.x * (1 - alpha) + dot(contacts[i].JAn, dpA) + dot(contacts[i].JBn, dpB);
        
        // 切向约束：C_t(x) ≈ C0_t·(1-α) + J_At·dpA + J_Bt·dpB
        // - C0.y：初始切向位移（通常为0）
        // - J·dp：切向滑动距离
        C[i * 2 + 1] = contacts[i].C0.y * (1 - alpha) + dot(contacts[i].JAt, dpA) + dot(contacts[i].JBt, dpB);

        // === 动态更新摩擦力界限（库伦摩擦锥）===
        // 摩擦力必须满足：|f_t| ≤ μ·|f_n|
        // 其中 f_n = λ_n（法向拉格朗日乘子）
        float frictionBound = abs(lambda[i * 2 + 0]) * friction;
        fmax[i * 2 + 1] = frictionBound;   // 切向力上界：+μ|λ_n|
        fmin[i * 2 + 1] = -frictionBound;  // 切向力下界：-μ|λ_n|
        
        // 注意：这个界限会在每次迭代中更新，因为法向力λ_n在变化
        // 这实现了非线性的库伦摩擦模型

        // === 检测静摩擦状态（Stick Detection）===
        // 如果同时满足以下条件，认为接触点处于静摩擦（粘滞）状态：
        // 1. 摩擦力未达到最大值：|λ_t| < μ|λ_n|（在摩擦锥内部）
        // 2. 切向位移很小：|C0.y| < STICK_THRESH（几乎没有滑动）
        // 
        // 静摩擦状态的意义：
        // - 下一帧会保持接触点的局部坐标不变（见initialize()）
        // - 防止静止物体因数值误差而缓慢滑动
        // - 提高堆叠场景的稳定性
        contacts[i].stick = abs(lambda[i * 2 + 1]) < frictionBound && abs(contacts[i].C0.y) < STICK_THRESH;
    }
}

/**
 * 计算约束的雅可比矩阵
 * @param body 要计算导数的物体（bodyA或bodyB）
 * 
 * 由于使用了截断泰勒级数近似，雅可比矩阵已经在initialize()中预计算
 * 这里只需要将预计算的结果复制到输出数组J中
 * 
 * 雅可比矩阵的结构：
 * J = [∂C/∂x, ∂C/∂y, ∂C/∂θ]  （3维向量）
 * 
 * 对于每个接触点有2个约束（法向+切向），所以有2个雅可比向量
 * 
 * 性能优势：
 * - 避免每次迭代重新计算旋转和叉乘
 * - 对于接触约束，这个近似非常精确
 * - 是AVBD相比传统方法的关键优化之一
 */
void Manifold::computeDerivatives(Rigid* body)
{
    // 直接使用预计算的雅可比矩阵（在initialize()中计算）
    for (int i = 0; i < numContacts; i++)
    {
        if (body == bodyA)
        {
            // 物体A的雅可比矩阵
            J[i * 2 + 0] = contacts[i].JAn;  // 法向约束的雅可比
            J[i * 2 + 1] = contacts[i].JAt;  // 切向约束的雅可比
        }
        else  // body == bodyB
        {
            // 物体B的雅可比矩阵（符号相反）
            J[i * 2 + 0] = contacts[i].JBn;  // 法向约束的雅可比
            J[i * 2 + 1] = contacts[i].JBt;  // 切向约束的雅可比
        }
    }
    
    // 注意：我们不计算海森矩阵（二阶导数）
    // 对于接触约束，二阶项的影响很小，可以忽略
    // 这是论文中提到的截断泰勒级数近似的关键
}

/**
 * 可视化接触点（调试用）
 * 在物体A和物体B上绘制红色的接触点
 * 
 * 可视化信息：
 * - 红色点：接触点的世界坐标位置
 * - 每个接触会绘制2个点（物体A和物体B各一个）
 * - 如果两个点重合，说明接触精确
 * - 如果两个点分离，说明存在穿透或间隙
 */
void Manifold::draw() const
{
    // 如果禁用了接触点显示，直接返回
    if (!SHOW_CONTACTS)
        return;

    // 绘制所有接触点
    for (int i = 0; i < numContacts; i++)
    {
        // 将局部坐标转换到世界坐标
        // v0：物体A上的接触点（世界坐标）
        // v1：物体B上的接触点（世界坐标）
        float2 v0 = transform(bodyA->position, contacts[i].rA);
        float2 v1 = transform(bodyB->position, contacts[i].rB);

        // 使用红色绘制接触点
        glColor3f(0.75f, 0.0f, 0.0f);
        glBegin(GL_POINTS);
        glVertex2f(v0.x, v0.y);  // 物体A上的点
        glVertex2f(v1.x, v1.y);  // 物体B上的点
        glEnd();
        
        // 调试技巧：
        // - 如果看到两个点重合，说明接触求解正确
        // - 如果看到两个点分离，说明存在穿透（需要调整参数）
        // - 观察点的移动可以判断是滑动摩擦还是静摩擦
    }
}
