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
 * 场景配置文件
 * 定义了19个不同的物理演示场景，展示AVBD求解器的各种能力
 * 包括：摩擦、堆叠、绳索、弹簧、软体、关节、电机、断裂等物理效果
 */

#pragma once

#include "maths.h"
#include "solver.h"

/**
 * 场景0：空场景
 * 清空所有刚体和约束，用于重置模拟
 */
static void sceneEmpty(Solver* solver)
{
    solver->clear();
}

/**
 * 场景1：地面
 * 创建一个静态地面平台
 * 参数：尺寸(100x1), 质量(0=静态), 摩擦系数(0.5), 位置(0,0,0), 速度(0,0,0)
 */
static void sceneGround(Solver* solver)
{
    solver->clear();
    new Rigid(solver, { 100, 1 }, 0.0f, 0.5f, { 0, 0, 0 }, { 0, 0, 0 });
}

/**
 * 场景2：动摩擦演示
 * 创建11个具有不同摩擦系数的方块，初始速度相同
 * 摩擦系数从5.0递减到0.0，观察滑动距离的差异
 * 演示动摩擦力对运动的影响
 */
static void sceneDynamicFriction(Solver* solver)
{
    solver->clear();
    // 创建地面
    new Rigid(solver, { 100, 1 }, 0.0f, 0.5f, { 0, 0, 0 }, { 0, 0, 0 });
    // 创建11个方块，摩擦系数从5.0到0.0，初始速度10.0
    for (int x = 0; x <= 10; x++)
        new Rigid(solver, { 1, 0.5f }, 1.0f, 5.0f - (x / 10.0f * 5.0f), { -30.0f + x * 2.0f, 0.75f, 0 }, { 10.0f, 0, 0 });
}

/**
 * 场景3：静摩擦演示
 * 创建一个倾斜30度的斜面，上面放置11个方块
 * 演示静摩擦力如何防止物体在斜面上滑动
 * 当重力分量超过最大静摩擦力时，物体开始滑动
 */
static void sceneStaticFriction(Solver* solver)
{
    solver->clear();
    // 创建倾斜30度的地面（π/6 = 30度）
    new Rigid(solver, { 100, 1 }, 0.0f, 1.0f, { 0, 0, 3.14159f / 6.0f });
    // 在斜面上堆叠11个方块
    for (int y = 0; y <= 10; y++)
        new Rigid(solver, { 5, 0.5f }, 1.0f, 1.0f, { 0.0f, y * 1.0f + 1.0f, 3.14159f / 6.0f });
}

/**
 * 场景4：金字塔堆叠
 * 创建一个20层的金字塔结构，共210个方块
 * 演示大规模接触约束的稳定性和求解效率
 * 测试堆叠稳定性和碰撞检测性能
 */
static void scenePyramid(Solver* solver)
{
    const int SIZE = 20;  // 金字塔底层方块数量
    solver->clear();
    // 创建地面
    new Rigid(solver, { 100, 0.5f }, 0.0f, 0.5f, { 0.0f, -2.0f, 0.0f });
    // 逐层创建金字塔，每层比下层少一个方块
    for (int y = 0; y < SIZE; y++)
        for (int x = 0; x < SIZE - y; x++)
            new Rigid(solver, { 1, 0.5f }, 1.0f, 0.5f, { x * 1.1f + y * 0.5f - SIZE / 2.0f, y * 0.85f, 0.0f });
}

/**
 * 场景6：绳索模拟
 * 创建一条由20个方块通过关节连接的绳索
 * 左端固定，右端自由，允许旋转（角度约束为0）
 * 演示铰接约束和绳索的柔性行为
 */
static void sceneRope(Solver* solver)
{
    solver->clear();
    Rigid* prev = 0;
    for (int i = 0; i < 20; i++)
    {
        // 第一个方块固定（质量=0），其余可移动（质量=1）
        Rigid* curr = new Rigid(solver, { 1, 0.5f }, i == 0 ? 0.0f : 1.0f, 0.5f, { (float)i, 10.0f, 0.0f });
        if (prev)
            // 创建关节约束：限制xy位置，但允许旋转（z约束为0）
            new Joint(solver, prev, curr, { 0.5f, 0 }, { -0.5f, 0 }, { INFINITY, INFINITY, 0.0f });
        prev = curr;
    }
}

/**
 * 场景7：重物绳索
 * 类似普通绳索，但末端连接一个巨大的重物（30x30）
 * 演示绳索在大质量比情况下的稳定性
 * 测试约束求解器处理极端质量差异的能力
 */
static void sceneHeavyRope(Solver* solver)
{
    const int N = 20;        // 绳索节点数量
    const float SIZE = 30;   // 末端重物尺寸
    solver->clear();
    Rigid* prev = 0;
    for (int i = 0; i < N; i++)
    {
        // 最后一个是巨大的重物，其余是小方块
        Rigid* curr = new Rigid(solver, i == N - 1 ? float2 { SIZE, SIZE } : float2 { 1, 0.5f }, i == 0 ? 0.0f : 1.0f, 0.5f, { (float)i + (i == N - 1 ? SIZE / 2 : 0), 10.0f, 0.0f});
        if (prev)
            new Joint(solver, prev, curr, { 0.5f, 0 }, i == N - 1 ? float2{ -SIZE / 2, 0 } : float2 { -0.5f, 0 }, { INFINITY, INFINITY, 0.0f });
        prev = curr;
    }
}

/**
 * 场景8：垂直悬挂绳索
 * 创建一条垂直悬挂的绳索，由50个节点组成
 * 顶端固定，底端连接一个10x10的重物
 * 演示长绳索的摇摆和弹性行为
 */
static void sceneHangingRope(Solver* solver)
{
    const int N = 50;        // 绳索节点数量
    const float SIZE = 10;   // 底端重物尺寸
    solver->clear();
    Rigid* prev = 0;
    for (int i = 0; i < N; i++)
    {
        // 最后一个是大方块，其余是细长的小方块
        Rigid* curr = new Rigid(solver, i == N - 1 ? float2{ SIZE, SIZE } : float2{ 0.5f, 1.0f }, i == 0 ? 0.0f : 1.0f, 0.5f, { 0.0f, 10.0f - ((float)i + (i == N - 1 ? SIZE / 2 : 0)), 0.0f });
        if (prev)
            // 垂直方向连接
            new Joint(solver, prev, curr, { 0, -0.5f }, i == N - 1 ? float2{ 0, SIZE / 2} : float2{ 0, 0.5f }, { INFINITY, INFINITY, 0.0f });
        prev = curr;
    }
}

/**
 * 场景9：弹簧演示
 * 创建一个固定锤点和一个通过弹簧连接的方块
 * 弹簧刚度100.0，静止长度4.0
 * 演示弹簧的振荡和能量耗散
 */
static void sceneSpring(Solver* solver)
{
    solver->clear();
    // 创建固定锤点
    Rigid* anchor = new Rigid(solver, { 1, 1 }, 0.0f, 0.5f, { 0.0f, 0.0f, 0.0f });
    // 创建悬挂的方块
    Rigid* block = new Rigid(solver, { 4, 4 }, 1.0f, 0.5f, { 0.0f, -8.0f, 0.0f });
    // 创建弹簧：刚度100.0，静止长度4.0
    new Spring(solver, anchor, block, { 0, 0 }, { 0, 0 }, 100.0f, 4.0f);
}

/**
 * 场景10：弹簧刚度比测试
 * 创建8个方块的链条，两端固定
 * 交替使用软弹簧（1000）和硬弹簧（1000000）
 * 演示求解器处理巨大刚度差异的能力（1000倍差异）
 */
static void sceneSpringsRatio(Solver* solver)
{
    const int N = 8;  // 方块数量
    solver->clear();
    Rigid* prev = 0;
    for (int i = 0; i < N; i++)
    {
        // 两端固定，中间可移动
        Rigid* curr = new Rigid(solver, { 1, 0.5f }, i == 0 || i == N - 1 ? 0.0f : 1.0f, 0.5f, { (float)i * 4, 10.0f, 0.0f });
        if (prev)
            // 偶数索引使用软弹簧，奇数索引使用硬弹簧
            new Spring(solver, prev, curr, { 0.5f, 0 }, { -0.5f, 0 }, i % 2 == 0 ? 1000.0f : 1000000.0f, 0.1f);
        prev = curr;
    }
}

/**
 * 场景11：垂直堆叠
 * 创建20个相同尺寸的方块垂直堆叠
 * 演示垂直堆叠的稳定性和平衡
 * 测试多层接触约束的求解
 */
static void sceneStack(Solver* solver)
{
    solver->clear();
    // 创建地面
    new Rigid(solver, { 100, 1 }, 0.0f, 0.5f, { 0, 0, 0 });
    // 堆叠20个方块
    for (int i = 0; i < 20; i++)
        new Rigid(solver, { 1, 1 }, 1.0f, 0.5f, { 0, i * 2.0f + 1.0f, 0 });
}

/**
 * 场景12：尺寸比例堆叠
 * 创建6个不同尺寸的方块堆叠，尺寸按二倍递增（1, 2, 4, 8, 16, 32）
 * 演示求解器处理巨大尺寸差异的能力（32倍差异）
 * 测试不同质量和惯性矩的稳定性
 */
static void sceneStackRatio(Solver* solver)
{
    solver->clear();
    // 创建地面
    new Rigid(solver, { 100, 1 }, 0.0f, 0.5f, { 0, 0, 0 });
    // 创建6个尺寸递增的方块，每个是上一个的两個
    for (int i = 0, y = 1, s = 1; i < 6; i++)
    {
        new Rigid(solver, { (float)s, (float)s }, 1.0f, 0.5f, { 0, (float)y, 0 });
        y += s * 3 / 2;  // 调整高度
        s *= 2;          // 尺寸翻倍
    }
}

/**
 * 场景13：刚性杆
 * 类似绳索，但所有关节都是完全刚性的（包括角度）
 * 关节约束为{INFINITY, INFINITY, INFINITY}，完全锁定相对位置和角度
 * 演示刚性连接的行为，整个结构像一根硬杆
 */
static void sceneRod(Solver* solver)
{
    solver->clear();
    Rigid* prev = 0;
    for (int i = 0; i < 20; i++)
    {
        Rigid* curr = new Rigid(solver, { 1, 0.5f }, i == 0 ? 0.0f : 1.0f, 0.5f, { (float)i, 10.0f, 0.0f });
        if (prev)
            // 刚性关节：完全锁定xy位置和角度
            new Joint(solver, prev, curr, { 0.5f, 0 }, { -0.5f, 0 }, { INFINITY, INFINITY, INFINITY });
        prev = curr;
    }
}

/**
 * 场景14：软体模拟
 * 创建2个15x5的方块网格，通过柔性关节连接
 * 线性刚度1000，角度刚度100，模拟变形的软体
 * 忽略对角相邻方块的碰撞，防止内部碰撞
 * 演示基于刚体的软体模拟方法
 */
static void sceneSoftBody(Solver* solver)
{
    solver->clear();
    // 创建地面
    new Rigid(solver, { 100, 0.5f }, 0.0f, 0.5f, { 0.0f, 0.0f });

    const float Klin = 1000.0f;  // 线性约束刚度
    const float Kang = 100.0f;   // 角度约束刚度
    const int W = 15, H = 5;     // 网格宽度和高度
    const int N = 2;             // 软体数量
    
    for (int i = 0; i < N; i++)
    {
        // 创建方块网格
        Rigid* grid[W][H];
        for (int x = 0; x < W; x++)
            for (int y = 0; y < H; y++)
                grid[x][y] = new Rigid(solver, { 1, 1 }, 1.0f, 0.5f, { (float)x, (float)y + H * i * 2.0f + 5.0f, 0.0f });

        // 水平方向连接
        for (int x = 1; x < W; x++)
            for (int y = 0; y < H; y++)
                new Joint(solver, grid[x - 1][y], grid[x][y], { 0.5f, 0 }, { -0.5f, 0 }, { Klin, Klin, Kang });

        // 垂直方向连接
        for (int x = 0; x < W; x++)
            for (int y = 1; y < H; y++)
                new Joint(solver, grid[x][y - 1], grid[x][y], { 0, 0.5f }, { 0, -0.5f }, { Klin, Klin, Kang });

        // 忽略对角相邻方块的碰撞，防止内部碰撞检测
        for (int x = 1; x < W; x++)
        {
            for (int y = 1; y < H; y++)
            {
                new IgnoreCollision(solver, grid[x - 1][y - 1], grid[x][y]);
                new IgnoreCollision(solver, grid[x][y - 1], grid[x - 1][y]);
            }
        }
    }
}

/**
 * 场景15：关节网格（布料模拟）
 * 创建一个25x25的大型方块网格，通过关节连接
 * 顶部两角固定，其余可移动，模拟悬挂的布料
 * 共625个刚体和超过1000个约束，测试大规模场景性能
 * 演示基于刚体的布料模拟方法
 */
static void sceneJointGrid(Solver* solver)
{
    solver->clear();

    const int W = 25, H = 25;  // 网格尺寸
    const int N = 2;           // 未使用的参数

    // 创建方块网格
    Rigid* grid[W][H];
    for (int x = 0; x < W; x++)
        for (int y = 0; y < H; y++)
            // 顶部两角固定（质量=0），其余可移动
            grid[x][y] = new Rigid(solver, { 1, 1 }, y == H - 1 && (x == 0 || x == W - 1) ? 0.0f : 1.0f, 0.5f, { (float)x, (float)y, 0.0f });

    // 水平方向连接
    for (int x = 1; x < W; x++)
        for (int y = 0; y < H; y++)
            new Joint(solver, grid[x - 1][y], grid[x][y], { 0.5f, 0 }, { -0.5f, 0 });

    // 垂直方向连接
    for (int x = 0; x < W; x++)
        for (int y = 1; y < H; y++)
            new Joint(solver, grid[x][y - 1], grid[x][y], { 0, 0.5f }, { 0, -0.5f });

    // 忽略对角相邻方块的碰撞
    for (int x = 1; x < W; x++)
    {
        for (int y = 1; y < H; y++)
        {
            new IgnoreCollision(solver, grid[x - 1][y - 1], grid[x][y]);
            new IgnoreCollision(solver, grid[x][y - 1], grid[x - 1][y]);
        }
    }
}

/**
 * 场景16：网捕物体
 * 创建一个水平悬挂的网（40个节点，两端固定）
 * 在网上方投放50个小方块，模拟网捕捉物体的场景
 * 演示网的弹性变形和承载能力
 */
static void sceneNet(Solver* solver)
{
    const int N = 40;  // 网的节点数量

    solver->clear();
    // 创建地面
    new Rigid(solver, { 100, 0.5f }, 0.0f, 0.5f, { 0.0f, 0.0f });

    // 创建水平网，两端固定
    Rigid* prev = 0;
    for (int i = 0; i < N; i++)
    {
        Rigid* curr = new Rigid(solver, { 1, 0.5f }, i == 0 || i == N - 1 ? 0.0f : 1.0f, 0.5f, { (float)i - N / 2.0f, 10.0f, 0.0f });
        if (prev)
            new Joint(solver, prev, curr, { 0.5f, 0 }, { -0.5f, 0 }, { INFINITY, INFINITY, 0.0f });
        prev = curr;
    }

    // 在网上方创建50个小方块（10x5网格）
    for (int x = 0; x < N / 4; x++)
        for (int y = 0; y < N / 8; y++)
            new Rigid(solver, { 1, 1 }, 1.0f, 0.5f, { (float)x - N / 8.0f, (float)y + 15.0f, 0.0f });
}

/**
 * 场景17：电机驱动
 * 创建一个由电机驱动的旋转杆
 * 电机目标角速度20.0，最大力矩50.0
 * 演示电机约束的实现，可用于机器人关节等场景
 */
static void sceneMotor(Solver* solver)
{
    solver->clear();
    // 创建地面
    new Rigid(solver, { 100, 0.5f }, 0.0f, 0.5f, { 0.0f, -10.0f });

    // 创建旋转杆
    Rigid* a0 = new Rigid(solver, { 5, 0.5f }, 1.0f, 0.5f, { 0.0f, 0.0f, 0.0f });
    // 创建关节：锁定xy位置，允许旋转
    new Joint(solver, 0, a0, { 0, 0 }, { 0, 0 }, { INFINITY, INFINITY, 0.0f });
    // 创建电机：目标角速度20.0，最大力矩50.0
    new Motor(solver, 0, a0, 20.0f, 50.0f);
}

/**
 * 场景18：断裂模拟
 * 创建一座由刚性关节连接的桥，关节断裂阈值为500.0
 * 两端有支柱支撑，上方有15个重物落下
 * 当约束力超过阈值时，关节断裂，模拟材料破坏
 * 演示断裂力学的实现
 */
static void sceneFracture(Solver* solver)
{
    const int N = 10;  // 桥的节点数量
    const int M = 15;  // 落下的重物数量

    solver->clear();
    // 创建地面
    new Rigid(solver, { 100, 0.5f }, 0.0f, 0.5f, { 0.0f, 0.0f });

    // 创建桥，由刚性关节连接，但有断裂阈值
    Rigid* prev = 0;
    for (int i = 0; i <= N; i++)
    {
        Rigid* curr = new Rigid(solver, { 1, 0.5f }, 1.0f, 0.5f, { (float)i - N / 2.0f, 6.0f, 0.0f });
        if (prev)
            // 刚性关节，但断裂阈值为500.0
            new Joint(solver, prev, curr, { 0.5f, 0 }, { -0.5f, 0 }, { INFINITY, INFINITY, INFINITY }, 500.0f);
        prev = curr;
    }

    // 创建两个支柱
    new Rigid(solver, { 1, 5 }, 1.0f, 0.5f, { -N / 2.0f, 2.5f, 0 });
    new Rigid(solver, { 1, 5 }, 1.0f, 0.5f, { N / 2.0f, 2.5f, 0 });

    // 创建落下的重物
    for (int i = 0; i < M; i++)
        new Rigid(solver, { 2, 1 }, 1.0f, 0.5f, { 0, i * 2.0f + 8.0f, 0 });
}

/**
 * 场景5：纸牌屋
 * 创建一个由纸牌搭建的金字塔结构（5层）
 * 纸牌非常薄（0.002）且倾斜放置（±25度），模拟不稳定结构
 * 演示求解器处理极薄物体和复杂平衡的能力
 * 这是一个高难度的稳定性测试场景
 */
static void sceneCards(Solver* solver)
{
    solver->clear();
    // 创建地面，较高摩擦系数
    new Rigid(solver, { 80.0f, 4.0f }, 0.0f, 0.7f, { 0.0f, -2.0f, 0.0f });

    float cardHeight = 0.2f * 2.0f;      // 纸牌高度
    float cardThickness = 0.001f * 2.0f; // 纸牌厚度（非常薄）

    float angle0 = 25.0f * 3.14159f / 180.0f;   // 右倾斜25度
    float angle1 = -25.0f * 3.14159f / 180.0f;  // 左倾斜25度
    float angle2 = 0.5f * 3.14159f;             // 水平放置90度

    int Nb = 5;      // 当前层的纸牌屋数量
    float z0 = 0.0f; // 当前层的起始位置
    float y = cardHeight * 0.5f - 0.02f; // 当前层的高度
    
    // 逐层构建纸牌屋，每层比上一层少一个
    while (Nb)
    {
        float z = z0;
        for (int i = 0; i < Nb; i++)
        {
            // 除了最后一个，每个纸牌屋顶部放一张水平纸牌
            if (i != Nb - 1)
            {
                new Rigid(solver, { cardThickness, cardHeight }, 1.0f, 0.7f, { z + 0.25f, y + cardHeight * 0.5f - 0.02f, angle2 });
            }

            // 左侧倾斜纸牌
            new Rigid(solver, { cardThickness, cardHeight }, 1.0f, 0.7f, { z, y, angle1 });
            z += 0.175f;

            // 右侧倾斜纸牌
            new Rigid(solver, { cardThickness, cardHeight }, 1.0f, 0.7f, { z, y, angle0 });
            z += 0.175f;
        }
        y += cardHeight - 0.04f;  // 下一层高度
        z0 += 0.175f;             // 下一层偏移
        Nb--;                     // 下一层纸牌屋数量减1
    }
}


/**
 * 场景函数指针数组
 * 包含所有19个演示场景的初始化函数
 */
static void (*scenes[])(Solver*) =
{
    sceneEmpty,            // 0: 空场景
    sceneGround,           // 1: 地面
    sceneDynamicFriction,  // 2: 动摩擦
    sceneStaticFriction,   // 3: 静摩擦
    scenePyramid,          // 4: 金字塔
    sceneCards,            // 5: 纸牌屋
    sceneRope,             // 6: 绳索
    sceneHeavyRope,        // 7: 重物绳索
    sceneHangingRope,      // 8: 垂直绳索
    sceneSpring,           // 9: 弹簧
    sceneSpringsRatio,     // 10: 弹簧刚度比
    sceneStack,            // 11: 垂直堆叠
    sceneStackRatio,       // 12: 尺寸比例堆叠
    sceneRod,              // 13: 刚性杆
    sceneSoftBody,         // 14: 软体
    sceneJointGrid,        // 15: 关节网格（布料）
    sceneNet,              // 16: 网捕物体
    sceneMotor,            // 17: 电机驱动
    sceneFracture          // 18: 断裂模拟
};

/**
 * 场景名称数组
 * 用于UI显示的场景名称
 */
static const char* sceneNames[] = {
    "Empty",             // 空场景
    "Ground",            // 地面
    "Dynamic Friction",  // 动摩擦
    "Static Friction",   // 静摩擦
    "Pyramid",           // 金字塔
    "Cards",             // 纸牌屋
    "Rope",              // 绳索
    "Heavy Rope",        // 重物绳索
    "Hanging Rope",      // 垂直绳索
    "Spring",            // 弹簧
    "Spring Ratio",      // 弹簧刚度比
    "Stack",             // 垂直堆叠
    "Stack Ratio",       // 尺寸比例堆叠
    "Rod",               // 刚性杆
    "Soft Body",         // 软体
    "Joint Grid",        // 关节网格
    "Net",               // 网捕物体
    "Motor",             // 电机驱动
    "Fracture"           // 断裂模拟
};

// 场景总数
static const int sceneCount = 19;
