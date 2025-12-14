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

#pragma once

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#endif

#ifdef TARGET_OS_MAC
#include <OpenGL/GL.h>
#else
#include <GL/gl.h>
#endif

#include "maths.h"

#define MAX_ROWS 4                    // 单个约束可以拥有的最大行数
#define PENALTY_MIN 1.0f              // 最小惩罚参数
#define PENALTY_MAX 1000000000.0f     // 最大惩罚参数
#define COLLISION_MARGIN 0.0005f      // 碰撞检测边界，避免接触点闪烁
#define STICK_THRESH 0.01f            // 粘滞接触的位置阈值（即静摩擦）
#define SHOW_CONTACTS true            // 是否在调试绘制中显示接触点

// 前向声明
struct Rigid;
struct Force;
struct Manifold;
struct Solver;

/**
 * 刚体结构
 * 保存AVBD算法所需的单个刚体的所有状态信息
 */
struct Rigid
{
    Solver* solver;          // 指向该刚体所属的求解器
    Force* forces;           // 作用在该刚体上的力的链表
    Rigid* next;             // 求解器链表中的下一个刚体
    float3 position;         // 当前位置(x, y, 角度)
    float3 initial;          // 时间步开始时的初始位置
    float3 inertial;         // 惯性位置，用于稳定化
    float3 velocity;         // 当前速度(vx, vy, 角速度)
    float3 prevVelocity;     // 上一帧的速度
    float2 size;             // 刚体尺寸：宽度、高度
    float mass;              // 刚体质量
    float moment;            // 转动惯量
    float friction;          // 摩擦系数
    float radius;            // 用于粗略碰撞检测的包围半径

    // 构造函数：创建具有给定属性的刚体
    Rigid(Solver* solver, float2 size, float density, float friction, float3 position, float3 velocity = float3{ 0, 0, 0 });
    // 析构函数：清理刚体
    ~Rigid();

    // 检查该刚体是否与另一个刚体存在约束
    bool constrainedTo(Rigid* other) const;
    // 绘制刚体用于可视化
    void draw();
};

/**
 * 力/约束基类
 * 保存所有用户定义和派生的约束参数，并为所有力提供统一接口
 */
struct Force
{
    Solver* solver;              // 指向求解器的指针
    Rigid* bodyA;                // 约束涉及的第一个刚体
    Rigid* bodyB;                // 约束涉及的第二个刚体
    Force* nextA;                // bodyA力链表中的下一个力
    Force* nextB;                // bodyB力链表中的下一个力
    Force* next;                 // 求解器力链表中的下一个力

    float3 J[MAX_ROWS];          // 雅可比矩阵行
    float3x3 H[MAX_ROWS];        // 海森矩阵，用于二阶导数
    float C[MAX_ROWS];           // 约束值
    float fmin[MAX_ROWS];        // 最小约束力
    float fmax[MAX_ROWS];        // 最大约束力
    float stiffness[MAX_ROWS];   // 每个约束行的刚度参数
    float fracture[MAX_ROWS];    // 每个约束行的断裂阈值
    float penalty[MAX_ROWS];     // 每个约束行的惩罚参数
    float lambda[MAX_ROWS];      // 拉格朗日乘子

    // 构造函数：在两个刚体之间创建力/约束
    Force(Solver* solver, Rigid* bodyA, Rigid* bodyB);
    // 虚析构函数
    virtual ~Force();

    // 禁用该力/约束
    void disable();

    // 获取约束行数
    virtual int rows() const = 0;
    // 初始化约束
    virtual bool initialize() = 0;
    // 计算约束值，使用稳定化参数alpha
    virtual void computeConstraint(float alpha) = 0;
    // 计算给定刚体的约束导数
    virtual void computeDerivatives(Rigid* body) = 0;
    // 绘制约束用于可视化
    virtual void draw() const {}
};

/**
 * 关节约束
 * 两个刚体之间的旋转关节+角度约束，支持可选的断裂功能
 */
struct Joint : Force
{
    float2 rA, rB;           // bodyA和bodyB上的局部附着点
    float3 C0;               // 初始约束值
    float torqueArm;         // 角度约束的力臂长度
    float restAngle;         // 关节的静止角度

    // 构造函数：创建具有可选刚度和断裂参数的关节
    Joint(Solver* solver, Rigid* bodyA, Rigid* bodyB, float2 rA, float2 rB, float3 stiffness = float3{ INFINITY, INFINITY, INFINITY },
        float fracture = INFINITY);

    // 关节有3个约束行：2个位置约束，1个角度约束
    int rows() const override { return 3; }

    bool initialize() override;
    void computeConstraint(float alpha) override;
    void computeDerivatives(Rigid* body) override;
    void draw() const override;
};

/**
 * 弹簧力
 * 两个刚体之间的标准弹簧力
 */
struct Spring : Force
{
    float2 rA, rB;           // bodyA和bodyB上的局部附着点
    float rest;              // 弹簧的静止长度

    // 构造函数：创建具有给定刚度和静止长度的弹簧
    Spring(Solver* solver, Rigid* bodyA, Rigid* bodyB, float2 rA, float2 rB, float stiffness, float rest = -1);

    // 弹簧有1个约束行
    int rows() const override { return 1; }

    bool initialize() override { return true; }
    void computeConstraint(float alpha) override;
    void computeDerivatives(Rigid* body) override;
    void draw() const override;
};

/**
 * 忽略碰撞
 * 没有物理效果的力，用于忽略两个刚体之间的碰撞
 */
struct IgnoreCollision : Force
{
    // 构造函数：标记两个刚体忽略碰撞
    IgnoreCollision(Solver* solver, Rigid* bodyA, Rigid* bodyB)
        : Force(solver, bodyA, bodyB) {}

    // 无约束行
    int rows() const override { return 0; }

    bool initialize() override { return true; }
    void computeConstraint(float alpha) override {}
    void computeDerivatives(Rigid* body) override {}
    void draw() const override {}
};

/**
 * 马达力
 * 对两个刚体施加扭矩以达到期望的角速度
 */
struct Motor : Force
{
    float speed;             // 期望的角速度

    // 构造函数：创建具有期望速度和最大扭矩的马达
    Motor(Solver* solver, Rigid* bodyA, Rigid* bodyB, float speed, float maxTorque);

    // 马达有1个约束行
    int rows() const override { return 1; }

    bool initialize() override { return true; }
    void computeConstraint(float alpha) override;
    void computeDerivatives(Rigid* body) override;
    void draw() const override {}
};

/**
 * 碰撞流形
 * 两个刚体之间的碰撞流形，包含最多两个带摩擦的接触点
 */
struct Manifold : Force
{
    /**
     * 特征对
     * 用于在帧之间跟踪接触特征，实现持久接触
     */
    union FeaturePair
    {
        struct Edges
        {
            char inEdge1;    // 刚体1的入边索引
            char outEdge1;   // 刚体1的出边索引
            char inEdge2;    // 刚体2的入边索引
            char outEdge2;   // 刚体2的出边索引
        } e;
        int value;           // 整数表示，便于比较
    };

    /**
     * 接触点
     * 单个接触点的信息
     */
    struct Contact
    {
        FeaturePair feature;     // 用于接触跟踪的特征对
        float2 rA;               // 相对于bodyA的接触点
        float2 rB;               // 相对于bodyB的接触点
        float2 normal;           // 接触法线方向

        float3 JAn, JBn, JAt, JBt; // 法向和切向的雅可比矩阵
        float2 C0;               // 初始约束值
        bool stick;              // 该接触是否粘滞（即静摩擦）
    };

    Contact contacts[2];     // 最多2个接触点的数组
    int numContacts;         // 活动接触点的数量
    float friction;          // 该流形的摩擦系数

    // 构造函数：在两个刚体之间创建碰撞流形
    Manifold(Solver* solver, Rigid* bodyA, Rigid* bodyB);

    // 每个接触点有2行：法向和切向
    int rows() const override { return numContacts * 2; }

    bool initialize() override;
    void computeConstraint(float alpha) override;
    void computeDerivatives(Rigid* body) override;
    void draw() const override;

    // 静态方法：检测两个刚体之间的碰撞
    static int collide(Rigid* bodyA, Rigid* bodyB, Contact* contacts);
};

/**
 * 求解器
 * 核心求解器类，保存所有刚体和力，并包含推进模拟时间步的逻辑
 */
struct Solver
{
    float dt;           // 时间步长
    float gravity;      // 重力加速度
    int iterations;     // 每个时间步的求解器迭代次数

    float alpha;        // 稳定化参数（Baumgarte方法）
    float beta;         // 惩罚递增参数
    float gamma;        // 热启动衰减参数

    bool postStabilize; // 是否对系统应用后稳定化

    Rigid* bodies;      // 所有刚体的链表
    Force* forces;      // 所有力/约束的链表

    // 构造函数：初始化求解器
    Solver();
    // 析构函数：清理所有刚体和力
    ~Solver();

    // 在给定位置拾取刚体，返回局部坐标
    Rigid* pick(float2 at, float2& local);
    // 清除求解器中的所有刚体和力
    void clear();
    // 将求解器参数重置为默认值
    void defaultParams();
    // 将模拟向前推进一个时间步
    void step();
    // 绘制所有刚体和力用于可视化
    void draw();
};
