
/**
 * 碰撞检测模块
 * 从box2D-lite复制并修改: https://github.com/erincatto/box2d-lite
 * 实现2D矩形刚体之间的碰撞检测和接触点生成
 * 使用SAT(分离轴定理)进行碰撞检测，使用Sutherland-Hodgman裁剪算法生成接触流形
 */

/*
MIT License

Copyright (c) 2019 Erin Catto

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
*/

#include "solver.h"

/**
 * 矩形顶点和边的编号约定:
 *
 *        ^ y
 *        |
 *        e1
 *   v2 ------ v1
 *    |        |
 * e2 |        | e4  --> x
 *    |        |
 *   v3 ------ v4
 *        e3
 *
 * 顶点按逆时针编号(v1-v4)
 * 边按逆时针编号(e1-e4)
 */

/**
 * 分离轴枚举
 * 用于标识哪个面是参考面(reference face)
 */
enum Axis
{
	FACE_A_X,  // 物体A的X轴面
	FACE_A_Y,  // 物体A的Y轴面
	FACE_B_X,  // 物体B的X轴面
	FACE_B_Y   // 物体B的Y轴面
};

/**
 * 边编号枚举
 * 用于特征对(feature pair)标识
 */
enum EdgeNumbers
{
	NO_EDGE = 0,  // 无边
	EDGE1,        // 顶边
	EDGE2,        // 左边
	EDGE3,        // 底边
	EDGE4         // 右边
};

/**
 * 裁剪顶点结构
 * 用于Sutherland-Hodgman裁剪算法
 */
struct ClipVertex
{
	ClipVertex() { fp.value = 0; }
	float2 v;                    // 顶点位置
	Manifold::FeaturePair fp;    // 特征对(用于接触点持久化)
};

/**
 * 翻转特征对
 * 当参考面和入射面交换时，需要交换特征对的边信息
 */
static void Flip(Manifold::FeaturePair& fp)
{
	// 交换入边
	char temp = fp.e.inEdge1;
	fp.e.inEdge1 = fp.e.inEdge2;
	fp.e.inEdge2 = temp;

	// 交换出边
	temp = fp.e.outEdge1;
	fp.e.outEdge1 = fp.e.outEdge2;
	fp.e.outEdge2 = temp;
}

/**
 * 将线段裁剪到直线的一侧
 * 这是Sutherland-Hodgman裁剪算法的核心函数
 * @param vOut 输出裁剪后的顶点(最多2个)
 * @param vIn 输入线段的两个端点
 * @param normal 裁剪平面的法线
 * @param offset 裁剪平面的偏移量
 * @param clipEdge 裁剪边的编号
 * @return 输出顶点的数量(0, 1或2)
 */
static int ClipSegmentToLine(ClipVertex vOut[2], ClipVertex vIn[2],
	const float2& normal, float offset, char clipEdge)
{
	// 初始化输出点数量
	int numOut = 0;

	// 计算端点到裁剪平面的有符号距离
	float distance0 = dot(normal, vIn[0].v) - offset;
	float distance1 = dot(normal, vIn[1].v) - offset;

	// 如果点在平面后侧(保留区域)，则保留该点
	if (distance0 <= 0.0f) vOut[numOut++] = vIn[0];
	if (distance1 <= 0.0f) vOut[numOut++] = vIn[1];

	// 如果两点在平面两侧，需要计算交点
	if (distance0 * distance1 < 0.0f)
	{
		// 线性插值计算交点位置
		float interp = distance0 / (distance0 - distance1);
		vOut[numOut].v = vIn[0].v + (vIn[1].v - vIn[0].v) * interp;
		// 根据哪个点在外侧，设置特征对信息
		if (distance0 > 0.0f)
		{
			// vIn[0]在外侧，交点作为入边
			vOut[numOut].fp = vIn[0].fp;
			vOut[numOut].fp.e.inEdge1 = clipEdge;
			vOut[numOut].fp.e.inEdge2 = NO_EDGE;
		}
		else
		{
			// vIn[1]在外侧，交点作为出边
			vOut[numOut].fp = vIn[1].fp;
			vOut[numOut].fp.e.outEdge1 = clipEdge;
			vOut[numOut].fp.e.outEdge2 = NO_EDGE;
		}
		++numOut;
	}

	return numOut;
}

/**
 * 计算入射边(incident edge)
 * 入射边是另一个物体上最反平行于参考面法线的边
 * @param c 输出的入射边两个端点
 * @param h 物体的半尺寸
 * @param pos 物体的位置
 * @param Rot 物体的旋转矩阵
 * @param normal 参考面的法线(世界坐标系)
 */
static void ComputeIncidentEdge(ClipVertex c[2], const float2& h, const float2& pos,
	const float2x2& Rot, const float2& normal)
{
	// 将参考面法线转换到入射物体的局部坐标系，并取反
	// 取反是因为我们要找最反平行的边
	float2x2 RotT = transpose(Rot);
	float2 n = -(RotT * normal);
	float2 nAbs = abs(n);

	// 根据法线方向选择最反平行的边
	if (nAbs.x > nAbs.y)
	{
		// X方向分量更大，选择左边或右边
		if (sign(n.x) > 0.0f)
		{
			// 右边(EDGE4): v4->v1
			c[0].v = float2{ h.x, -h.y };  // v4
			c[0].fp.e.inEdge2 = EDGE3;
			c[0].fp.e.outEdge2 = EDGE4;

			c[1].v = float2{ h.x, h.y };   // v1
			c[1].fp.e.inEdge2 = EDGE4;
			c[1].fp.e.outEdge2 = EDGE1;
		}
		else
		{
			// 左边(EDGE2): v2->v3
			c[0].v = float2{ -h.x, h.y };  // v2
			c[0].fp.e.inEdge2 = EDGE1;
			c[0].fp.e.outEdge2 = EDGE2;

			c[1].v = float2{ -h.x, -h.y }; // v3
			c[1].fp.e.inEdge2 = EDGE2;
			c[1].fp.e.outEdge2 = EDGE3;
		}
	}
	else
	{
		// Y方向分量更大，选择顶边或底边
		if (sign(n.y) > 0.0f)
		{
			// 顶边(EDGE1): v1->v2
			c[0].v = float2{ h.x, h.y };   // v1
			c[0].fp.e.inEdge2 = EDGE4;
			c[0].fp.e.outEdge2 = EDGE1;

			c[1].v = float2{ -h.x, h.y };  // v2
			c[1].fp.e.inEdge2 = EDGE1;
			c[1].fp.e.outEdge2 = EDGE2;
		}
		else
		{
			// 底边(EDGE3): v3->v4
			c[0].v = float2{ -h.x, -h.y }; // v3
			c[0].fp.e.inEdge2 = EDGE2;
			c[0].fp.e.outEdge2 = EDGE3;

			c[1].v = float2{ h.x, -h.y };  // v4
			c[1].fp.e.inEdge2 = EDGE3;
			c[1].fp.e.outEdge2 = EDGE4;
		}
	}

	// 将局部坐标转换为世界坐标
	c[0].v = pos + Rot * c[0].v;
	c[1].v = pos + Rot * c[1].v;
}

/**
 * 碰撞检测主函数
 * 使用SAT(分离轴定理)检测碰撞，使用Sutherland-Hodgman裁剪生成接触流形
 * @param bodyA 物体A
 * @param bodyB 物体B
 * @param contacts 输出的接触点数组(最多2个)
 * @return 接触点数量(0表示无碰撞，1或2表示有碰撞)
 * @note 法线方向从A指向B
 */
int Manifold::collide(Rigid* bodyA, Rigid* bodyB, Contact* contacts)
{
	float2 normal;

	// ========== 第一阶段：初始化和坐标变换 ==========
	// 计算半尺寸
	float2 hA = bodyA->size * 0.5f;
	float2 hB = bodyB->size * 0.5f;

	// 提取位置
	float2 posA = bodyA->position.xy();
	float2 posB = bodyB->position.xy();

	// 构建旋转矩阵
	float2x2 RotA = rotation(bodyA->position.z), RotB = rotation(bodyB->position.z);

	// 旋转矩阵的转置(用于坐标变换)
	float2x2 RotAT = transpose(RotA);
	float2x2 RotBT = transpose(RotB);

	// 计算B相对于A的位置向量
	float2 dp = posB - posA;
	float2 dA = RotAT * dp;  // 在A的局部坐标系中
	float2 dB = RotBT * dp;  // 在B的局部坐标系中

	// 计算相对旋转矩阵
	float2x2 C = RotAT * RotB;      // B相对于A的旋转
	float2x2 absC = abs(C);         // 绝对值(用于SAT)
	float2x2 absCT = transpose(absC);

	// ========== 第二阶段：SAT快速分离测试 ==========
	// 测试物体A的面作为分离轴
	// faceA表示在A的局部坐标系中，沿各轴的分离距离
	float2 faceA = abs(dA) - hA - absC * hB;
	if (faceA.x > 0.0f || faceA.y > 0.0f)
		return 0;  // 找到分离轴，无碰撞

	// 测试物体B的面作为分离轴
	float2 faceB = abs(dB) - absCT * hA - hB;
	if (faceB.x > 0.0f || faceB.y > 0.0f)
		return 0;  // 找到分离轴，无碰撞

	// ========== 第三阶段：寻找最佳分离轴(最小穿透深度) ==========
	Axis axis;
	float separation;

	// 初始假设：物体A的X轴面是最佳分离轴
	axis = FACE_A_X;
	separation = faceA.x;
	// 法线方向取决于B在A的哪一侧
	if (dA.x > 0.0f) normal = RotA.col(0);
	else normal = -RotA.col(0);

	// 使用容差避免数值误差导致的抖动
	const float relativeTol = 0.95f;  // 相对容差(5%)
	const float absoluteTol = 0.01f;  // 绝对容差

	// 检查A的Y轴面是否更好
	if (faceA.y > relativeTol * separation + absoluteTol * hA.y)
	{
		axis = FACE_A_Y;
		separation = faceA.y;
		if (dA.y > 0.0f) normal = RotA.col(1);
		else normal = -RotA.col(1);
	}

	// 检查物体B的面
	if (faceB.x > relativeTol * separation + absoluteTol * hB.x)
	{
		axis = FACE_B_X;
		separation = faceB.x;
		if (dB.x > 0.0f) normal = RotB.col(0);
		else normal = -RotB.col(0);
	}

	if (faceB.y > relativeTol * separation + absoluteTol * hB.y)
	{
		axis = FACE_B_Y;
		separation = faceB.y;
		if (dB.y > 0.0f) normal = RotB.col(1);
		else normal = -RotB.col(1);
	}

	// ========== 第四阶段：设置裁剪平面 ==========
	// 根据最佳分离轴，确定参考面(reference face)和入射边(incident edge)
	float2 frontNormal, sideNormal;  // 前面法线和侧面法线
	ClipVertex incidentEdge[2];      // 入射边的两个端点
	float front, negSide, posSide;   // 裁剪平面的位置
	char negEdge, posEdge;           // 侧边的编号

	// 根据分离轴设置裁剪数据
	switch (axis)
	{
	case FACE_A_X:
	{
		// A的X轴面作为参考面
		frontNormal = normal;
		front = dot(posA, frontNormal) + hA.x;  // 前面的位置
		sideNormal = RotA.col(1);               // Y轴作为侧面
		float side = dot(posA, sideNormal);
		negSide = -side + hA.y;  // 负侧面(底边)
		posSide = side + hA.y;   // 正侧面(顶边)
		negEdge = EDGE3;         // 底边
		posEdge = EDGE1;         // 顶边
		// 计算B上的入射边
		ComputeIncidentEdge(incidentEdge, hB, posB, RotB, frontNormal);
	}
	break;

	case FACE_A_Y:
	{
		// A的Y轴面作为参考面
		frontNormal = normal;
		front = dot(posA, frontNormal) + hA.y;
		sideNormal = RotA.col(0);  // X轴作为侧面
		float side = dot(posA, sideNormal);
		negSide = -side + hA.x;  // 负侧面(左边)
		posSide = side + hA.x;   // 正侧面(右边)
		negEdge = EDGE2;         // 左边
		posEdge = EDGE4;         // 右边
		ComputeIncidentEdge(incidentEdge, hB, posB, RotB, frontNormal);
	}
	break;

	case FACE_B_X:
	{
		// B的X轴面作为参考面(法线取反)
		frontNormal = -normal;
		front = dot(posB, frontNormal) + hB.x;
		sideNormal = RotB.col(1);
		float side = dot(posB, sideNormal);
		negSide = -side + hB.y;
		posSide = side + hB.y;
		negEdge = EDGE3;
		posEdge = EDGE1;
		// 计算A上的入射边
		ComputeIncidentEdge(incidentEdge, hA, posA, RotA, frontNormal);
	}
	break;

	case FACE_B_Y:
	{
		// B的Y轴面作为参考面(法线取反)
		frontNormal = -normal;
		front = dot(posB, frontNormal) + hB.y;
		sideNormal = RotB.col(0);
		float side = dot(posB, sideNormal);
		negSide = -side + hB.x;
		posSide = side + hB.x;
		negEdge = EDGE2;
		posEdge = EDGE4;
		ComputeIncidentEdge(incidentEdge, hA, posA, RotA, frontNormal);
	}
	break;
	}

	// ========== 第五阶段：Sutherland-Hodgman裁剪 ==========
	// 用参考面的5个平面(1个前面 + 4个侧面，实际只用2个侧面)裁剪入射边

	ClipVertex clipPoints1[2];  // 第一次裁剪结果
	ClipVertex clipPoints2[2];  // 第二次裁剪结果
	int np;

	// 第一次裁剪：用负侧面裁剪
	np = ClipSegmentToLine(clipPoints1, incidentEdge, -sideNormal, negSide, negEdge);

	if (np < 2)
		return 0;  // 裁剪后点数不足，无有效接触

	// 第二次裁剪：用正侧面裁剪
	np = ClipSegmentToLine(clipPoints2, clipPoints1, sideNormal, posSide, posEdge);

	if (np < 2)
		return 0;  // 裁剪后点数不足，无有效接触

	// ========== 第六阶段：生成接触点 ==========
	// clipPoints2现在包含裁剪后的点
	// 注意：由于浮点误差，可能所有点都被裁剪掉

	int numContacts = 0;
	for (int i = 0; i < 2; ++i)
	{
		// 计算点到参考面的距离(穿透深度)
		float separation = dot(frontNormal, clipPoints2[i].v) - front;

		// 只保留在参考面后侧的点(实际接触点)
		if (separation <= 0)
		{
			// 法线从A指向B，所以接触法线取反
			contacts[numContacts].normal = -normal;

			// 将接触点投影到参考面上(便于剔除)
			// rA和rB是接触点在各自物体局部坐标系中的位置
			contacts[numContacts].rA = transpose(RotA) * (clipPoints2[i].v - frontNormal * separation - posA);
			contacts[numContacts].rB = transpose(RotB) * (clipPoints2[i].v - posB);
			contacts[numContacts].feature = clipPoints2[i].fp;

			// 如果参考面是B的面，需要交换角色
			if (axis == FACE_B_X || axis == FACE_B_Y)
			{
				Flip(contacts[numContacts].feature);  // 翻转特征对
				// 重新计算局部坐标(B是参考面)
				contacts[numContacts].rA = transpose(RotA) * (clipPoints2[i].v - posA);
				contacts[numContacts].rB = transpose(RotB) * (clipPoints2[i].v - frontNormal * separation - posB);
			}
			++numContacts;
		}
	}

	return numContacts;  // 返回接触点数量(0, 1或2)
}