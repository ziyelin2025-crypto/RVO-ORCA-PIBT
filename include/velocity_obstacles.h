#include "geom.h"

#include <random>
#include <vector>

#ifndef ORCA_VELOCITY_OBSTACLES_H
#define ORCA_VELOCITY_OBSTACLES_H

/*
 * 速度障碍（VO / RVO / 广义 RVO）的共用数学工具。
 * rvo_agent 和 PIBT-RVO 规划器都用这一份，保证两边的计算方式完全一致。
 *
 * 核心概念：
 *   - 一个“约束”描述“我不能撞上谁”：另一个 agent（圆盘）或一条障碍边（线段）。
 *   - 对候选速度 v'，算出它和所有约束中最早的碰撞时间 tc。
 *   - 只关心时间范围 horizon 以内的碰撞：tc >= horizon 当作不会碰撞（和 ORCA 的 timeBoundary 一致）。
 */
namespace vo {

	// ------------------------------------------------------------------
	// 约束
	// ------------------------------------------------------------------

	// 对另一个 agent 的约束。
	//   share：我承担的避让责任份额 α。
	//     1   = 普通 VO（我全责避让，对方当作按 otherVel 匀速运动）
	//     0.5 = 标准 RVO（双方各让一半）
	//     0   = 完全不管对方（这条约束被跳过）
	//   myOldVel：我的当前（旧）速度。share < 1 时用来计算“等效速度”。
	//   otherVel：对方的速度。VO 用对方的新速度（已决定），RVO / 广义 RVO 用对方的旧速度。
	struct AgentConstraint {
		Point relPos;      // 对方位置 - 我的位置
		Vector otherVel;
		Vector myOldVel;
		float radius;      // 半径之和（已含安全余量）
		float share;       // α
		int otherId;       // 对方编号（调试和日志用）
	};

	// 对静态障碍一条边的约束。障碍不会动也不会让路，所以永远是 VO（share = 1）。
	struct ObstacleConstraint {
		Point a, b;        // 线段两端
		float radius;      // 我的半径（已含安全余量）
	};

	struct Constraints {
		std::vector<AgentConstraint> agents;
		std::vector<ObstacleConstraint> obstacles;
		float agentHorizon = std::numeric_limits<float>::infinity();     // 对 agent 的时间范围（ORCA 的 timeboundary）
		float obstacleHorizon = std::numeric_limits<float>::infinity();  // 对障碍的时间范围（ORCA 的 timeboundaryobst）
	};


	// ------------------------------------------------------------------
	// 碰撞时间
	// ------------------------------------------------------------------

	// 两个圆盘：relPos = 对方 - 我，relVel = 我的速度 - 对方速度，radius = 半径之和。
	// 碰不上 = ∞；已经重叠且还在靠近 = 0；已经重叠但正在分开 = ∞。
	float TimeToCollision(const Point &relPos, const Vector &relVel, float radius);

	// 圆盘（圆心 pos、半径 radius）以速度 vel 移动，碰到线段 a-b 的时间。约定同上。
	float TimeToCollisionSegment(const Point &pos, const Vector &vel, float radius, const Point &a, const Point &b);

	// 广义 RVO 的相对速度：我承担 share = α 时，候选速度 v' 对应的“等效速度”是
	//     w = v'/α - (1/α - 1) · v_old
	// 返回 w - otherVel。α = 1 时就是 v' - otherVel（VO），α = 0.5 时就是 2v' - v_old - otherVel（RVO）。
	Vector ShareRelativeVelocity(const Velocity &candidate, const Vector &myOldVel, const Vector &otherVel, float share);

	// 候选速度 v' 在所有约束下最早的碰撞时间（超出时间范围的碰撞不算，返回 ∞）。
	float EarliestCollision(const Point &myPos, const Velocity &candidate, const Constraints &c);


	// ------------------------------------------------------------------
	// 选速度
	// ------------------------------------------------------------------

	// 候选速度：第一个是 v_pref 本身，后面是在半径为 maxSpeed 的圆盘里均匀采样的 n 个。
	std::vector<Velocity> SampleVelocities(const Velocity &prefV, float maxSpeed, int n, std::mt19937 &rng);

	// RVO 论文的 penalty 方法：选 penalty = w / tc + ||v_pref - v'|| 最小的候选。永远有解。
	// 用于普通 RVO agent，以及 PIBT-RVO 的 Fallback。
	Velocity MinPenaltyVelocity(const Point &myPos, const Velocity &prefV, const std::vector<Velocity> &candidates,
								const Constraints &c, float penaltyWeight);

	// 选离 v_pref 最近的“自由”速度（采样版：只在给定的候选里找）。
	// 一个自由速度都没有时返回 false。
	bool ClosestFreeVelocity(const Point &myPos, const Velocity &prefV, const std::vector<Velocity> &candidates,
							 const Constraints &c, Velocity &result);

	// 选离 v_pref 最近的“自由”速度（精确版，不采样）。可行速度集是圆环 vMin <= |v| <= vMax。
	// 自由区域 = 圆环 − 所有速度障碍（截断的锥）。离 v_pref 最近的自由点只可能是：
	//   (1) v_pref 本身；(2) v_pref 在某条边界上的垂足；(3) 两条边界的交点。
	// 边界由直线（锥的两条边、障碍的平移边）和圆（截断圆弧、vMin / vMax 圆）组成。
	// 把这些候选点全部算出来，按离 v_pref 的距离从近到远逐个检查是否自由，第一个自由的就是答案。
	// 一个都不自由（可行速度集被完全覆盖）时返回 false，对应伪代码里的 NONE。
	bool ClosestFreeVelocityExact(const Point &myPos, const Velocity &prefV, const Constraints &c,
								  float vMin, float vMax, Velocity &result);
}

#endif //ORCA_VELOCITY_OBSTACLES_H
