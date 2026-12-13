#include "orca_agent.h"
#include "velocity_obstacles.h"

#include <random>

#ifndef ORCA_RVOAGENT_H
#define ORCA_RVOAGENT_H

/*
 * RVO agent（van den Berg, Lin, Manocha, ICRA 2008）。
 *
 * 继承 orca_agent，复用它的：
 *   - UpdatePrefVelocity()：从全局路径（direct / Theta*）得到 preferred velocity
 *   - ApplyNewVelocity()  ：把算好的 newV 设为当前速度 currV
 * 只重写 ComputeNewVelocity()：用 RVO 的“采样 + penalty”方法选新速度，
 * 代替 ORCA 的线性规划。具体的数学计算在 velocity_obstacles.h 里。
 */
class rvo_agent : public orca_agent {

	public:
		rvo_agent();

		rvo_agent(const int &id, const Point &start, const Point &goal, const Map &map,
				  const environment_options &options, AgentParam param);

		rvo_agent(const rvo_agent &obj);

		~rvo_agent() override;

		rvo_agent *Clone() const override;

		void ComputeNewVelocity() override;

	protected:
		// 下面这些是 protected：子类 pibt_rvo_agent 也要用。

		// 把一个邻居 agent 变成约束。share = 我承担的避让份额 α；otherVel = 对方的速度（旧速度或新速度）。
		// 已经进入对方安全余量区域时，会把半径临时缩到略小于当前距离（见 .cpp 里的说明）。
		vo::AgentConstraint MakeAgentConstraint(const Agent &other, float share, const Vector &otherVel) const;

		// 所有静态障碍边的约束（永远是 VO）。
		std::vector<vo::ObstacleConstraint> MakeObstacleConstraints() const;

		// 时间范围：和 ORCA 一样，agent 用 timeboundary，障碍用 timeboundaryobst（都可以在 XML 里设）。
		void SetHorizons(vo::Constraints &c) const;

		// 本步的候选速度（v_pref + numSamples 个随机采样）。
		std::vector<Velocity> SampleCandidates();

		// 统计当前时刻和邻居 agent、静态障碍的碰撞（用真实半径）。
		// 原代码把碰撞统计写在 orca_agent::ComputeNewVelocity 里面，我们重写了这个函数，
		// 所以必须自己统计，否则 summary 里的 collisions 永远是 0。
		void CountCollisions();

		int numSamples;        // 每一步采样多少个候选速度（论文里 N = 250）
		float penaltyWeight;   // penalty = penaltyWeight / tc + ||v_pref - v'|| 里的 w
		std::mt19937 rng;      // 随机数生成器：固定种子，保证每次运行结果一样
};


#endif //ORCA_RVOAGENT_H
