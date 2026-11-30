#include "orca_agent.h"

#include "orca_agent.h"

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
 * 代替 ORCA 的线性规划。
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

		// 碰撞时间：两个圆盘，相对位置 relPos = 对方位置 - 自己位置，
		// 相对速度 relVel = 自己速度 - 对方速度，combinedRadius = 两个半径之和。
		// 返回多少秒后会碰上；永远碰不上返回无穷大；已经重叠返回 0。
		// 写成 static：不依赖任何 agent 的状态，是一个纯数学函数，方便单独测试。
		static float TimeToCollision(const Point &relPos, const Vector &relVel, float combinedRadius);

	private:
		// 统计当前时刻和邻居 agent、静态障碍的碰撞（用真实半径）。
		// 原代码把碰撞统计写在 orca_agent::ComputeNewVelocity 里面，我们重写了这个函数，
		// 所以必须自己统计，否则 summary 里的 collisions 永远是 0。
		void CountCollisions();

		// 碰撞时间：本 agent 以速度 vel 移动，多少秒后会碰到静态障碍的一条边 segment。
		float TimeToCollisionObstacle(const Vector &vel, const ObstacleSegment &segment) const;

		int numSamples;        // 每一步采样多少个候选速度（论文里 N = 250）
		float penaltyWeight;   // penalty = penaltyWeight / tc + ||v_pref - v'|| 里的 w
		std::mt19937 rng;      // 随机数生成器：固定种子，保证每次运行结果一样
};


#endif //ORCA_RVOAGENT_H#include <random>

#ifndef ORCA_RVOAGENT_H
#define ORCA_RVOAGENT_H

/*
 * RVO agent（van den Berg, Lin, Manocha, ICRA 2008）。
 *
 * 继承 orca_agent，复用它的：
 *   - UpdatePrefVelocity()：从全局路径（direct / Theta*）得到 preferred velocity
 *   - ApplyNewVelocity()  ：把算好的 newV 设为当前速度 currV
 * 只重写 ComputeNewVelocity()：用 RVO 的“采样 + penalty”方法选新速度，
 * 代替 ORCA 的线性规划。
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

	private:
		void CountCollisions();// 碰撞时间：两个圆盘，相对位置 relPos、相对速度 relVel、半径之和 combinedRadius。
		// 返回多少秒后会碰上；永远碰不上返回无穷大；已经重叠返回 0。
		float TimeToCollision(const Point &relPos, const Vector &relVel, float combinedRadius) const;

		// 碰撞时间：本 agent 以速度 vel 移动，多少秒后会碰到静态障碍的一条边 segment。
		float TimeToCollisionObstacle(const Vector &vel, const ObstacleSegment &segment) const;

		int numSamples;        // 每一步采样多少个候选速度（论文里 N = 250）
		float penaltyWeight;   // penalty = penaltyWeight / tc + ||v_pref - v'|| 里的 w
		std::mt19937 rng;      // 随机数生成器：固定种子，保证每次运行结果一样
};


#endif //ORCA_RVOAGENT_H
