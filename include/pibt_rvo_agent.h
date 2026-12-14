#include "rvo_agent.h"

#include <functional>

#ifndef ORCA_PIBTRVOAGENT_H
#define ORCA_PIBTRVOAGENT_H

/*
 * PIBT-RVO agent（XML 里 type="pibt-rvo"）。
 *
 * 和 rvo_agent 的区别：速度不是自己在 ComputeNewVelocity() 里算的，
 * 而是由集中式规划器 PIBTRVOPlanner 按优先级统一决定，再通过 SetNewVelocity() 写进来。
 * 所以 ComputeNewVelocity() 只负责统计碰撞。
 *
 * 继承 rvo_agent，复用：
 *   - UpdatePrefVelocity()：沿全局路径（Theta*）的 v_pref
 *   - MakeAgentConstraint() / MakeObstacleConstraints() / SetHorizons()：构造约束
 */
class pibt_rvo_agent : public rvo_agent {

	public:
		// 对一个邻居的约束规则：给定邻居，返回 {我承担的份额 α, 对方的速度}。
		// 规划器在不同场合用不同的规则（例如：已决定者 = {1, 新速度}；G 成员 = {α, 旧速度}）。
		struct Rule {
			float share;
			Vector otherVel;
		};
		using RuleFn = std::function<Rule(const pibt_rvo_agent &other)>;

		pibt_rvo_agent();

		pibt_rvo_agent(const int &id, const Point &start, const Point &goal, const Map &map,
					   const environment_options &options, AgentParam param);

		pibt_rvo_agent(const pibt_rvo_agent &obj);

		~pibt_rvo_agent() override;

		pibt_rvo_agent *Clone() const override;

		// 只统计碰撞：速度已经由规划器通过 SetNewVelocity() 写好了
		void ComputeNewVelocity() override;

		// v_pref：沿路径方向，大小 = prefSpeedRatio × vMax（比最大速度小，留出余地去避让和被推）
		bool UpdatePrefVelocity() override;

		// ---------------- 给规划器用的接口 ----------------

		void SetNewVelocity(const Velocity &v) { newV = v; }
		Velocity GetPrefVelocity() const { return prefV; }

		// 优先级 p_i 和 tie-breaker ε_i
		float GetPriority() const { return priority; }
		void SetPriority(float p) { priority = p; }
		float GetEpsilon() const { return epsilon; }
		void SetEpsilon(float e) { epsilon = e; }

		// 本步的速度是怎么决定的（日志和可视化用）：
		//   how：0 = 自己作为根调用 Solve 成功；1 = 被推（作为 h* 递归求解，继承了优先级）；
		//        2 = 作为组员同时决定；3 = Fallback
		//   parent：被谁推的（how = 1 时有效，否则 -1）
		//   alpha：决定时用的份额 α（how = 0 或 1 时有效，否则 -1）
		enum How { HOW_ROOT = 0, HOW_PUSHED = 1, HOW_GROUP = 2, HOW_FALLBACK = 3 };
		void SetDecisionInfo(int howDecided, int parentId, float alphaUsed) {
			how = howDecided;
			parent = parentId;
			alpha = alphaUsed;
		}
		bool IsInherited() const { return how == HOW_PUSHED; }
		int GetHow() const { return how; }
		int GetParentId() const { return parent; }
		float GetAlpha() const { return alpha; }

		// 时间范围 τ（对 agent），和 ORCA 的 timeboundary 一致
		float GetAgentHorizon() const { return param.timeBoundary; }

		// 邻居（只取前 agentsMaxNum 个最近的，和 RVO / ORCA 一致）
		const std::vector<pibt_rvo_agent *> &GetNeighbourAgents() const { return neighbourAgents; }

		// 每步开始时调用一次：整理邻居列表，并采样本步的候选速度。
		// 候选速度只采样一次，之后 Solve / Fallback 反复使用同一组：
		// Rollback 之后重新 Solve 用的还是同一组候选，结果可复现，也省时间。
		void PrepareStep();

		// 我按速度 myVel、对方按 otherVel 匀速运动（普通 VO），多少秒后相撞（超出 τ 返回 ∞）
		float TimeToCollisionWith(const pibt_rvo_agent &other, const Velocity &myVel, const Velocity &otherVel) const;

		// Solve：按 rule 构造约束，精确求出离 v_pref 最近的自由速度（不采样）。
		// 速度大小限制在 [vMin, vMax]；已经到达目标的 agent 不受 vMin 限制（可以停下）。
		// 没有自由速度（NONE）时返回 false。
		bool Solve(const RuleFn &rule, Velocity &result) const;

		// Fallback：按 rule 构造约束，用 RVO 的 penalty 方法在随机采样的候选里选速度。永远有解。不受 vMin 限制。
		Velocity Fallback(const RuleFn &rule) const;

	private:
		vo::Constraints BuildConstraints(const RuleFn &rule) const;

		float priority;
		float epsilon;
		int how = HOW_ROOT;
		int parent = -1;
		float alpha = -1.0f;
		const float vMin = 0.1f;            // 最小速度（未到达目标时）
		const float prefSpeedRatio = 0.75f; // |v_pref| = 0.75 × vMax
		std::vector<Velocity> candidates;
		std::vector<pibt_rvo_agent *> neighbourAgents;
};


#endif //ORCA_PIBTRVOAGENT_H
