#include "pibt_rvo_agent.h"

#include <unordered_map>
#include <unordered_set>
#include <vector>

#ifndef ORCA_PIBTRVOPLANNER_H
#define ORCA_PIBTRVOPLANNER_H

/*
 * PIBT-RVO 的集中式规划器。每个时间步被 Mission 调用一次（在 UpdatePrefVelocity 之后），
 * 按优先级为所有 agent 决定新速度，写入各自的 newV。
 *
 * 算法见 Notion “RVO+PIBT” 第 10 节。
 */
class PIBTRVOPlanner {

	public:
		explicit PIBTRVOPlanner(const std::vector<pibt_rvo_agent *> &agents);

		// 每个时间步调用一次
		void Plan();

		// 整个仿真的统计信息（仿真结束后打印）
		void PrintStats() const;

	private:
		// 递归过程 PIBT(a_i, a_j)。parent = nullptr 表示根调用（伪代码里的 ⊥）。
		bool PIBT(pibt_rvo_agent *ai, pibt_rvo_agent *parent, int depth);

		// ---------------- 决定记录：用于 Rollback ----------------
		bool IsDecided(const pibt_rvo_agent *a) const;
		Velocity NewVelocity(const pibt_rvo_agent *a) const;
		// 赋值并压栈，同时记下“是怎么决定的”（会随 Rollback 一起撤销）
		struct DecisionInfo {
			int how;       // pibt_rvo_agent::How
			int parent;    // 被谁推的，-1 = 无
			float alpha;   // 用的份额 α，-1 = 不适用
		};
		void Decide(pibt_rvo_agent *a, const Velocity &v, DecisionInfo info);
		void RollbackTo(size_t height);                     // 弹栈到 height，把这些 agent 恢复成 ⊥

		std::vector<pibt_rvo_agent *> agents;
		std::unordered_map<int, Velocity> decided;          // id -> 本步新速度（不在表里 = ⊥）
		std::vector<pibt_rvo_agent *> journal;              // 决定记录栈
		std::unordered_map<int, DecisionInfo> decisionInfo; // id -> 本步是怎么决定的

		// 避让份额 α 的候选，从最强势到最谦让（跳过 0.4–0.6，避免回到 0.5/0.5 的对称死锁）
		const std::vector<float> shares = {0.0f, 0.1f, 0.2f, 0.3f, 0.7f, 0.8f, 0.9f, 1.0f};

		// 两道“刹车”，防止最坏情况下的指数级计算（每层 8 个 α × 递归深度，失败还要 Rollback 重来）：
		//   maxDepth：递归深度上限，超过就当作 invalid
		//   maxCallsPerRoot：一次根调用里 PIBT 最多被调用多少次，用完就当作 invalid（根调用随后走 Fallback）
		const int maxDepth = 10;
		const long long maxCallsPerRoot = 200;
		long long callsThisRoot = 0;

		// 统计
		long long statRootCalls = 0;      // 根调用次数
		long long statCalls = 0;          // PIBT 调用总次数（含递归）
		long long statFallbacks = 0;      // 根调用失败、用了 Fallback 的次数
		long long statDepthLimit = 0;     // 触发深度上限的次数
		long long statBudgetHits = 0;     // 触发调用次数上限的根调用数

		// 调试：根调用失败的原因
		long long failSelfNone = 0;       // 根 agent 自己 Solve 就是 NONE（α = 0 时，只看障碍和已决定者）
		long long failSelfNoneObstOnly = 0;   // 其中：只看障碍物就已经 NONE
		long long failExhausted = 0;      // 8 个 α 全试完都失败
		long long failHStar = 0;          // （递归内）因为 h* 失败而换 α 的次数
		long long failGroup = 0;          // （递归内）因为有组员 NONE 而换 α 的次数
		long long noneInRecursion = 0;    // 递归里的 agent（h*）Solve NONE 的次数
		std::vector<float> failClearance; // 根调用失败时，根 agent 到最近邻居的净间距（扣掉真实半径）
		int lastFailReason = 0;           // 1 = 自己 NONE，2 = α 用尽
		int statMaxDepth = 0;             // 实际达到的最大递归深度
};


#endif //ORCA_PIBTRVOPLANNER_H
