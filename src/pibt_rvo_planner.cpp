#include "pibt_rvo_planner.h"

#include <algorithm>
#include <iostream>
#include <limits>

using Rule = pibt_rvo_agent::Rule;


PIBTRVOPlanner::PIBTRVOPlanner(const std::vector<pibt_rvo_agent *> &agents) : agents(agents) {
	// 伪代码第 1–2 行：初始优先级 p_i = ε_i，ε_i 互不相同且在 [0, 1) 里。
	// 用 id / N：简单、可复现，而且保证互不相同。
	const float n = static_cast<float>(agents.size());
	for (auto *a: agents) {
		float eps = static_cast<float>(a->GetID()) / n;
		a->SetEpsilon(eps);
		a->SetPriority(eps);
	}
}


// ---------------------------------------------------------------------------
// 决定记录（Rollback 用）
// ---------------------------------------------------------------------------

bool PIBTRVOPlanner::IsDecided(const pibt_rvo_agent *a) const {
	return decided.count(a->GetID()) > 0;
}


Velocity PIBTRVOPlanner::NewVelocity(const pibt_rvo_agent *a) const {
	return decided.at(a->GetID());
}


void PIBTRVOPlanner::Decide(pibt_rvo_agent *a, const Velocity &v, DecisionInfo info) {
	decided[a->GetID()] = v;
	journal.push_back(a);
	decisionInfo[a->GetID()] = info;
}


void PIBTRVOPlanner::RollbackTo(size_t height) {
	// 只撤销栈顶到 height 之间的决定：更早的根调用做出的决定在栈的下面，不会被碰到
	while (journal.size() > height) {
		decided.erase(journal.back()->GetID());
		decisionInfo.erase(journal.back()->GetID());
		journal.pop_back();
	}
}


// ---------------------------------------------------------------------------
// 主循环（每个时间步）
// ---------------------------------------------------------------------------

void PIBTRVOPlanner::Plan() {
	// 每步开始：所有 V_i[t+1] ← ⊥
	decided.clear();
	journal.clear();
	decisionInfo.clear();

	// 伪代码第 3 行：到达目标的 agent 优先级重置为 ε_i，没到达的 +1
	for (auto *a: agents) {
		if (a->isFinished()) {
			a->SetPriority(a->GetEpsilon());
		} else {
			a->SetPriority(a->GetPriority() + 1.0f);
		}
		a->PrepareStep();   // 整理邻居、采样本步候选速度
	}

	// 伪代码第 4 行：按优先级从高到低排序
	std::vector<pibt_rvo_agent *> order = agents;
	std::sort(order.begin(), order.end(), [](const pibt_rvo_agent *x, const pibt_rvo_agent *y) {
		return x->GetPriority() > y->GetPriority();
	});

	// 伪代码第 5–7 行
	for (auto *a: order) {
		if (IsDecided(a)) {
			continue;
		}
		statRootCalls++;
		callsThisRoot = 0;
		bool ok = PIBT(a, nullptr, 0);
		if (callsThisRoot > maxCallsPerRoot) {
			statBudgetHits++;
		}
		if (!ok) {
			if (lastFailReason == 1) failSelfNone++; else failExhausted++;
			{
				float best = 1e9f;
				for (auto *o: a->GetNeighbourAgents()) {
					float d = (o->GetPosition() - a->GetPosition()).EuclideanNorm() - a->GetRadius() - o->GetRadius();
					best = std::min(best, d);
				}
				failClearance.push_back(best);
				if (lastFailReason == 1) {
					Velocity tmp;
					if (!a->Solve([](const pibt_rvo_agent &o) -> Rule { return {0.0f, o.GetVelocity()}; }, tmp)) {
						failSelfNoneObstOnly++;
					}
				}
			}
			// 根调用失败：Fallback。已决定者用 VO（新速度），未决定者用 RVO 0.5（旧速度）
			statFallbacks++;
			Velocity v = a->Fallback([this](const pibt_rvo_agent &o) -> Rule {
				if (IsDecided(&o)) return {1.0f, NewVelocity(&o)};
				return {0.5f, o.GetVelocity()};
			});
			Decide(a, v, {pibt_rvo_agent::HOW_FALLBACK, -1, -1.0f});
		}
	}

	// 把结果写进每个 agent 的 newV，并记录它是不是通过继承决定的
	for (auto *a: agents) {
		a->SetNewVelocity(NewVelocity(a));
		const DecisionInfo &info = decisionInfo.at(a->GetID());
		a->SetDecisionInfo(info.how, info.parent, info.alpha);
	}
}


// ---------------------------------------------------------------------------
// PIBT(a_i, a_j)
// ---------------------------------------------------------------------------

bool PIBTRVOPlanner::PIBT(pibt_rvo_agent *ai, pibt_rvo_agent *parent, int depth) {
	statCalls++;
	callsThisRoot++;
	statMaxDepth = std::max(statMaxDepth, depth);
	if (depth > maxDepth) {
		statDepthLimit++;
		return false;
	}
	if (callsThisRoot > maxCallsPerRoot) {
		return false;
	}
	// 说明：优先级继承（a_i 继承 a_j 的优先级）只在本步的递归里有意义。
	// 递归里“谁先决定”已经由调用关系决定了，所以这里不改 a_i 存储的优先级，
	// 否则会被带到下一步的 +1 里，变成永久继承。

	// G ← 未决定的邻居
	std::vector<pibt_rvo_agent *> G;
	for (auto *k: ai->GetNeighbourAgents()) {
		if (!IsDecided(k)) {
			G.push_back(k);
		}
	}

	// h* 的确定（谁挡在我的路上）：
	//   根调用（没人推我）：用我的 v_pref —— “挡在我想走的路上的人要让开”
	//   递归调用（被别人推）：用我这一轮实际选出的新速度 —— “我被迫往哪退，就推开那个方向上的人”
	//   这样推动才能一串传下去（和 PIBT 原文一致：被推的 agent 选好去哪，那里的人就是下一个被推的）。
	auto findHStar = [&](const Velocity &myVel) -> pibt_rvo_agent * {
		pibt_rvo_agent *best = nullptr;
		float bestTc = std::numeric_limits<float>::infinity();
		for (auto *h: G) {
			if (IsDecided(h)) continue;
			float tc = ai->TimeToCollisionWith(*h, myVel, h->GetVelocity());
			if (tc < ai->GetAgentHorizon() && tc < bestTc) {
				bestTc = tc;
				best = h;
			}
		}
		return best;
	};
	pibt_rvo_agent *hStarRoot = (parent == nullptr) ? findHStar(ai->GetPrefVelocity()) : nullptr;

	const size_t base = journal.size();

	for (float alpha: shares) {
		RollbackTo(base);   // 清掉上一轮尝试的所有决定

		// Solve(a_i, α)：障碍 VO；已决定者 VO（新速度）；G 成员份额 α（旧速度）
		Velocity vi;
		bool ok = ai->Solve([this, alpha](const pibt_rvo_agent &o) -> Rule {
			if (IsDecided(&o)) return {1.0f, NewVelocity(&o)};
			return {alpha, o.GetVelocity()};
		}, vi);
		if (!ok) {
			if (depth == 0) lastFailReason = 1; else noneInRecursion++;
			return false;   // 伪代码：V_i = NONE → return invalid（此时状态就是 base，不用再 Rollback）
		}
		// 有 parent = 被推的，属于优先级继承
		if (parent != nullptr) {
			Decide(ai, vi, {pibt_rvo_agent::HOW_PUSHED, parent->GetID(), alpha});
		} else {
			Decide(ai, vi, {pibt_rvo_agent::HOW_ROOT, -1, alpha});
		}

		pibt_rvo_agent *hStar = (parent == nullptr) ? hStarRoot : findHStar(vi);

		// h* 存在而且还没被决定：让它先决定（优先级继承）。失败 → a_i 多让一档
		if (hStar != nullptr && !IsDecided(hStar)) {
			if (!PIBT(hStar, ai, depth + 1)) {
				failHStar++;
				continue;
			}
		}

		// 剩下的组员同时决定：先全部算出来，再一起写入（同时 = 彼此看不到对方的新速度）
		std::vector<std::pair<pibt_rvo_agent *, Velocity>> groupResult;
		bool groupOk = true;
		const Velocity viOld = ai->GetVelocity();
		const Velocity viNew = vi;
		for (auto *k: G) {
			if (IsDecided(k)) {
				continue;   // 已经在 h* 的递归里决定了
			}
			Velocity vk;
			bool okk = k->Solve([this, ai, alpha, viOld, viNew](const pibt_rvo_agent &o) -> Rule {
				if (&o == ai) {
					// 对 a_i：份额 1 − α。α = 0 时 a_i 完全没让，组员全责避让 a_i 的新速度（VO）；
					// 否则和 a_i 用同一对旧速度，双方份额加起来正好是 1（广义 RVO）。
					if (alpha <= 0.0f) return {1.0f, viNew};
					return {1.0f - alpha, viOld};
				}
				if (IsDecided(&o)) return {1.0f, NewVelocity(&o)};   // h* 和其他已决定者：VO（新速度）
				return {0.5f, o.GetVelocity()};                       // 其他组员和组外未决定者：RVO 0.5
			}, vk);
			if (!okk) {
				groupOk = false;
				break;
			}
			groupResult.emplace_back(k, vk);
		}
		if (!groupOk) {
			failGroup++;
			continue;
		}
		for (auto &kv: groupResult) {
			Decide(kv.first, kv.second, {pibt_rvo_agent::HOW_GROUP, -1, -1.0f});
		}
		return true;
	}

	RollbackTo(base);
	if (depth == 0) lastFailReason = 2;
	return false;   // 不设 0；顶层由 Fallback 处理
}


void PIBTRVOPlanner::PrintStats() const {
	std::cerr << "[PIBT-RVO] root calls " << statRootCalls
			  << ", total calls " << statCalls
			  << ", fallbacks " << statFallbacks
			  << " (" << (statRootCalls ? 100.0 * statFallbacks / statRootCalls : 0.0) << "% of roots)"
			  << ", max depth " << statMaxDepth
			  << ", depth-limit hits " << statDepthLimit
			  << ", budget hits " << statBudgetHits << "\n";
	std::vector<float> c = failClearance;
	std::sort(c.begin(), c.end());
	auto pct = [&](double q) { return c.empty() ? 0.0f : c[std::min(c.size() - 1, (size_t)(q * c.size()))]; };
	int close = 0;
	for (float x: c) if (x < 0.3f) close++;
	std::cerr << "[PIBT-RVO debug] root fails: self-NONE " << failSelfNone << " (obstacles alone NONE: " << failSelfNoneObstOnly
			  << "), all-alpha-exhausted " << failExhausted
			  << " | in recursion: h*-fail " << failHStar << ", group-fail " << failGroup << ", h* NONE " << noneInRecursion
			  << " | clearance at fail: median " << pct(0.5) << ", p10 " << pct(0.1) << ", p90 " << pct(0.9)
			  << ", <0.3m " << close << "/" << c.size() << "\n";
}
