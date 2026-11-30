#include "rvo_agent.h"

#include <algorithm>
#include <cmath>
#include <limits>


// ---------------------------------------------------------------------------
// 构造、拷贝、析构、克隆
// ---------------------------------------------------------------------------

rvo_agent::rvo_agent() : orca_agent(), numSamples(250), penaltyWeight(3.0f), rng(0) {}


rvo_agent::rvo_agent(const int &id, const Point &start, const Point &goal, const Map &map,
					 const environment_options &options, AgentParam param)
		: orca_agent(id, start, goal, map, options, param),
		  numSamples(250),
		  penaltyWeight(3.0f),   // w：Circle 场景试过 1、3、10，3 的碰撞最少；以后做参数实验
		  rng(static_cast<unsigned int>(id)) {}   // 用 agent 编号做种子：可复现，且每个 agent 的随机序列不同


rvo_agent::rvo_agent(const rvo_agent &obj)
		: orca_agent(obj), numSamples(obj.numSamples), penaltyWeight(obj.penaltyWeight), rng(obj.rng) {}


rvo_agent::~rvo_agent() = default;


rvo_agent *rvo_agent::Clone() const {
	return new rvo_agent(*this);
}


// ---------------------------------------------------------------------------
// 选新速度
// ---------------------------------------------------------------------------

void rvo_agent::ComputeNewVelocity() {
	CountCollisions();

	// RVO（论文第 V 节）：在可行速度里采样 N 个候选速度 v'，
	// 对每个 v' 算出“按 v' 走，多少秒后会撞上别人”（tc），
	// 然后选 penalty = w / tc + ||v_pref - v'|| 最小的那个。
	//   - w / tc：越快撞上，惩罚越大（tc = ∞ 时这一项是 0）
	//   - ||v_pref - v'||：偏离自己想走的速度越多，惩罚越大
	// 两项此消彼长：既要安全，又不能偏离目标太多。

	const float INF = std::numeric_limits<float>::infinity();
	const float myRadius = param.radius + param.rEps;   // 加安全余量（和 ORCA 的 fakeRadius 一致）
	const unsigned long nNeighbours = std::min<unsigned long>(param.agentsMaxNum, Neighbours.size());

	// 对一个候选速度 v'，算它和所有邻居中最早的碰撞时间
	auto earliestCollision = [&](const Velocity &candidate) {
		float tc = INF;
		for (unsigned long i = 0; i < nNeighbours; i++) {
			const Agent *other = Neighbours[i].second;
			Point relPos = other->GetPosition() - position;
			// RVO 的关键：相对速度用 2v' - v_A - v_B，而不是 v' - v_B。
			// 含义：假设对方也会承担一半的避让（reciprocal，互惠），
			// 等价于把速度障碍的顶点从 v_B 移到 (v_A + v_B) / 2。
			// 这样双方都只改一半，就不会出现两个人同时大幅让路、又同时撞回来的“振荡”。
			Vector relVel = candidate * 2.0f - currV - other->GetVelocity();
			// 对方的 rEps 我们读不到（param 是对方的 protected 成员），这里假设所有 agent 的 rEps 相同
			float R = myRadius + other->GetRadius() + param.rEps;
			// 如果已经进入了对方的“安全余量”区域（虚拟半径重叠，但真实半径还没碰上），
			// 就把半径临时缩小到略小于当前距离。这样“继续靠近”会得到一个很小但有区别的 tc，
			// “往外走”得到无穷大，agent 能分辨哪个方向更好，自己退出重叠区域。
			// 如果不这样做，所有靠近的候选速度 tc 都是 0、penalty 都一样，agent 会在拥挤处来回振荡。
			float dist = relPos.EuclideanNorm();
			if (dist < R) {
				R = std::max(dist * 0.99f, param.radius + other->GetRadius());
			}
			tc = std::min(tc, TimeToCollision(relPos, relVel, R));
		}
		// TODO（下一块）：静态障碍的碰撞时间 TimeToCollisionObstacle
		return tc;
	};

	auto penalty = [&](const Velocity &candidate) {
		float tc = earliestCollision(candidate);
		float safety = (tc == INF) ? 0.0f : penaltyWeight / std::max(tc, CN_EPS);  // tc = 0（已重叠）时不除以 0
		return safety + (prefV - candidate).EuclideanNorm();
	};

	// 先把 v_pref 本身作为候选：周围没人时，它的 penalty 是 0，一定会被选中，
	// agent 就会精确地走自己想走的速度，而不是走一个“随机采样里最接近的”速度。
	Velocity best = prefV;
	float bestPenalty = penalty(prefV);

	// 在半径为 maxSpeed 的圆盘里均匀采样。
	// 注意半径要取 sqrt(U)：如果直接用 U，样本会挤在圆心附近（面积越往外越大）。
	// 论文的可行速度还受加速度限制 |v' - v| ≤ a_max·Δt，这个仓库没有加速度参数，所以只限制最大速度。
	std::uniform_real_distribution<float> unit(0.0f, 1.0f);
	for (int k = 0; k < numSamples; k++) {
		float r = param.maxSpeed * std::sqrt(unit(rng));
		float theta = 2.0f * static_cast<float>(M_PI) * unit(rng);
		Velocity candidate(r * std::cos(theta), r * std::sin(theta));
		float p = penalty(candidate);
		if (p < bestPenalty) {
			bestPenalty = p;
			best = candidate;
		}
	}

	newV = best;
}


// ---------------------------------------------------------------------------
// 碰撞统计：规则和 orca_agent 保持一致，保证对比公平
// ---------------------------------------------------------------------------

void rvo_agent::CountCollisions() {
	// 和其他 agent：圆心距离 < 真实半径之和
	// （和 ORCA 一样，只检查前 agentsMaxNum 个最近的邻居；一次碰撞双方各记一次）
	unsigned long n = std::min<unsigned long>(param.agentsMaxNum, Neighbours.size());
	for (unsigned long i = 0; i < n; i++) {
		const Agent *other = Neighbours[i].second;
		float radSum = param.radius + other->GetRadius();
		if ((other->GetPosition() - position).SquaredEuclideanNorm() < radSum * radSum) {
			collisions++;
		}
	}

	// 和静态障碍：圆心到线段的距离 < 真实半径
	float sqRadius = param.radius * param.radius;
	for (const auto &obst : NeighboursObst) {
		const Vertex &left = obst.second.left;
		const Vertex &right = obst.second.right;
		Vector seg = right - left;
		// 圆心在线段上的投影参数 s，夹到 [0, 1] 就是线段上离圆心最近的点
		float s = (position - left).ScalarProduct(seg) / seg.SquaredEuclideanNorm();
		s = std::max(0.0f, std::min(1.0f, s));
		Point closest = left + seg * s;
		if ((position - closest).SquaredEuclideanNorm() < sqRadius) {
			collisionsObst++;
		}
	}
}


// ---------------------------------------------------------------------------
// 碰撞时间（第 4 步实现）
// ---------------------------------------------------------------------------

float rvo_agent::TimeToCollision(const Point &relPos, const Vector &relVel, float combinedRadius) {
	// 以自己为原点，对方在 relPos；自己相对对方以 relVel 运动。
	// t 秒后两者的距离是 ||relPos - relVel * t||，碰撞就是这个距离等于 combinedRadius：
	//     ||relPos - relVel * t||^2 = R^2
	// 展开得到关于 t 的一元二次方程：
	//     a t^2 - 2 b t + c = 0,   a = v·v,  b = p·v,  c = p·p - R^2
	const float INF = std::numeric_limits<float>::infinity();
	float c = relPos.SquaredEuclideanNorm() - combinedRadius * combinedRadius;

	float b = relPos.ScalarProduct(relVel);   // > 0 表示正在靠近对方

	if (c < 0.0f) {
		// 已经重叠（通常只会在用了安全余量 rEps 的“虚拟半径”上发生）。
		// 如果还在靠近，碰撞“就是现在”，返回 0；如果正在分开，不会再变得更糟，返回无穷大。
		// 这一点很重要：如果不管方向一律返回 0，所有候选速度的 penalty 都一样，
		// agent 就无法选出“往外走”的速度，会一直卡在重叠状态里。
		return (b > 0.0f) ? 0.0f : INF;
	}

	float a = relVel.SquaredEuclideanNorm();
	if (a < CN_EPS) {
		return INF;             // 相对静止：距离永远不变，碰不上
	}

	if (b <= 0.0f) {
		return INF;             // 正在远离（或擦肩平移）：两个根都 ≤ 0，碰撞只可能发生在过去
	}

	float disc = b * b - a * c; // 判别式（因为方程写成 -2b t，所以是 b^2 - a c，不是 b^2 - 4ac）
	if (disc < 0.0f) {
		return INF;             // 方程无实数解：轨迹离对方最近时也比 R 远，擦肩而过
	}

	return (b - std::sqrt(disc)) / a;   // 两个根里较小的那个：第一次接触的时刻
}


float rvo_agent::TimeToCollisionObstacle(const Vector &vel, const ObstacleSegment &segment) const {
	// TODO（第 4 步）
	return std::numeric_limits<float>::infinity();
}
