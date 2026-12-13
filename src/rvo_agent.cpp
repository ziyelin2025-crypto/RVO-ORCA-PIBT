#include "rvo_agent.h"

#include <algorithm>
#include <cmath>
#include <limits>


// ---------------------------------------------------------------------------
// 构造、拷贝、析构、克隆
// ---------------------------------------------------------------------------

rvo_agent::rvo_agent() : orca_agent(), numSamples(250), penaltyWeight(7.5f), rng(0) {}


rvo_agent::rvo_agent(const int &id, const Point &start, const Point &goal, const Map &map,
					 const environment_options &options, AgentParam param)
		: orca_agent(id, start, goal, map, options, param),
		  numSamples(250),
		  penaltyWeight(7.5f),   // w：加了时间范围 τ 之后，7.5 在 narrow passage 里 0 碰撞（3 会碰 3700 次）；以后做参数实验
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
	//
	// 约束：每个邻居 agent 都是标准 RVO（份额 0.5，用对方的旧速度）；
	//      静态障碍是普通 VO（障碍不会动、也不会让路）。
	// 论文里 RVO_i = (其他 agent 的 RVO 的并集) ∪ (静态障碍的 VO 的并集)，就是这个意思。

	vo::Constraints c;
	const unsigned long nNeighbours = std::min<unsigned long>(param.agentsMaxNum, Neighbours.size());
	for (unsigned long i = 0; i < nNeighbours; i++) {
		const Agent *other = Neighbours[i].second;
		c.agents.push_back(MakeAgentConstraint(*other, 0.5f, other->GetVelocity()));
	}
	c.obstacles = MakeObstacleConstraints();
	SetHorizons(c);

	newV = vo::MinPenaltyVelocity(position, prefV, SampleCandidates(), c, penaltyWeight);
}


// ---------------------------------------------------------------------------
// 构造约束（子类 pibt_rvo_agent 也会用）
// ---------------------------------------------------------------------------

vo::AgentConstraint rvo_agent::MakeAgentConstraint(const Agent &other, float share, const Vector &otherVel) const {
	vo::AgentConstraint ac;
	ac.relPos = other.GetPosition() - position;
	ac.otherVel = otherVel;
	ac.myOldVel = currV;
	ac.share = share;
	ac.otherId = other.GetID();

	// 半径之和加上双方的安全余量。对方的 rEps 读不到（param 是对方的 protected 成员），假设所有 agent 相同。
	float R = param.radius + param.rEps + other.GetRadius() + param.rEps;
	// 如果已经进入了对方的“安全余量”区域（虚拟半径重叠，但真实半径还没碰上），
	// 就把半径临时缩小到略小于当前距离。这样“继续靠近”会得到一个很小但有区别的 tc，
	// “往外走”得到无穷大，agent 能分辨哪个方向更好，自己退出重叠区域。
	// 如果不这样做，所有靠近的候选速度 tc 都是 0、penalty 都一样，agent 会在拥挤处来回振荡。
	float dist = ac.relPos.EuclideanNorm();
	if (dist < R) {
		R = std::max(dist * 0.99f, param.radius + other.GetRadius());
	}
	ac.radius = R;
	return ac;
}


std::vector<vo::ObstacleConstraint> rvo_agent::MakeObstacleConstraints() const {
	std::vector<vo::ObstacleConstraint> result;
	const float myRadius = param.radius + param.rEps;
	for (const auto &obst: NeighboursObst) {
		vo::ObstacleConstraint oc;
		oc.a = obst.second.left;
		oc.b = obst.second.right;
		float r = myRadius;
		// 和 agent 一样：已经进入安全余量区域时，临时把半径缩到略小于当前距离，让 agent 能退出来
		float dist = std::sqrt(obst.first);   // NeighboursObst 里存的是到线段的平方距离
		if (dist < r) {
			r = std::max(dist * 0.99f, param.radius);
		}
		oc.radius = r;
		result.push_back(oc);
	}
	return result;
}


void rvo_agent::SetHorizons(vo::Constraints &c) const {
	c.agentHorizon = param.timeBoundary;
	c.obstacleHorizon = param.timeBoundaryObst;
}


std::vector<Velocity> rvo_agent::SampleCandidates() {
	return vo::SampleVelocities(prefV, param.maxSpeed, numSamples, rng);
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
