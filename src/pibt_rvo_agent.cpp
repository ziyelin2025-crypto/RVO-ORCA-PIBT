#include "pibt_rvo_agent.h"

#include <limits>


pibt_rvo_agent::pibt_rvo_agent() : rvo_agent(), priority(0.0f), epsilon(0.0f) {}


pibt_rvo_agent::pibt_rvo_agent(const int &id, const Point &start, const Point &goal, const Map &map,
							   const environment_options &options, AgentParam param)
		: rvo_agent(id, start, goal, map, options, param), priority(0.0f), epsilon(0.0f) {}


pibt_rvo_agent::pibt_rvo_agent(const pibt_rvo_agent &obj)
		: rvo_agent(obj), priority(obj.priority), epsilon(obj.epsilon), candidates(obj.candidates),
		  neighbourAgents(obj.neighbourAgents) {}


pibt_rvo_agent::~pibt_rvo_agent() = default;


pibt_rvo_agent *pibt_rvo_agent::Clone() const {
	return new pibt_rvo_agent(*this);
}


void pibt_rvo_agent::ComputeNewVelocity() {
	CountCollisions();
	Neighbours.clear();   // 和 orca_agent / rvo_agent 一样：每步结束清空，下一步由 Mission 重新加入
}


void pibt_rvo_agent::PrepareStep() {
	neighbourAgents.clear();
	const unsigned long n = std::min<unsigned long>(param.agentsMaxNum, Neighbours.size());
	for (unsigned long i = 0; i < n; i++) {
		// 规划器只在“所有 agent 都是 pibt-rvo”时启用，所以这里的转换一定成功
		neighbourAgents.push_back(dynamic_cast<pibt_rvo_agent *>(Neighbours[i].second));
	}
	candidates = SampleCandidates();
}


float pibt_rvo_agent::TimeToCollisionWith(const pibt_rvo_agent &other, const Velocity &myVel,
										  const Velocity &otherVel) const {
	vo::Constraints c;
	c.agents.push_back(MakeAgentConstraint(other, 1.0f, otherVel));
	SetHorizons(c);
	return vo::EarliestCollision(position, myVel, c);
}


vo::Constraints pibt_rvo_agent::BuildConstraints(const RuleFn &rule) const {
	vo::Constraints c;
	for (const pibt_rvo_agent *other: neighbourAgents) {
		Rule r = rule(*other);
		c.agents.push_back(MakeAgentConstraint(*other, r.share, r.otherVel));
	}
	c.obstacles = MakeObstacleConstraints();
	SetHorizons(c);
	return c;
}


bool pibt_rvo_agent::UpdatePrefVelocity() {
	bool ok = rvo_agent::UpdatePrefVelocity();
	float n = prefV.EuclideanNorm();
	float target = prefSpeedRatio * param.maxSpeed;
	if (n > target) {
		prefV = prefV * (target / n);
	}
	return ok;
}


bool pibt_rvo_agent::Solve(const RuleFn &rule, Velocity &result) const {
	float vmin = (const_cast<pibt_rvo_agent *>(this)->isFinished()) ? 0.0f : vMin;
	return vo::ClosestFreeVelocityExact(position, prefV, BuildConstraints(rule), vmin, param.maxSpeed, result);
}


Velocity pibt_rvo_agent::Fallback(const RuleFn &rule) const {
	return vo::MinPenaltyVelocity(position, prefV, candidates, BuildConstraints(rule), penaltyWeight);
}
