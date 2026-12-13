#include "velocity_obstacles.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace vo {

	static const float INF = std::numeric_limits<float>::infinity();


	// ---------------------------------------------------------------------------
	// 碰撞时间：两个圆盘
	// ---------------------------------------------------------------------------
	float TimeToCollision(const Point &relPos, const Vector &relVel, float radius) {
		// 以自己为原点，对方在 relPos；自己相对对方以 relVel 运动。
		// t 秒后两者的距离是 ||relPos - relVel * t||，碰撞就是这个距离等于 radius：
		//     a t^2 - 2 b t + c = 0,   a = v·v,  b = p·v,  c = p·p - R^2
		float c = relPos.SquaredEuclideanNorm() - radius * radius;
		float b = relPos.ScalarProduct(relVel);   // > 0 表示正在靠近对方

		if (c < 0.0f) {
			// 已经重叠：还在靠近 = 碰撞就是现在；正在分开 = 不会更糟
			return (b > 0.0f) ? 0.0f : INF;
		}

		float a = relVel.SquaredEuclideanNorm();
		if (a < CN_EPS) {
			return INF;             // 相对静止
		}
		if (b <= 0.0f) {
			return INF;             // 正在远离
		}

		float disc = b * b - a * c; // 判别式（方程写成 -2b t，所以是 b^2 - ac）
		if (disc < 0.0f) {
			return INF;             // 擦肩而过
		}

		return (b - std::sqrt(disc)) / a;   // 较小的根：第一次接触的时刻
	}


	// ---------------------------------------------------------------------------
	// 碰撞时间：圆盘对线段
	// ---------------------------------------------------------------------------
	float TimeToCollisionSegment(const Point &pos, const Vector &vel, float radius, const Point &a, const Point &b) {
		// 圆盘碰到线段只有两种方式：碰到“中间部分”，或者碰到端点。取最早的那个。
		Vector seg = b - a;
		float segLenSq = seg.SquaredEuclideanNorm();

		// 已经重叠：圆心到线段的最近距离 < radius
		float s = (segLenSq < CN_EPS) ? 0.0f : (pos - a).ScalarProduct(seg) / segLenSq;
		s = std::max(0.0f, std::min(1.0f, s));
		Point closest = a + seg * s;
		Vector toClosest = closest - pos;
		if (toClosest.SquaredEuclideanNorm() < radius * radius) {
			return (vel.ScalarProduct(toClosest) > 0.0f) ? 0.0f : INF;
		}

		float tc = INF;

		// (1) 碰到中间部分
		if (segLenSq >= CN_EPS) {
			float segLen = std::sqrt(segLenSq);
			Vector dir = seg / segLen;
			Vector normal(-dir.Y(), dir.X());
			float d0 = (pos - a).ScalarProduct(normal);    // 圆心到直线的有符号距离
			float vn = vel.ScalarProduct(normal);          // 速度在法向的分量
			float t = INF;
			if (d0 > 0.0f && vn < 0.0f) {
				t = (d0 - radius) / (-vn);
			} else if (d0 < 0.0f && vn > 0.0f) {
				t = (-d0 - radius) / vn;
			}
			if (t < INF) {
				Point contactCenter = pos + vel * t;
				float proj = (contactCenter - a).ScalarProduct(dir);
				if (proj >= 0.0f && proj <= segLen) {
					tc = std::min(tc, t);
				}
			}
		}

		// (2) 碰到端点：端点不动，相对速度就是 vel
		tc = std::min(tc, TimeToCollision(a - pos, vel, radius));
		tc = std::min(tc, TimeToCollision(b - pos, vel, radius));
		return tc;
	}


	// ---------------------------------------------------------------------------
	// 广义 RVO
	// ---------------------------------------------------------------------------
	Vector ShareRelativeVelocity(const Velocity &candidate, const Vector &myOldVel, const Vector &otherVel, float share) {
		// w = v'/α - (1/α - 1)·v_old。调用者保证 share > 0（share = 0 的约束在 EarliestCollision 里被跳过）。
		Vector w = candidate / share - myOldVel * (1.0f / share - 1.0f);
		return w - otherVel;
	}


	float EarliestCollision(const Point &myPos, const Velocity &candidate, const Constraints &c) {
		float tc = INF;

		for (const auto &ac: c.agents) {
			if (ac.share <= 0.0f) {
				continue;                          // α = 0：完全不管对方
			}
			Vector relVel = ShareRelativeVelocity(candidate, ac.myOldVel, ac.otherVel, ac.share);
			float t = TimeToCollision(ac.relPos, relVel, ac.radius);
			if (t < c.agentHorizon) {
				tc = std::min(tc, t);
			}
		}

		for (const auto &oc: c.obstacles) {
			float t = TimeToCollisionSegment(myPos, candidate, oc.radius, oc.a, oc.b);
			if (t < c.obstacleHorizon) {
				tc = std::min(tc, t);
			}
		}
		return tc;
	}


	// ---------------------------------------------------------------------------
	// 选速度
	// ---------------------------------------------------------------------------
	std::vector<Velocity> SampleVelocities(const Velocity &prefV, float maxSpeed, int n, std::mt19937 &rng) {
		std::vector<Velocity> candidates;
		candidates.reserve(n + 1);
		// v_pref 本身作为第一个候选：周围没人时它一定被选中，agent 精确地走自己想走的速度
		candidates.push_back(prefV);

		// 在半径为 maxSpeed 的圆盘里均匀采样。半径取 sqrt(U)，否则样本会挤在圆心附近。
		std::uniform_real_distribution<float> unit(0.0f, 1.0f);
		for (int k = 0; k < n; k++) {
			float r = maxSpeed * std::sqrt(unit(rng));
			float theta = 2.0f * static_cast<float>(M_PI) * unit(rng);
			candidates.emplace_back(r * std::cos(theta), r * std::sin(theta));
		}
		return candidates;
	}


	Velocity MinPenaltyVelocity(const Point &myPos, const Velocity &prefV, const std::vector<Velocity> &candidates,
								const Constraints &c, float penaltyWeight) {
		Velocity best = prefV;
		float bestPenalty = INF;
		for (const auto &v: candidates) {
			float tc = EarliestCollision(myPos, v, c);
			float safety = (tc == INF) ? 0.0f : penaltyWeight / std::max(tc, CN_EPS);
			float p = safety + (prefV - v).EuclideanNorm();
			if (p < bestPenalty) {
				bestPenalty = p;
				best = v;
			}
		}
		return best;
	}


	bool ClosestFreeVelocity(const Point &myPos, const Velocity &prefV, const std::vector<Velocity> &candidates,
							 const Constraints &c, Velocity &result) {
		bool found = false;
		float bestDist = INF;
		for (const auto &v: candidates) {
			float d = (prefV - v).SquaredEuclideanNorm();
			if (d >= bestDist) {
				continue;                          // 比已找到的更远，不用算碰撞时间了（省时间）
			}
			if (EarliestCollision(myPos, v, c) == INF) {
				bestDist = d;
				result = v;
				found = true;
			}
		}
		return found;
	}
}
