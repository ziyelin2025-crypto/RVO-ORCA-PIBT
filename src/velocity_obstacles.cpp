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
			// 用一个很小的容差判断“还在靠近”：正好沿切向移动（b ≈ 0）的速度算作不靠近，
			// 否则精确求解在“半平面边界”上找到的点会因为浮点误差被误判
			return (b > 1e-6f) ? 0.0f : INF;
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
			return (vel.ScalarProduct(toClosest) > 1e-6f) ? 0.0f : INF;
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
			// 只有圆心离直线的距离大于半径时，“碰到中间部分”才有意义。
			// 如果 |d0| <= radius（圆盘已经碰到这条无限长的直线，但旁边没有线段——上面已经排除了重叠），
			// 它要碰到线段，只能先碰到端点，交给下面的端点检查；否则这里会算出一个负的时间（bug）。
			if (d0 > radius && vn < 0.0f) {
				t = (d0 - radius) / (-vn);
			} else if (d0 < -radius && vn > 0.0f) {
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


	// ---------------------------------------------------------------------------
	// 精确求解：几何候选点
	// ---------------------------------------------------------------------------

	namespace {
		struct Line {      // 直线：过点 p，方向 d（单位向量）
			Point p;
			Vector d;
		};
		struct Circle {    // 圆：圆心 c，半径 r
			Point c;
			float r;
		};

		Vector Rotate(const Vector &v, float ang) {
			float cs = std::cos(ang), sn = std::sin(ang);
			return Vector(v.X() * cs - v.Y() * sn, v.X() * sn + v.Y() * cs);
		}

		// 速度空间里，一个“以 apex 为顶点、朝着圆盘（圆心 center、半径 R）”的锥的两条边
		void AddConeLegs(const Point &apex, const Point &center, float R, std::vector<Line> &lines) {
			float dist = center.EuclideanNorm();
			if (dist <= R + CN_EPS) {
				return;
			}
			Vector dir = center / dist;
			float half = std::asin(std::min(1.0f, R / dist));
			lines.push_back({apex, Rotate(dir, half)});
			lines.push_back({apex, Rotate(dir, -half)});
		}

		void ProjectOnLine(const Point &q, const Line &l, std::vector<Point> &out) {
			float t = (q - l.p).ScalarProduct(l.d);
			out.push_back(l.p + l.d * t);
		}

		void ProjectOnCircle(const Point &q, const Circle &c, std::vector<Point> &out) {
			Vector v = q - c.c;
			float n = v.EuclideanNorm();
			if (n < CN_EPS) {
				out.push_back(c.c + Vector(c.r, 0.0f));
			} else {
				out.push_back(c.c + v * (c.r / n));
			}
		}

		void IntersectLines(const Line &a, const Line &b, std::vector<Point> &out) {
			float det = a.d.X() * b.d.Y() - a.d.Y() * b.d.X();
			if (std::fabs(det) < 1e-9f) {
				return;   // 平行
			}
			Vector w = b.p - a.p;
			float t = (w.X() * b.d.Y() - w.Y() * b.d.X()) / det;
			out.push_back(a.p + a.d * t);
		}

		void IntersectLineCircle(const Line &l, const Circle &c, std::vector<Point> &out) {
			// |l.p + t·d − c|² = r²，d 是单位向量
			Vector f = l.p - c.c;
			float b = f.ScalarProduct(l.d);
			float cc = f.SquaredEuclideanNorm() - c.r * c.r;
			float disc = b * b - cc;
			if (disc < 0.0f) {
				// 锥的边和截断圆正好相切（理论上 disc = 0），浮点误差会让它变成一个很小的负数。
				// 这个切点正是“边”和“圆弧”的连接点，是重要的候选点，不能丢：近似相切时取垂足。
				if (-disc < 1e-6f + 1e-3f * c.r * c.r) {
					out.push_back(l.p + l.d * (-b));
				}
				return;
			}
			float sq = std::sqrt(disc);
			out.push_back(l.p + l.d * (-b - sq));
			out.push_back(l.p + l.d * (-b + sq));
		}

		void IntersectCircles(const Circle &a, const Circle &b, std::vector<Point> &out) {
			Vector d = b.c - a.c;
			float dist = d.EuclideanNorm();
			if (dist < CN_EPS || dist > a.r + b.r || dist < std::fabs(a.r - b.r)) {
				return;
			}
			float x = (dist * dist + a.r * a.r - b.r * b.r) / (2.0f * dist);
			float h2 = a.r * a.r - x * x;
			float h = std::sqrt(std::max(0.0f, h2));
			Vector u = d / dist;
			Point m = a.c + u * x;
			Vector perp(-u.Y(), u.X());
			out.push_back(m + perp * h);
			out.push_back(m - perp * h);
		}
	}


	bool ClosestFreeVelocityExact(const Point &myPos, const Velocity &prefV, const Constraints &c,
								  float vMin, float vMax, Velocity &result) {
		std::vector<Line> lines;
		std::vector<Circle> circles;

		// --- 可行速度集的边界：vMax 圆、vMin 圆 ---
		circles.push_back({Point(0.0f, 0.0f), vMax});
		if (vMin > 0.0f) {
			circles.push_back({Point(0.0f, 0.0f), vMin});
		}

		// --- 每个 agent 约束的边界 ---
		// 相对速度空间里的截断 VO：顶点在原点，两条边是到圆盘（圆心 p、半径 R）的切线，
		// 截断处是圆（圆心 p/τ、半径 R/τ）。
		// 份额 α 把它映射到我的速度空间：v' = α·u + c0，c0 = α·v_other + (1−α)·v_old。
		// 所以只是缩放 α 倍再平移到 c0，边界还是“两条直线 + 一个圆”。
		for (const auto &ac: c.agents) {
			if (ac.share <= 0.0f) {
				continue;
			}
			float a = ac.share;
			Point c0 = ac.otherVel * a + ac.myOldVel * (1.0f - a);
			float dist = ac.relPos.EuclideanNorm();
			if (dist <= ac.radius) {
				// 已经重叠：禁止区域是“还在靠近”的半平面，边界是过 c0、垂直于 relPos 的直线
				if (dist > CN_EPS) {
					Vector n = ac.relPos / dist;
					lines.push_back({c0, Vector(-n.Y(), n.X())});
				}
				continue;
			}
			AddConeLegs(c0, ac.relPos, ac.radius, lines);   // 锥边方向不受缩放影响
			if (c.agentHorizon < std::numeric_limits<float>::infinity()) {
				float T = c.agentHorizon;
				circles.push_back({c0 + ac.relPos * (a / T), ac.radius * a / T});
			}
		}

		// --- 每条障碍边的边界（障碍永远是 VO，顶点在原点） ---
		for (const auto &oc: c.obstacles) {
			Point ra = oc.a - myPos, rb = oc.b - myPos;
			// 到两个端点圆盘的切线
			AddConeLegs(Point(0.0f, 0.0f), ra, oc.radius, lines);
			AddConeLegs(Point(0.0f, 0.0f), rb, oc.radius, lines);
			// 已经重叠：边界是过原点、垂直于“到最近点方向”的直线
			Vector seg = rb - ra;
			float segLenSq = seg.SquaredEuclideanNorm();
			float s = (segLenSq < CN_EPS) ? 0.0f : (Point(0.0f, 0.0f) - ra).ScalarProduct(seg) / segLenSq;
			s = std::max(0.0f, std::min(1.0f, s));
			Point closest = ra + seg * s;
			float cd = closest.EuclideanNorm();
			if (cd <= oc.radius && cd > CN_EPS) {
				Vector n = closest / cd;
				lines.push_back({Point(0.0f, 0.0f), Vector(-n.Y(), n.X())});
			}
			// 截断处：“胶囊形”（线段 ⊕ 圆盘）缩小 1/T 倍：两个端点圆 + 两条平移的边
			if (c.obstacleHorizon < std::numeric_limits<float>::infinity()) {
				float T = c.obstacleHorizon;
				circles.push_back({ra / T, oc.radius / T});
				circles.push_back({rb / T, oc.radius / T});
				if (segLenSq >= CN_EPS) {
					Vector d = seg / std::sqrt(segLenSq);
					Vector n(-d.Y(), d.X());
					lines.push_back({(ra + n * oc.radius) / T, d});
					lines.push_back({(ra - n * oc.radius) / T, d});
				}
			}
			// 障碍边本身所在直线方向的“边”：锥在两个端点圆盘之间的那一段，用过原点、方向为 ra / rb 的线覆盖
		}

		// --- 候选点 ---
		std::vector<Point> cand;
		cand.push_back(prefV);
		for (const auto &l: lines) ProjectOnLine(prefV, l, cand);
		for (const auto &ci: circles) ProjectOnCircle(prefV, ci, cand);
		for (size_t i = 0; i < lines.size(); i++)
			for (size_t j = i + 1; j < lines.size(); j++)
				IntersectLines(lines[i], lines[j], cand);
		for (const auto &l: lines)
			for (const auto &ci: circles)
				IntersectLineCircle(l, ci, cand);
		for (size_t i = 0; i < circles.size(); i++)
			for (size_t j = i + 1; j < circles.size(); j++)
				IntersectCircles(circles[i], circles[j], cand);

		// --- 检查 ---
		// 候选点正好落在边界上（碰撞时间正好等于 τ，或者正好相切）。
		// 检查时把半径缩小 1 mm、时间范围缩短一点点，让“正好在边界上”的点算作自由。
		const float tol = 1e-3f;
		Constraints check = c;
		for (auto &ac: check.agents) ac.radius = std::max(0.0f, ac.radius - tol);
		for (auto &oc: check.obstacles) oc.radius = std::max(0.0f, oc.radius - tol);
		check.agentHorizon -= tol;
		check.obstacleHorizon -= tol;

		// 按离 v_pref 的距离排序，从近到远检查，第一个合格的就是答案
		std::sort(cand.begin(), cand.end(), [&](const Point &x, const Point &y) {
			return (x - prefV).SquaredEuclideanNorm() < (y - prefV).SquaredEuclideanNorm();
		});
		for (const auto &v: cand) {
			float sp = v.EuclideanNorm();
			if (sp > vMax + tol || sp < vMin - tol) {
				continue;   // 不在圆环里
			}
			if (EarliestCollision(myPos, v, check) == INF) {
				result = v;
				return true;
			}
		}
		return false;
	}
}
