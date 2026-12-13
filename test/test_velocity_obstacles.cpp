// velocity_obstacles 的单元测试。每个例子都可以在纸上手算出答案。
// 运行：./build_log/test_velocity_obstacles

#include "velocity_obstacles.h"

#include <cmath>
#include <iostream>
#include <limits>
#include <string>

static int failures = 0;

static void check(const std::string &name, float got, float expected) {
	bool ok = (std::isinf(expected) && std::isinf(got)) || std::fabs(got - expected) < 1e-4f;
	std::cout << (ok ? "[PASS] " : "[FAIL] ") << name << "  got " << got << ", expected " << expected << "\n";
	if (!ok) failures++;
}

int main() {
	const float INF = std::numeric_limits<float>::infinity();

	// 1. 正面接近：对方在右边 10 处，自己以速度 1 向右，R = 1。
	//    距离从 10 缩到 1 需要 9 秒。
	check("head-on", vo::TimeToCollision(Point(10, 0), Point(1, 0), 1.0f), 9.0f);

	// 2. 速度加倍：同样的距离，速度 2，需要 4.5 秒。
	check("head-on, double speed", vo::TimeToCollision(Point(10, 0), Point(2, 0), 1.0f), 4.5f);

	// 3. 正在远离：自己向左走，永远碰不上。
	check("moving away", vo::TimeToCollision(Point(10, 0), Point(-1, 0), 1.0f), INF);

	// 4. 垂直方向运动：自己向上走，和对方的距离只会变大。
	check("perpendicular", vo::TimeToCollision(Point(10, 0), Point(0, 1), 1.0f), INF);

	// 5. 相对静止。
	check("no relative motion", vo::TimeToCollision(Point(10, 0), Point(0, 0), 1.0f), INF);

	// 6. 已经重叠（距离 0.5 < R = 1），而且还在靠近：碰撞就是现在。
	check("overlapping, approaching", vo::TimeToCollision(Point(0.5f, 0), Point(1, 0), 1.0f), 0.0f);

	// 6b. 已经重叠，但正在分开：不会更糟，当作碰不上。
	check("overlapping, separating", vo::TimeToCollision(Point(0.5f, 0), Point(-1, 0), 1.0f), INF);

	// 7. 擦肩而过：对方在 (10, 2)，自己沿 x 轴走，最近距离 2 > R = 1。
	check("miss", vo::TimeToCollision(Point(10, 2), Point(1, 0), 1.0f), INF);

	// 8. 刚好擦边：对方在 (10, 1)，最近距离正好 1 = R，在 t = 10 时刚好接触。
	check("tangent", vo::TimeToCollision(Point(10, 1), Point(1, 0), 1.0f), 10.0f);

	// 9. 斜着撞：对方在 (3, 4)（距离 5），自己朝对方方向以速度 1 移动，R = 1。
	//    方向 (0.6, 0.8)，距离从 5 缩到 1 需要 4 秒。
	check("diagonal head-on", vo::TimeToCollision(Point(3, 4), Point(0.6f, 0.8f), 1.0f), 4.0f);

	// ---------------- 圆盘对线段 ----------------
	// 线段从 (0, -5) 到 (0, 5)：一堵竖着的墙，在 x = 0 处。圆盘半径 1。

	// 10. 正面撞墙中间：圆心在 (-10, 0)，向右速度 1。圆盘边缘要走 10 - 1 = 9 才碰到墙。
	check("segment: hit middle", vo::TimeToCollisionSegment(Point(-10, 0), Point(1, 0), 1.0f, Point(0, -5), Point(0, 5)), 9.0f);

	// 11. 从另一侧撞：圆心在 (10, 0)，向左。同样 9 秒。
	check("segment: hit from other side", vo::TimeToCollisionSegment(Point(10, 0), Point(-1, 0), 1.0f, Point(0, -5), Point(0, 5)), 9.0f);

	// 12. 平行于墙走：永远碰不上。
	check("segment: parallel", vo::TimeToCollisionSegment(Point(-10, 0), Point(0, 1), 1.0f, Point(0, -5), Point(0, 5)), INF);

	// 13. 背离墙走。
	check("segment: moving away", vo::TimeToCollisionSegment(Point(-10, 0), Point(-1, 0), 1.0f, Point(0, -5), Point(0, 5)), INF);

	// 14. 从墙的上方经过：圆心 y = 7，墙顶端在 y = 5，最近距离 2 > 半径 1，碰不上。
	check("segment: pass above", vo::TimeToCollisionSegment(Point(-10, 7), Point(1, 0), 1.0f, Point(0, -5), Point(0, 5)), INF);

	// 15. 撞上端点：圆心 y = 5.5，沿 x 方向走，会擦到端点 (0, 5)。
	//     圆心要走到离 (0, 5) 距离为 1 的地方：x = -sqrt(1 - 0.25) = -0.8660，用时 10 - 0.8660 = 9.1340。
	check("segment: hit endpoint", vo::TimeToCollisionSegment(Point(-10, 5.5f), Point(1, 0), 1.0f, Point(0, -5), Point(0, 5)), 9.1340f);

	// 16. 已经贴着墙（距离 0.5 < 1），还在往墙里走：0。
	check("segment: overlapping, approaching", vo::TimeToCollisionSegment(Point(-0.5f, 0), Point(1, 0), 1.0f, Point(0, -5), Point(0, 5)), 0.0f);

	// 17. 已经贴着墙，但正在离开：无穷大。
	check("segment: overlapping, leaving", vo::TimeToCollisionSegment(Point(-0.5f, 0), Point(-1, 0), 1.0f, Point(0, -5), Point(0, 5)), INF);

	// 18. 斜着撞墙：圆心 (-10, 0)，速度 (0.6, 0.8)。法向速度 0.6，走 9 需要 15 秒；
	//     那时 y = 0.8 * 15 = 12，已经超过墙的顶端 5，所以碰不上中间部分，也碰不上端点（离得太远）。
	check("segment: diagonal, misses", vo::TimeToCollisionSegment(Point(-10, 0), Point(0.6f, 0.8f), 1.0f, Point(0, -5), Point(0, 5)), INF);

	// ---------------- 广义 RVO 的份额 α ----------------
	// 我的旧速度 (1, 0)，对方速度 (-1, 0)，候选速度 (0.5, 0.5)

	// 19. α = 1（VO）：相对速度 = v' - v_other = (1.5, 0.5)
	{
		Vector r = vo::ShareRelativeVelocity(Point(0.5f, 0.5f), Point(1, 0), Point(-1, 0), 1.0f);
		check("share 1 (VO): x", r.X(), 1.5f);
		check("share 1 (VO): y", r.Y(), 0.5f);
	}

	// 20. α = 0.5（RVO）：相对速度 = 2v' - v_old - v_other = (1 - 1 + 1, 1 - 0 - 0) = (1, 1)
	{
		Vector r = vo::ShareRelativeVelocity(Point(0.5f, 0.5f), Point(1, 0), Point(-1, 0), 0.5f);
		check("share 0.5 (RVO): x", r.X(), 1.0f);
		check("share 0.5 (RVO): y", r.Y(), 1.0f);
	}

	// 21. α = 0.25：w = v'/0.25 - 3·v_old = (2 - 3, 2) = (-1, 2)，相对速度 = w - v_other = (0, 2)
	{
		Vector r = vo::ShareRelativeVelocity(Point(0.5f, 0.5f), Point(1, 0), Point(-1, 0), 0.25f);
		check("share 0.25: x", r.X(), 0.0f);
		check("share 0.25: y", r.Y(), 2.0f);
	}

	// ---------------- EarliestCollision：份额 0 和时间范围 ----------------
	// 对方静止在 (10, 0)，半径之和 1，我在原点，候选速度 (1, 0)：VO 下 9 秒后碰撞。
	{
		vo::Constraints c;
		vo::AgentConstraint ac;
		ac.relPos = Point(10, 0);
		ac.otherVel = Point(0, 0);
		ac.myOldVel = Point(1, 0);
		ac.radius = 1.0f;
		ac.share = 1.0f;
		ac.otherId = 1;
		c.agents.push_back(ac);

		// 22. 没有时间范围：9 秒
		check("earliest: no horizon", vo::EarliestCollision(Point(0, 0), Point(1, 0), c), 9.0f);

		// 23. 时间范围 10 秒：9 < 10，算碰撞
		c.agentHorizon = 10.0f;
		check("earliest: horizon 10", vo::EarliestCollision(Point(0, 0), Point(1, 0), c), 9.0f);

		// 24. 时间范围 5 秒：9 秒后的碰撞不算
		c.agentHorizon = 5.0f;
		check("earliest: horizon 5", vo::EarliestCollision(Point(0, 0), Point(1, 0), c), INF);

		// 25. 份额 0：完全不管对方
		c.agentHorizon = INF;
		c.agents[0].share = 0.0f;
		check("earliest: share 0 skipped", vo::EarliestCollision(Point(0, 0), Point(1, 0), c), INF);
	}

	// ---------------- ClosestFreeVelocity ----------------
	// 对方静止在 (2, 0)，半径之和 1。v_pref = (1, 0) 会撞上。
	{
		vo::Constraints c;
		vo::AgentConstraint ac;
		ac.relPos = Point(2, 0);
		ac.otherVel = Point(0, 0);
		ac.myOldVel = Point(0, 0);
		ac.radius = 1.0f;
		ac.share = 1.0f;
		ac.otherId = 1;
		c.agents.push_back(ac);

		// 26. 候选：v_pref (1,0) 会撞；(0.7, 0.7) 斜着走会擦到（离对方最近距离约 1.41 > 1，其实不撞）；
		//     (0, 1) 向上走不撞。离 v_pref 最近的自由速度是 (0.7, 0.7)。
		std::vector<Velocity> cand = {Point(1, 0), Point(0.7f, 0.7f), Point(0, 1)};
		Velocity out;
		bool ok = vo::ClosestFreeVelocity(Point(0, 0), Point(1, 0), cand, c, out);
		check("closest free: found", ok ? 1.0f : 0.0f, 1.0f);
		check("closest free: x", out.X(), 0.7f);
		check("closest free: y", out.Y(), 0.7f);

		// 27. 所有候选都会撞：返回 false（NONE）
		std::vector<Velocity> blocked = {Point(1, 0), Point(0.5f, 0)};
		check("closest free: NONE", vo::ClosestFreeVelocity(Point(0, 0), Point(1, 0), blocked, c, out) ? 1.0f : 0.0f, 0.0f);
	}

	std::cout << (failures == 0 ? "\nAll tests passed.\n" : "\nSome tests FAILED.\n");
	return failures == 0 ? 0 : 1;
}
