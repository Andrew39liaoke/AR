#!/usr/bin/env python3
"""锚点一致性分析（纯标准库，无需 numpy）。

读取真机导出的 NavMeshDebug/<mapID>_align.json（AppCoordinator.recordAlignmentSnapshot 写出的快照列表），
回答三个问题：
  1. 同一时刻被追踪的锚点，用一个重力对齐（yaw + 平移）刚体变换能对得多准？——衡量"地图是否需要非刚性变形"。
  2. 哪些快照里锚点分裂成互不一致的组？——visionOS 逐个锚点推送坐标系修正时会出现。
  3. 每个锚点在相邻快照间的世界坐标跳变——看出修正是"整体一次到位"还是"逐个到达"。

用法：python3 Tools/anchor_consistency.py Data/<dir>/NavMeshDebug/<mapID>_align.json [...]
"""
import json
import math
import statistics as st
import sys


def pos(m):  # column-major 4x4 -> translation
    return (m[12], m[13], m[14])


def apply(m, p):
    return tuple(m[r] * p[0] + m[4 + r] * p[1] + m[8 + r] * p[2] + m[12 + r] for r in range(3))


def fit4(P, Q):
    """把 P（地图坐标）对齐到 Q（世界坐标）的 yaw + 平移最小二乘解，返回变换函数。"""
    n = len(P)
    pc = [sum(p[i] for p in P) / n for i in range(3)]
    qc = [sum(q[i] for q in Q) / n for i in range(3)]
    sxx = sxy = 0.0
    for p, q in zip(P, Q):
        a = (p[0] - pc[0], p[2] - pc[2])
        b = (q[0] - qc[0], q[2] - qc[2])
        sxx += a[0] * b[0] + a[1] * b[1]
        sxy += a[0] * b[1] - a[1] * b[0]
    th = math.atan2(sxy, sxx)
    c, s = math.cos(th), math.sin(th)

    def T(p):
        x, z = p[0] - pc[0], p[2] - pc[2]
        return (c * x - s * z + qc[0], p[1] - pc[1] + qc[1], s * x + c * z + qc[2])

    return T


def pct(v, q):
    v = sorted(v)
    return v[min(len(v) - 1, int(q * len(v)))]


def tracked(sn):
    return [a for a in sn["anchors"] if a.get("worldFromAnchor")]


def pair_consistent(pi, pj, qi, qj, tol=0.05, per_meter=0.01):
    dm, dw = math.dist(pi, pj), math.dist(qi, qj)
    dy = abs((pi[1] - pj[1]) - (qi[1] - qj[1]))
    return abs(dm - dw) < tol + per_meter * dm and dy < tol


def analyze(path):
    snaps = json.load(open(path))
    print(f"== {path}  ({len(snaps)} 个快照)")
    rows, pairs = [], []
    for k, sn in enumerate(snaps):
        an = tracked(sn)
        if len(an) < 3:
            continue
        P = [pos(a["mapFromAnchor"]) for a in an]
        Q = [pos(a["worldFromAnchor"]) for a in an]
        n = len(P)
        # 只用两两一致的多数组做拟合，避免异步更新期的混合状态污染统计
        good = [i for i in range(n) if sum(pair_consistent(P[i], P[j], Q[i], Q[j]) for j in range(n)) >= n / 2]
        split = n - len(good)
        if len(good) >= 3:
            T = fit4([P[i] for i in good], [Q[i] for i in good])
            res = [math.dist(T(P[i]), Q[i]) for i in good]
            span = max(math.hypot(P[i][0] - P[j][0], P[i][2] - P[j][2]) for i in good for j in good)
            rows.append((k, sn["reason"], n, split, max(res), st.median(res), span))
            for i in good:
                for j in good:
                    if i < j:
                        dm = math.dist(P[i], P[j])
                        pairs.append((dm, abs(dm - math.dist(Q[i], Q[j]))))
        if split:
            bad = [an[i]["id"][:8] for i in range(n) if i not in good]
            print(f"  #{k} {sn.get('exportedAt', '')} {sn['reason']}: 追踪 {n} 个，{split} 个与多数组不一致 {bad}")
    if rows:
        mx = [r[4] for r in rows]
        md = [r[5] for r in rows]
        print(f"  一致组刚体拟合：残差中位 {st.median(md):.3f} m；每快照最大残差 中位 {st.median(mx):.3f} / p90 {pct(mx, .9):.3f} / max {max(mx):.3f} m；锚点最大跨度 {max(r[6] for r in rows):.1f} m")
        for lo, hi in [(0, 5), (5, 10), (10, 20), (20, 30), (30, 60)]:
            v = [e for d, e in pairs if lo <= d < hi]
            if v:
                print(f"    间距 {lo:2d}-{hi:2d} m：两两距离畸变 中位 {st.median(v):.3f} / p90 {pct(v, .9):.3f} m (n={len(v)})")

    def W(sn):
        return {a["id"][:8]: pos(a["worldFromAnchor"]) for a in tracked(sn)}

    print("  相邻快照间锚点世界坐标跳变 (>0.3 m)：")
    for k in range(1, len(snaps)):
        wa, wb = W(snaps[k - 1]), W(snaps[k])
        moved = {i: math.dist(wa[i], wb[i]) for i in wa if i in wb and math.dist(wa[i], wb[i]) > 0.3}
        if moved:
            common = sum(1 for i in wa if i in wb)
            print(f"    #{k - 1}->#{k}: {len(moved)}/{common} 个锚点跳变 " + " ".join(f"{i}:{d:.1f}" for i, d in moved.items()))


if __name__ == "__main__":
    for p in sys.argv[1:]:
        analyze(p)
