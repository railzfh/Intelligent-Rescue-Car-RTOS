"""Parallel 40-seed A/B/C/D/E strategy comparison runner on the real asymmetric corral SIL simulator."""
from __future__ import annotations

import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor, as_completed
import json
from pathlib import Path
import statistics
import sys
import time
from typing import Any, Dict, List, Tuple

from maixcam.protocol import TEAM_BLUE, TEAM_RED

from .config import ScenarioConfig
from .firmware_bridge import ensure_sil_library
from .tactics import STRATEGIES, TacticalSilSimulator


def build_40_seed_suite(duration_s: float = 180.0) -> List[Tuple[str, ScenarioConfig]]:
    """Build 40 deterministic competition seeds spanning clean, mild, dirty, adversarial, and cyan-trap."""
    plan = [
        ("official_clean", "official_cluster", "clean", 8),
        ("official_mild", "official_cluster", "mild_real", 8),
        ("official_dirty", "official_cluster", "dirty_stress", 10),
        ("official_opp", "official_cluster", "adversarial_opp", 8),
        ("cyan_trap_dirty", "cyan_trap", "dirty_stress", 6),
    ]
    cases: List[Tuple[str, ScenarioConfig]] = []
    seed_idx = 0
    for grp, layout, profile, count in plan:
        for i in range(count):
            team = TEAM_RED if (i % 2 == 0) else TEAM_BLUE
            start_zone = (i % 4) + 1
            sc = ScenarioConfig(
                team=team,
                start_zone=start_zone,
                max_materials_per_trip=1,
                layout=layout,
                profile_name=profile,
                seed=200 + seed_idx * 13,
                duration_s=duration_s,
            )
            cases.append((grp, sc))
            seed_idx += 1
    return cases


def _run_one(args: Tuple[str, str, ScenarioConfig]) -> Dict[str, Any]:
    strat, grp, sc = args
    rep = TacticalSilSimulator(sc, strategy_code=strat).run()
    return {
        "strategy": strat,
        "group": grp,
        "seed": sc.seed,
        "team": sc.team,
        "zone": sc.start_zone,
        "true_score": rep.true_score,
        "first_green_legal": rep.first_green_legal,
        "first_green_time_s": rep.first_green_time_s,
        "scored_green": rep.scored_green,
        "scored_black": rep.scored_black,
        "scored_orange": rep.scored_orange,
        "trips_to_drop": rep.trips_to_drop,
        "phantom_deliveries": rep.phantom_deliveries,
        "wrong_half_blocks": rep.wrong_half_blocks,
        "stranded_on_ramp": rep.stranded_on_ramp,
        "cyan_in_zone": rep.cyan_in_zone,
        "blocks_in_opp_zone": rep.blocks_in_opp_zone,
        "backout_count": rep.backout_count,
        "escape_count": rep.escape_count,
        "fault_stop_hit": rep.fault_stop_hit,
        "hard_violations": [v.code for v in rep.hard_violations],
        "all_violations": [v.code for v in rep.violations],
        "tactic_events": sum(1 for _, ev in rep.events if ev.startswith("TACTIC:")),
    }


def summarize_rows(rows: List[Dict[str, Any]]) -> Dict[str, Any]:
    n = len(rows)
    scores = [r["true_score"] for r in rows]
    fg_ok = sum(1 for r in rows if r["first_green_legal"])
    fg_ts = [r["first_green_time_s"] for r in rows if r["first_green_time_s"] is not None]
    hard_runs = sum(1 for r in rows if r["hard_violations"])
    cyan_runs = sum(1 for r in rows if r["cyan_in_zone"] > 0)
    viol_counts = Counter(c for r in rows for c in r["hard_violations"])
    return {
        "runs": n,
        "avg_score": round(statistics.mean(scores), 1),
        "median_score": round(statistics.median(scores), 1),
        "max_score": max(scores),
        "zero_score_runs": sum(1 for s in scores if s == 0),
        "first_green_rate": round(100.0 * fg_ok / n, 1),
        "avg_first_green_s": round(statistics.mean(fg_ts), 1) if fg_ts else None,
        "avg_g": round(statistics.mean(r["scored_green"] for r in rows), 2),
        "avg_b": round(statistics.mean(r["scored_black"] for r in rows), 2),
        "avg_o": round(statistics.mean(r["scored_orange"] for r in rows), 2),
        "avg_trips": round(statistics.mean(r["trips_to_drop"] for r in rows), 2),
        "avg_backout": round(statistics.mean(r["backout_count"] for r in rows), 1),
        "avg_escape": round(statistics.mean(r["escape_count"] for r in rows), 1),
        "fault_stops": sum(1 for r in rows if r["fault_stop_hit"]),
        "hard_violation_runs": hard_runs,
        "cyan_zone_runs": cyan_runs,
        "hard_viol_counts": dict(viol_counts),
    }


def save_strategy_snapshots(strategies: List[str], out_dir: Path, seed: int = 200, duration_s: float = 180.0) -> None:
    from .visualizer import save_snapshot_png

    out_dir.mkdir(parents=True, exist_ok=True)
    sc = ScenarioConfig(
        team=TEAM_RED,
        start_zone=1,
        max_materials_per_trip=1,
        layout="official_cluster",
        profile_name="mild_real",
        seed=seed,
        duration_s=duration_s,
    )
    for code in strategies:
        sim = TacticalSilSimulator(sc, strategy_code=code)
        last_snap = []

        def _cb(s, snap):
            if not last_snap:
                last_snap.append(snap)
            else:
                last_snap[0] = snap
            return True

        rep = sim.run(on_frame=_cb)
        if last_snap:
            path = out_dir / f"snap_strategy_{code}.png"
            save_snapshot_png(sim, last_snap[0], path)
            print(
                f"  Snapshot {code} ({STRATEGIES[code].name}): score={rep.true_score} "
                f"G/B/O={rep.scored_green}/{rep.scored_black}/{rep.scored_orange} "
                f"back={rep.backout_count} hardV={len(rep.hard_violations)} -> {path}"
            )


def main(argv: List[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--strategies", default="A,B,C,D,E", help="Comma-separated strategy codes")
    parser.add_argument("--workers", type=int, default=10, help="Parallel worker processes")
    parser.add_argument("--duration", type=float, default=180.0, help="Match duration in seconds")
    parser.add_argument("--json-out", type=Path, default=Path("build/sim/ab_results.json"))
    parser.add_argument("--snapshots", action="store_true", help="Also save final snapshots on official mild seed 200")
    args = parser.parse_args(argv)

    strat_codes = [s.strip().upper() for s in args.strategies.split(",") if s.strip()]
    # Pre-compile shared DLL once in parent process before spawning workers!
    ensure_sil_library()

    cases = build_40_seed_suite(duration_s=args.duration)
    jobs = [(code, grp, sc) for code in strat_codes for grp, sc in cases]
    print(f"Running {len(jobs)} full {args.duration:.0f}s matches ({len(strat_codes)} strategies x {len(cases)} seeds) across {args.workers} workers...")
    t0 = time.perf_counter()

    results: List[Dict[str, Any]] = []
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        futs = [pool.submit(_run_one, j) for j in jobs]
        for fut in as_completed(futs):
            results.append(fut.result())

    wall = time.perf_counter() - t0
    print(f"Completed {len(results)} matches in {wall:.1f}s!\n")

    # Overall summary across all 40 seeds
    overall: Dict[str, Any] = {}
    by_group: Dict[str, Dict[str, Any]] = {}
    groups = ["official_clean", "official_mild", "official_dirty", "official_opp", "cyan_trap_dirty"]

    hdr = (
        f"{'Strat':6s} {'Name':29s} {'AvgPts':6s} {'Med':5s} {'Max':4s} {'0pt':4s} "
        f"{'1stG%':6s} {'1stGs':6s} {'G/B/O':13s} {'Trips':5s} {'Back':5s} {'Esc':4s} {'CyanZ':5s} {'HardV':5s}"
    )
    print("=== OVERALL 40-SEED COMPARISON (Real 160x100 Asymmetric Corral + 20mm Hook + Rotating Squares) ===")
    print(hdr)
    print("-" * len(hdr))
    for code in strat_codes:
        srows = [r for r in results if r["strategy"] == code]
        sm = summarize_rows(srows)
        overall[code] = sm
        fg_s = f"{sm['avg_first_green_s']:5.1f}" if sm["avg_first_green_s"] is not None else "  N/A"
        gbo = f"{sm['avg_g']:.2f}/{sm['avg_b']:.2f}/{sm['avg_o']:.2f}"
        print(
            f"{code:6s} {STRATEGIES[code].name[:29]:29s} {sm['avg_score']:6.1f} {sm['median_score']:5.1f} "
            f"{sm['max_score']:4d} {sm['zero_score_runs']:4d} {sm['first_green_rate']:5.1f}% {fg_s:6s} "
            f"{gbo:13s} {sm['avg_trips']:5.2f} {sm['avg_backout']:5.1f} {sm['avg_escape']:4.1f} "
            f"{sm['cyan_zone_runs']:5d} {sm['hard_violation_runs']:5d}"
        )
        if sm["hard_viol_counts"]:
            print(f"       hard violations: {sm['hard_viol_counts']}")

    print("\n=== BREAKDOWN BY SCENARIO GROUP (Avg Score | 1stG% | HardV runs) ===")
    ghdr = f"{'Group':17s}" + "".join(f" | {c:18s}" for c in strat_codes)
    print(ghdr)
    print("-" * len(ghdr))
    for grp in groups:
        by_group[grp] = {}
        cells = []
        for code in strat_codes:
            grows = [r for r in results if r["strategy"] == code and r["group"] == grp]
            sm = summarize_rows(grows)
            by_group[grp][code] = sm
            cells.append(f"{sm['avg_score']:5.1f}p {sm['first_green_rate']:4.0f}% HV={sm['hard_violation_runs']}")
        print(f"{grp:17s}" + "".join(f" | {cell:18s}" for cell in cells))

    payload = {
        "wall_time_s": round(wall, 2),
        "duration_s": args.duration,
        "seeds": len(cases),
        "strategies": {c: STRATEGIES[c].name for c in strat_codes},
        "overall": overall,
        "by_group": by_group,
        "raw": results,
    }
    args.json_out.parent.mkdir(parents=True, exist_ok=True)
    args.json_out.write_text(json.dumps(payload, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"\nSaved full JSON results to {args.json_out}")

    if args.snapshots:
        print("\nSaving side-by-side snapshots (official_cluster, mild_real, seed=200)...")
        save_strategy_snapshots(strat_codes, args.json_out.parent, seed=200, duration_s=args.duration)

    return 0


if __name__ == "__main__":
    sys.exit(main())
