"""Parallel multi-shape / multi-strategy YOLO-blind opponent benchmark (A, A2, F, G, H, I, J)."""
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


def build_opponent_suite(duration_s: float = 180.0, seeds_per_opp: int = 8) -> List[Tuple[str, ScenarioConfig]]:
    """Build deterministic 1v1 multi-opponent YOLO-blind competition suite across 4 realistic archetypes."""
    opp_groups = [
        ("opp_wedge_blind", "official_cluster", "opp_wedge_blind"),
        ("opp_plow_blind", "official_cluster", "opp_plow_blind"),
        ("opp_collector_blind", "official_cluster", "opp_collector_blind"),
        ("opp_stuck_mid_blind", "official_cluster", "opp_stuck_mid_blind"),
    ]
    cases: List[Tuple[str, ScenarioConfig]] = []
    idx = 0
    for grp, layout, prof in opp_groups:
        for i in range(seeds_per_opp):
            team = TEAM_RED if (i % 2 == 0) else TEAM_BLUE
            start_zone = (i % 4) + 1
            sc = ScenarioConfig(
                team=team,
                start_zone=start_zone,
                max_materials_per_trip=1,
                layout=layout,
                profile_name=prof,
                seed=800 + idx * 19,
                duration_s=duration_s,
            )
            cases.append((grp, sc))
            idx += 1
    return cases


def _run_one(args: Tuple[str, str, ScenarioConfig]) -> Dict[str, Any]:
    strat, grp, sc = args
    rep = TacticalSilSimulator(sc, strategy_code=strat).run()
    opp_cols = sum(1 for v in rep.violations if v.code == "OPPONENT_COLLISION")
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
        "backout_count": rep.backout_count,
        "escape_count": rep.escape_count,
        "opp_collisions": opp_cols,
        "cyan_in_zone": rep.cyan_in_zone,
        "wrong_half_blocks": rep.wrong_half_blocks,
        "hard_violations": [v.code for v in rep.hard_violations],
    }


def summarize_rows(rows: List[Dict[str, Any]]) -> Dict[str, Any]:
    n = len(rows)
    scores = [r["true_score"] for r in rows]
    fg_ok = sum(1 for r in rows if r["first_green_legal"])
    fg_ts = [r["first_green_time_s"] for r in rows if r["first_green_time_s"] is not None]
    viol_counts = Counter(c for r in rows for c in r["hard_violations"])
    return {
        "runs": n,
        "avg_score": round(statistics.mean(scores), 1),
        "median_score": round(statistics.median(scores), 1),
        "max_score": max(scores),
        "zero_runs": sum(1 for s in scores if s == 0),
        "first_green_rate": round(100.0 * fg_ok / n, 1),
        "avg_first_green_s": round(statistics.mean(fg_ts), 1) if fg_ts else None,
        "avg_g": round(statistics.mean(r["scored_green"] for r in rows), 2),
        "avg_b": round(statistics.mean(r["scored_black"] for r in rows), 2),
        "avg_o": round(statistics.mean(r["scored_orange"] for r in rows), 2),
        "avg_trips": round(statistics.mean(r["trips_to_drop"] for r in rows), 2),
        "avg_backout": round(statistics.mean(r["backout_count"] for r in rows), 1),
        "avg_opp_col": round(statistics.mean(r["opp_collisions"] for r in rows), 1),
        "cyan_zone_runs": sum(1 for r in rows if r["cyan_in_zone"] > 0),
        "hard_violation_runs": sum(1 for r in rows if r["hard_violations"]),
        "hard_viol_counts": dict(viol_counts),
    }


def save_opponent_snapshots(out_dir: Path) -> None:
    from .visualizer import save_snapshot_png

    out_dir.mkdir(parents=True, exist_ok=True)
    # 1) Mid-match t=8s snapshot of sharp-wedge blitz splitting the 20-block cluster apart!
    sc_wedge = ScenarioConfig(
        team=TEAM_RED,
        start_zone=1,
        layout="official_cluster",
        profile_name="opp_wedge_blind",
        seed=800,
        duration_s=8.0,
    )
    sim_w = TacticalSilSimulator(sc_wedge, strategy_code="G")
    snaps_w = []
    sim_w.run(on_frame=lambda s, sn: (snaps_w.clear(), snaps_w.append(sn), True)[-1])
    if snaps_w:
        p = out_dir / "snap_opp_wedge_blitz_8s.png"
        save_snapshot_png(sim_w, snaps_w[0], p)
        print(f"  Saved 8s wedge blitz snapshot -> {p}")

    # 2) Full 180s snapshots of Strategy I (F + A2 Runway+ClosedDrop+PreChk) vs wedge/plow/stuck_mid!
    for prof, fname in (
        ("opp_wedge_blind", "snap_I_vs_wedge_blind.png"),
        ("opp_plow_blind", "snap_I_vs_plow_blind.png"),
        ("opp_stuck_mid_blind", "snap_I_vs_stuck_mid_blind.png"),
    ):
        sc = ScenarioConfig(
            team=TEAM_RED,
            start_zone=1,
            layout="official_cluster",
            profile_name=prof,
            seed=800,
            duration_s=180.0,
        )
        sim = TacticalSilSimulator(sc, strategy_code="I")
        snaps = []
        rep = sim.run(on_frame=lambda s, sn: (snaps.clear(), snaps.append(sn), True)[-1])
        if snaps:
            p = out_dir / fname
            save_snapshot_png(sim, snaps[0], p)
            print(
                f"  Saved {prof} snapshot: I score={rep.true_score} "
                f"G/B/O={rep.scored_green}/{rep.scored_black}/{rep.scored_orange} "
                f"hardV={[v.code for v in rep.hard_violations]} -> {p}"
            )


def main(argv: List[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--strategies", default="A,A2,F,G,H,I,J")
    parser.add_argument("--seeds", type=int, default=8, help="Seeds per opponent type (default: 8 -> 32 seeds total)")
    parser.add_argument("--workers", type=int, default=12)
    parser.add_argument("--duration", type=float, default=180.0)
    parser.add_argument("--json-out", type=Path, default=Path("build/sim/ab_opp_blind.json"))
    parser.add_argument("--snapshots", action="store_true")
    args = parser.parse_args(argv)

    strat_codes = [s.strip().upper() for s in args.strategies.split(",") if s.strip()]
    ensure_sil_library()
    cases = build_opponent_suite(duration_s=args.duration, seeds_per_opp=args.seeds)
    jobs = [(code, grp, sc) for code in strat_codes for grp, sc in cases]
    print(f"Running {len(jobs)} YOLO-blind multi-opponent matches ({len(strat_codes)} strats x {len(cases)} seeds) across {args.workers} workers...")
    t0 = time.perf_counter()

    results: List[Dict[str, Any]] = []
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        for fut in as_completed([pool.submit(_run_one, j) for j in jobs]):
            results.append(fut.result())

    wall = time.perf_counter() - t0
    print(f"Completed {len(results)} matches in {wall:.1f}s!\n")

    hdr = (
        f"{'Strat':6s} {'Name':29s} {'AvgPts':6s} {'Med':5s} {'Max':4s} {'0pt':4s} "
        f"{'1stG%':6s} {'1stGs':6s} {'G/B/O':13s} {'Trips':5s} {'OppC':5s} {'CyanZ':5s} {'HardV':5s}"
    )
    print("=== OVERALL 32-SEED 1v1 MULTI-OPPONENT YOLO-BLIND COMPARISON (0% Opponent YOLO Detection!) ===")
    print(hdr)
    print("-" * len(hdr))
    overall = {}
    for code in strat_codes:
        srows = [r for r in results if r["strategy"] == code]
        sm = summarize_rows(srows)
        overall[code] = sm
        fg_s = f"{sm['avg_first_green_s']:5.1f}" if sm["avg_first_green_s"] is not None else "  N/A"
        gbo = f"{sm['avg_g']:.2f}/{sm['avg_b']:.2f}/{sm['avg_o']:.2f}"
        print(
            f"{code:6s} {STRATEGIES[code].name[:29]:29s} {sm['avg_score']:6.1f} {sm['median_score']:5.1f} "
            f"{sm['max_score']:4d} {sm['zero_runs']:4d} {sm['first_green_rate']:5.1f}% {fg_s:6s} "
            f"{gbo:13s} {sm['avg_trips']:5.2f} {sm['avg_opp_col']:5.1f} {sm['cyan_zone_runs']:5d} {sm['hard_violation_runs']:5d}"
        )
        if sm["hard_viol_counts"]:
            print(f"       hard violations: {sm['hard_viol_counts']}")

    groups = ["opp_wedge_blind", "opp_plow_blind", "opp_collector_blind", "opp_stuck_mid_blind"]
    print("\n=== BREAKDOWN BY OPPONENT ARCHETYPE (Avg Score | 1stG% | HardV) ===")
    ghdr = f"{'Opponent Archetype':21s}" + "".join(f" | {c:18s}" for c in strat_codes)
    print(ghdr)
    print("-" * len(ghdr))
    by_group: Dict[str, Dict[str, Any]] = {}
    for grp in groups:
        by_group[grp] = {}
        cells = []
        for code in strat_codes:
            grows = [r for r in results if r["strategy"] == code and r["group"] == grp]
            sm = summarize_rows(grows)
            by_group[grp][code] = sm
            cells.append(f"{sm['avg_score']:5.1f}p {sm['first_green_rate']:4.0f}% HV={sm['hard_violation_runs']}")
        print(f"{grp:21s}" + "".join(f" | {cell:18s}" for cell in cells))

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
        print("\nSaving multi-opponent YOLO-blind visual snapshots...")
        save_opponent_snapshots(args.json_out.parent)

    return 0


if __name__ == "__main__":
    sys.exit(main())
