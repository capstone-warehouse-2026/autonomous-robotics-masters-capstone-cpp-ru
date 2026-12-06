#!/usr/bin/env python3
"""Сводка исходов по каталогам результатов: успех/доставки по профилю и семейству."""
import json, sys, glob, os, collections
for d in sys.argv[1:]:
    rows = collections.defaultdict(list)
    for f in sorted(glob.glob(os.path.join(d, "s*-C?.json"))):
        name = os.path.basename(f)[:-5]
        fam, prof = name[:2].upper(), name[-2:]
        r = json.load(open(f))
        rows[(fam, prof)].append((name, r))
    print(f"## {d}  ({sum(len(v) for v in rows.values())} прогонов)")
    print("| Семейство | Профиль | Прогонов | Успех 6/6 | Доставлено/выпущено | Столкновений | Причины сбоев |")
    print("|---|---|---:|---:|---:|---:|---|")
    for (fam, prof), v in sorted(rows.items()):
        ok = sum(1 for _, r in v if r.get("terminal") == "episode_completed" and r.get("delivered") == r.get("released") == 6 and not r.get("collision_count"))
        dl = sum(r.get("delivered") or 0 for _, r in v); rl = sum(r.get("released") or 0 for _, r in v)
        col = sum(r.get("collision_count") or 0 for _, r in v)
        reasons = collections.Counter((r.get("reason") or r.get("terminal")) for _, r in v if r.get("terminal") != "episode_completed")
        print(f"| {fam} | {prof} | {len(v)} | {ok} | {dl}/{rl} | {col} | {', '.join(f'{k}×{n}' for k, n in reasons.items())} |")
    print()
