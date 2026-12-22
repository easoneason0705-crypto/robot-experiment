"""Five independent evaluation streams for fixed seed-42 models; NOT retraining."""
import json
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[1]

def evaluate(q, mode, seed, episodes=2500):
    rng = np.random.default_rng(seed)
    states = np.zeros(episodes, dtype=int)
    alive = np.ones(episodes, dtype=bool)
    returns = np.zeros(episodes)
    lengths = np.zeros(episodes, dtype=int)
    holes = np.array([5, 7, 11, 12])
    for _ in range(100):
        ids = np.flatnonzero(alive)
        if not len(ids):
            break
        s = states[ids]
        a = q[s].argmax(axis=1)
        if mode == 'stochastic':
            a = (a + rng.integers(-1, 2, size=len(ids))) % 4
        r, c = s // 4, s % 4
        r = np.clip(r + (a == 1) - (a == 3), 0, 3)
        c = np.clip(c + (a == 2) - (a == 0), 0, 3)
        n = r * 4 + c
        states[ids] = n
        lengths[ids] += 1
        returns[ids] += (n == 15).astype(float)
        if mode == 'weighted':
            returns[ids] -= .01 + .08 * np.isin(n, [6, 10])
        alive[ids] = (n != 15) & ~np.isin(n, holes)
    win = states == 15
    return dict(success_rate=float(win.mean()), mean_success_steps=float(lengths[win].mean()) if win.any() else None, mean_return=float(returns.mean()))

def main():
    seeds = [0, 1, 2, 3, 42]
    out = dict(protocol='fixed trained seed-42 models; independent evaluation RNG seeds, no retraining', seeds=seeds, episodes_per_seed=2500, horizon=100, std_ddof=1, results={})
    for mode in ('deterministic', 'stochastic', 'weighted'):
        out['results'][mode] = {}
        for algo in ('q_learning', 'sarsa', 'expected_sarsa', 'value_iteration'):
            q = np.load(ROOT / 'artifacts/models' / f'{mode}_{algo}.npy')
            runs = [dict(seed=seed, **evaluate(q, mode, seed)) for seed in seeds]
            aggregate = {metric: dict(mean=float(np.mean([r[metric] for r in runs])), std=float(np.std([r[metric] for r in runs], ddof=1))) for metric in ('success_rate', 'mean_success_steps', 'mean_return')}
            out['results'][mode][algo] = dict(runs=runs, aggregate=aggregate)
    path = ROOT / 'artifacts/metrics/multi_seed_summary.json'
    path.write_text(json.dumps(out, indent=2), encoding='utf-8')
    print(path)

if __name__ == '__main__':
    main()
