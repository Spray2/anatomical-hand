"""Rhythm and loudness of the piano course: fits the small network of public/piano/course.js to what was measured.

Input: the lines written by `node tools/piano_course.mjs gather` (each note's situation, its corrections, when and how loud it
sounded). Output: the weights for course.json; the six other corrections stay at zero. The same script asks whether those six
explain wrong and missing notes on exercises it has not seen (`--ask`): on 28 minutes of exercises they did not (NOTES.md).

    python tools/piano_learn.py data.jsonl public/piano/course.json [--ask]
"""
import json
import sys

import numpy as np

HID, OUTS, UNIT_DT, UNIT_KV = 32, 8, 15.0, 0.25          # as in course.js: size of 1 at the output (ms, log)
rng = np.random.default_rng(0)


def read(path):
    rows = []
    for line in open(path):
        try:
            rows.append(json.loads(line))
        except json.JSONDecodeError:                      # last line of a run that was stopped
            pass
    return rows


class Net:
    """inputs -> tanh layer -> outputs, plus a straight path; Adam"""

    def __init__(self, ins, outs, hid=HID):
        self.p = [rng.uniform(-1, 1, (ins, hid)) / np.sqrt(ins), np.zeros((hid, outs)), np.zeros((ins, outs))]
        self.m, self.v, self.t = [0 * p for p in self.p], [0 * p for p in self.p], 0

    def __call__(self, x):
        self.x, self.h = x, np.tanh(x @ self.p[0])
        return self.h @ self.p[1] + x @ self.p[2]

    def learn(self, g, lr, decay):
        gs = [self.x.T @ ((g @ self.p[1].T) * (1 - self.h ** 2)), self.h.T @ g, self.x.T @ g]
        self.t += 1
        for p, g, m, v in zip(self.p, gs, self.m, self.v):
            m += 0.1 * (g - m)
            v += 0.001 * (g * g - v)
            p -= lr * (m / (1 - 0.9 ** self.t) / (np.sqrt(v / (1 - 0.999 ** self.t)) + 1e-8) + decay * p)


def fit(x, y, xv, yv, mask, maskv, epochs=60, lr=2e-3, decay=0.02, clip=1.0):
    """keeps the weights that do best on the exercises held back"""
    net, best = Net(x.shape[1], y.shape[1]), (np.inf, None)
    for e in range(epochs):
        order = rng.permutation(len(x))
        for i in range(0, len(x), 256):
            j = order[i:i + 256]
            net.learn(np.clip(net(x[j]) - y[j], -clip, clip) * mask[j] / len(j), lr * (1 - 0.9 * e / epochs), decay)
        loss = float((np.minimum(np.abs(net(xv) - yv), 3) ** 2 * maskv).sum() / maskv.sum())
        if loss < best[0]:
            best = (loss, [p.copy() for p in net.p])
    net.p = best[1]
    return net, best[0]


def main():
    path, out = sys.argv[1:3]
    rows = read(path)
    ids = sorted({r['e'] for r in rows})
    held = set(rng.permutation(ids)[:len(ids) // 5].tolist())
    data = {False: [], True: []}
    base = {r['e']: np.array(r['y']) for r in rows if r['k'] == 0}
    for r in rows:
        y, notes, n = np.array(r['y']), r['notes'], len(r['notes'])
        ok = np.array([d is not None for d in r['dt']])
        dt = np.array([d or 0 for d in r['dt']], float)
        lr = np.array([np.log(q) if q else 0 for q in r['r']])
        err = (~ok).astype(float)
        for prev, nxt, playing, _, _ in r['wrong']:
            err[prev if prev >= 0 else nxt] += 1
        c = y - base[r['e']] if r['e'] in base else np.zeros_like(y)   # change with respect to the course, for this note and its neighbours
        near = np.zeros((n, 2 * OUTS))
        for hand in (0, 1):
            mine = sorted((i for i in range(n) if notes[i][0] == hand), key=lambda i: notes[i][1])
            for a, b in zip(mine, mine[1:]):
                near[b, :OUTS], near[a, OUTS:] = c[a], c[b]
        data[r['e'] in held].append((np.array(r['x']), np.stack([y[:, 0] + dt / UNIT_DT, y[:, 1] - lr / UNIT_KV], 1), ok, np.stack([dt, lr * 8.686], 1), np.minimum(err, 2), np.hstack([c, near])))
    (x, y, ok, _, e, c), (xv, yv, okv, now, ev, cv) = ([np.concatenate(k) for k in zip(*data[h])] for h in (False, True))
    print(f'{len(ids)} exercises, {len(x)} notes; held back: {len(held)}, {len(xv)}')
    if '--ask' in sys.argv:
        one, two = np.ones((len(x), 1)), np.ones((len(xv), 1))
        a = np.mean([fit(x, e[:, None], xv, ev[:, None], one, two, lr=1e-3)[1] for _ in range(3)])
        b = np.mean([fit(np.hstack([x, c]), e[:, None], np.hstack([xv, cv]), ev[:, None], one, two, lr=1e-3)[1] for _ in range(3)])
        print(f'errors per note, held back: variance {np.var(ev):.4f}; left by the situation {a:.4f}; by situation and corrections {b:.4f}')
    net, _ = fit(x, y, xv, yv, ok[:, None] * 1.0, okv[:, None] * 1.0)
    left = (net(xv) - yv)[okv] * [UNIT_DT, UNIT_KV * 8.686]
    print('rms on the exercises held back: %.1f ms, %.1f dB as played; %.1f ms, %.1f dB expected now' % (*np.sqrt((now[okv] ** 2).mean(0)), *np.sqrt((left ** 2).mean(0))))
    w0, w1, w2 = net.p
    full1, full2 = np.zeros((OUTS, HID)), np.zeros((OUTS, x.shape[1]))
    full1[:2], full2[:2] = w1.T, w2.T
    weights = np.concatenate([w0.T.ravel(), full1.ravel(), full2.ravel()])
    json.dump({'hidden': HID, 'exercises': len(ids), 'weights': [round(float(v), 5) for v in weights]}, open(out, 'w'), separators=(',', ':'))


main()
