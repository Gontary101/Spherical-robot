"""Generate a standalone replay from the shared-sweep archive, with no simulator."""
import argparse
import json
from pathlib import Path
import sys
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from audit_sweeps import evaluate, read

VIEW = [
    ('long/night', 'Ronde de nuit', 'Dernière mise à jour', 'Après trois correspondances entre lieux, la version de la carte change à 113,4 puis 124,8 s. Au dernier point, l’erreur augmente de 9,91 à 86,08 mm. La grille de fond montre la carte obtenue en fin d’essai.', 124.9),
    ('long/market', 'Marché', 'Arrivée au second objectif', 'Seul trajet long de cette série mené à son terme. L’erreur de position représente la distance entre la position du centre dans le simulateur et celle sur la carte. La distance restante à l’objectif est une autre grandeur.', None),
    ('long/passage', 'Tournée', 'Fin de la fenêtre', 'Le robot se déplace sur une portion de la tournée. L’essai s’arrête à 125 s après une étape sur vingt. L’écart mesuré sur cette portion ne prédit pas celui du parcours complet.', None),
    ('long/turn', 'Avant réglage', 'Choc avant validation', 'Le mât bascule de 1° en roulis pendant le premier virage. La surveillance est encore désactivée. Le filtre apprend ensuite une partie du changement sans signaler de choc.', 4.7),
    ('one', 'Mât fixe', 'Première correction', 'Le décalage initial vaut +0,45° en roulis et −0,30° en tangage. Les points destinés à la navigation partagent les distances, le bruit et les horodatages du filtre.', 12.3),
    ('passive', 'Choc sans arrêt', 'Choc de 1°', 'Le mât bascule vers l’avant à 13 s. La calibration qui convenait juste avant ce choc aggrave ensuite l’erreur verticale sur les obstacles proches.', 13.),
    ('edge-watched', 'Choc avec arrêt', 'Alerte mémorisée', 'Même choc à 13 s. L’alerte arrive à 13,1 s. La ligne de commande représente la consigne déjà en cours avant chaque mesure. Le freinage a une durée physique.', 13.1),
]


def data(src):
    summary = evaluate(src, extended=True)
    result = []
    for name, label, event, note, mark in VIEW:
        opt, z = read(src/(name+'.npz'))
        rows, scans = z['rows'], z['scans']
        xy = rows[:, 1:5]
        estimates = np.isfinite(xy[:, :2]).all(axis=1)
        if not estimates.any() or not np.isfinite(xy[:, 2:]).all():
            raise ValueError('missing trajectory')
        error = 1000*np.linalg.norm(xy[:, :2]-xy[:, 2:], axis=1)
        m = z['maps'][z['maps'][:, 3] == 1, 0].tolist()
        if name == 'long/night' and (m != [113.4] or list(z['maps'][-1, :2]) != [124.8, 2.] or len(rows) != 1250):
            raise ValueError('map correction has changed')
        if name == 'one' and abs(scans[scans[:, 3] == 1, 0][0]-mark) > 1e-6:
            raise ValueError('calibration event moved')
        if name == 'edge-watched' and opt['tilt_alarm_s'] != mark:
            raise ValueError('latch moved')
        a, b = np.nonzero(z['occ'])
        cells = z['origin'] + (np.column_stack([b, a])+.5)*.1
        # The grid is an end-of-run reference. Only crop the background.
        keep = ((cells > xy[:, 2:].min(axis=0)-9) & (cells < xy[:, 2:].max(axis=0)+9)).all(axis=1)
        samples = []
        for i, row in enumerate(rows):
            pos = np.round(row[1:5], 5).tolist()
            if not estimates[i]:
                pos[:2] = [None, None]
            point = [*pos, round(error[i], 4) if estimates[i] else None, round(row[5], 5), round(row[7], 5)]
            point.extend([int(scans[i-1, 2]), int(scans[i-1, 3])] if i else [None, 0])
            samples.append(point)
        result.append(dict(name=name, label=label, event=event, note=note, steps=opt['steps'], seed=opt['seed'],
                           mark=round(10*mark) if mark is not None else len(rows)-1, m=opt['driven'],
                           peak=float(np.nanmax(error)), cells=cells[keep].round(3).tolist(), samples=samples))
    cases = []
    for name, group, title in [('one', 'after_gate', 'Mât fixe, incliné'), ('zero', 'after_gate', 'Mât aligné'),
                               ('passive', 'after_bend', 'Après un choc de 1°')]:
        part = summary['near_static_controls'][name]['groups'][group]['near']
        cases.append(dict(title=title, n=part['rays'], values=part['raw_then_estimate_mm']['p95']))
    return dict(trials=result, cases=cases)


def build(src, target):
    text = (HERE/'replay.html').read_text(encoding='utf-8')
    content = json.dumps(data(src), separators=(',', ':'), allow_nan=False, ensure_ascii=False)
    if text.count('__EXPERIMENTS__') != 1:
        raise ValueError('data marker')
    target.write_text(text.replace('__EXPERIMENTS__', content.replace('<', r'\u003c')), encoding='utf-8')


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('logs', type=Path)
    p.add_argument('target', type=Path)
    args = p.parse_args()
    build(args.logs, args.target)
