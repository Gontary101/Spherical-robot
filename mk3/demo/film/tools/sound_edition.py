"""Build the portable listening page for GYRA's 22-shot cut of Gravité.

Requires FFmpeg with libmp3lame, ffprobe and NumPy. The embedded MP3 is
encoded from the same 24-bit master used for both visualisations. No audio
source or compressed listening copy is committed to this repository.
"""
import argparse
import base64
import json
from pathlib import Path
import subprocess
import tempfile

import numpy as np


RATE = 48_000
FPS = 24
SAMPLES = RATE // FPS
FRAMES = 3043
WINDOW = 4096
TEMPLATE = Path(__file__).with_suffix('.html')


def audio(path):
    stream, = json.loads(subprocess.check_output([
        'ffprobe', '-v', 'error', '-show_entries',
        'stream=codec_name,channels,sample_rate', '-of', 'json', path,
    ]))['streams']
    if stream['channels'] != 2 or int(stream['sample_rate']) != RATE:
        raise ValueError('expected stereo 48 kHz')
    data = subprocess.check_output([
        'ffmpeg', '-v', 'error', '-xerror', '-i', path,
        '-c:a', 'pcm_f32le', '-f', 'f32le', '-',
    ])
    values = np.frombuffer(data, '<f4').reshape(-1, 2)
    if len(values) != FRAMES * SAMPLES:
        raise ValueError('decoded sample count differs from picture length')
    return stream['codec_name'], values


def encode(data):
    return base64.b64encode(data).decode('ascii')


def analyse(stereo):
    """Hann window centred at mid-exposure. Sum stereo power after FFT.

    At 48 kHz, bins 3 to 1049 span 35 Hz to 12.3 kHz. Average each
    frequency band per bin so the wider high bands do not dominate.
    """
    if stereo.ndim != 2 or stereo.shape[1] != 2 or len(stereo) % SAMPLES:
        raise ValueError('audio must cover whole stereo frames')
    peak = np.abs(stereo).max()
    if not 0 < peak < 1:
        raise ValueError('invalid, silent or clipped master')
    clock = np.arange(len(stereo) // SAMPLES) * SAMPLES + SAMPLES // 2
    edges = np.unique(np.rint(np.geomspace(3, 1050, 76)).astype(int))
    padded = np.pad(stereo, ((WINDOW // 2, WINDOW // 2), (0, 0)))
    win = np.hanning(WINDOW).astype('f')
    bands = np.empty((len(clock), len(edges) - 1))
    for i in range(0, len(clock), 128):
        indices = clock[i:i+128, None] + np.arange(WINDOW)
        bins = np.fft.rfft(padded[indices] * win[None, :, None], axis=1)
        power = (np.abs(bins) ** 2).mean(axis=2)
        groups = np.add.reduceat(power[:, :edges[-1]], edges[:-1], axis=1)
        bands[i:i+len(power)] = groups / np.diff(edges)

    # These scalings change only the drawing. Nothing modifies the WAV.
    db = 10 * np.log10(1.e-14 + bands)
    scale = np.clip((db - np.percentile(db, 99.995) + 76) / 76, 0, 1)
    envelope = np.abs(stereo).reshape(-1, SAMPLES // 2, 2).max(axis=(1, 2))
    return np.rint(255 * scale).astype('u1'), np.rint(255 * np.sqrt(envelope / peak)).astype('u1')


def cues(journal):
    if (journal['score'], journal['frames'], journal['fps'], journal['samples']) != (
        'gravity', FRAMES, FPS, FRAMES * SAMPLES
    ):
        raise ValueError('expected the 3,043-frame cut of Gravité')
    shots = {}
    frame = 0
    for shot in journal['shots']:
        if shot['start'] != frame or shot['id'] in shots or shot['frames'] <= 0:
            raise ValueError('shot list must be continuous and unique')
        shots[shot['id']] = frame / FPS
        frame += shot['frames']
    if len(shots) != 22 or frame != FRAMES:
        raise ValueError('shot count or duration does not match the edition')

    def at(shot, **wanted):
        for event in journal['edits']:
            if event.get('shot') != shot or event['bus'] != 'foley':
                continue
            if all(event.get(k) == v for k, v in wanted.items()):
                second = event['sample'] / RATE
                if 0 <= second < FRAMES / FPS:
                    return second
                raise ValueError(f'cue outside the edit at {second} s')
        raise ValueError(f'missing audio cue in {shot}, {wanted}')

    assembly = ('Au départ, écoute le pignon et la crémaillère ponctuer la phrase '
                'du violoncelle, puis le choc mat des roues.')
    finale = 'Le thème se resserre au retour du café et de la bibliothèque.'
    if any(s['id'] == 'lane' and s['take'] == 'missing' for s in journal['shots']):
        finale += ' La ruelle garde son ambiance en attendant la prise définitive.'
    chapters = [
        ('r_parts', 'Atelier', 'Le métal et le bois', assembly),
        ('r_pack', 'Batterie', 'Le petit déclic',
         'Un battement de suspension avant le verrouillage de la batterie. '
         'Les réflexions courtes de l’atelier s’effacent à la sortie.'),
        ('wide', 'Campus', 'La ville se rapproche',
         'Le champ sonore s’ouvre. Les roues changent de texture en quittant la chaussée, '
         'puis les rouleaux des bras prennent le relais sur la bordure.'),
        ('rolling', 'En vitesse', 'Le sol défile',
         'Les bras restent levés sur la ligne droite. Le roulement des pneus et le '
         'réducteur suivent la vitesse simulée. La pente vient ensuite.'),
        ('stairs', 'Escalier', 'Trois appuis à l’oreille',
         'Repère le premier appui avant, puis l’arrière et les roues. Les dernières '
         'marches ont chacune leur rythme, tiré du journal de contact à 500 Hz.'),
        ('push', 'Impact', 'Une respiration',
         'La musique recule avant que le ballon touche la coque. Deux textures se '
         'superposent au même instant pour faire entendre le ballon puis la résonance.'),
        ('getup', 'Reprise', 'Retrouver la verticale',
         'Les roues reprennent contact à des instants distincts. Laisse venir les '
         'deux petits appuis en fin de redressement.'),
        ('cafe', 'Retour', 'Le violoncelle revient', finale),
    ]
    parts = [dict(t=shots[s], short=t, title=n, text=d) for s, t, n, d in chapters]
    events = [
        ('Pignon', at('r_assembly', cue='piece/pinion')),
        ('Les deux roues', at('r_assembly', cue='touch/wheelL / pavement_s')),
        ('Batterie', at('r_pack', cue='battery seated')),
        ('Bordure', at('kerb_low', pair='wheelL / zebra_gutter')),
        ('Bras avant', at('stairs', carrier='front')),
        ('Bras arrière', at('stairs', carrier='rear')),
        ('Pneus', at('stairs', carrier='wheels')),
        ('Ballon', at('push')),
        ('Roue gauche', at('getup', pair='wheelL / pavement_s')),
        ('Roue droite', at('getup', pair='wheelR / pavement_s')),
    ]
    if parts[0]['t'] or any(p['t'] >= q['t'] for p, q in zip(parts, parts[1:])):
        raise ValueError('the chapter order has changed')
    return parts, events


def page(master, journal):
    parts, events = cues(journal)
    codec, wav = audio(master)
    if codec != 'pcm_s24le':
        raise ValueError('expected 24-bit PCM WAV')
    fft, amp = analyse(wav)
    with tempfile.TemporaryDirectory() as work:
        mp3 = Path(work) / 'listening.mp3'
        # Use a seekable file so libmp3lame writes the gapless playback header.
        subprocess.run(['ffmpeg', '-v', 'error', '-xerror', '-i', master,
                        '-c:a', 'libmp3lame', '-b:a', '320k', mp3], check=True)
        codec, decoded = audio(mp3)
        if codec != 'mp3' or np.abs(decoded).max() >= 1:
            raise ValueError('invalid or clipped MP3')
        compressed = encode(mp3.read_bytes())
    data = dict(n=len(wav) / RATE, chap=parts, fx=events, bands=fft.shape[1],
                frames=len(fft), fps=FPS, amp=encode(amp), fft=encode(fft))
    doc = TEMPLATE.read_text(encoding='utf-8')
    packed = json.dumps(data, ensure_ascii=False, separators=(',', ':'))
    return doc.replace('___DATA___', packed).replace('___AUDIO___', compressed)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('master', type=Path)
    parser.add_argument('journal', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    text = page(args.master, json.loads(args.journal.read_text(encoding='utf-8')))
    with args.output.open('x', encoding='utf-8') as out:
        out.write(text)
