"""Check the GYRA Mk3 MP4 audio clock and decoded stereo against the approved WAV.

Use with deliver.py --verify and pictureqa.py. No offset or gain is corrected.
Indices denote stereo sample pairs, with zero-based half-open intervals.
"""

from __future__ import annotations

import argparse
from fractions import Fraction
import hashlib
import json
from pathlib import Path
import re
import subprocess as sp
import sys

import numpy as np


FPS, RATE, FRAMES = 24, 48000, 3043
SAMPLES = FRAMES * (RATE // FPS)
AAC = 1024
# Pinned independently against cinema/edition.json.
WAV_SHA = "64dd06487a68050e29c6d42a63f5b9861bb59ce4af6cb79e716fc43e9515ec98"
JOURNAL_SHA = "18badde49b04bb07fefd0f2508a365e7846afa04ce4af16e790718bd407cd166"
# FFmpeg 7.1.5-0+deb13u1, native AAC, 320k, same WAV, including the priming packet.
PACKETS_SHA = "03f1fc7af9aa3c9fbdbd84b1cf59eb13765fb6bf0da1d2ead53ebb92dc3609be"
FFMPEG = ["ffmpeg", "-nostdin", "-hide_banner", "-nostats", "-xerror",
          "-threads", "1", "-filter_threads", "1", "-filter_complex_threads", "1"]
WIDTH, HOP, RADIUS = 12000, 6000, 2048
BLOCK = 240
LIMITS = dict(
    active_dBFS=-60, quiet_output_dBFS=-54, hole_gain_dB=-12, block_gain_dB=4,
    block_snr_dB=5, sync_cosine=.98, lag_tolerance_pairs=2, lag_advantage=.003,
    channel_snr_dB=25, channel_gain_dB=.25, target_LUFS=-16, tolerance_LU=.25,
    peak_ceiling_exclusive_dBTP=-1,
)


class IntegrityError(ValueError):
    """Invalid source, timing or decode."""


def need(ok, reason):
    if not ok:
        raise IntegrityError(reason)


def sha(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def run(args):
    p = sp.run(args, capture_output=True)
    if p.returncode:
        raise IntegrityError(f"{args[0]} failed: {p.stderr.decode(errors='replace')[-700:]}")
    return p


def probe(path, *args):
    return json.loads(run(["ffprobe", "-v", "error", "-threads", "1", "-of", "json",
                           *args, str(path.resolve())]).stdout)


def stream(streams, kind):
    items = [s for s in streams if s["codec_type"] == kind]
    need(len(items) == 1, f"Expected exactly one {kind} stream")
    return items[0]


def check_audio(st, codec):
    need((st["codec_name"], int(st["sample_rate"]), st["channels"]) == (codec, RATE, 2),
         f"Expected 48 kHz stereo {codec}")
    need(st.get("start_pts", 0 if codec == "pcm_s24le" else None) == 0 and
         st["duration_ts"] * Fraction(st["time_base"]) == Fraction(SAMPLES, RATE),
         "Wrong audio start or duration")


def reference(wave, journal):
    need(sha(wave) == WAV_SHA and sha(journal) == JOURNAL_SHA, "Unknown WAV or mix journal")
    score = json.loads(journal.read_bytes())
    need(score["master"]["sha256"] == WAV_SHA and
         (score["fps"], score["frames"], score["samples"]) == (FPS, FRAMES, SAMPLES),
         "Unexpected mix edition")
    shots = []
    pos = 0
    for s in score["shots"]:
        a, b = s["sample_in"], s["sample_out_exclusive"]
        need(a == pos == s["start"] * (RATE // FPS) and b == a + s["frames"] * (RATE // FPS),
             "Inconsistent cut in journal")
        shots.append((s["id"], a, b))
        pos = b
    need(len(shots) == 22 and pos == SAMPLES, "Incomplete journal")
    check_audio(stream(probe(wave, "-show_streams")["streams"], "audio"), "pcm_s24le")
    x, levels = decode(wave)
    return x, levels, shots


def video_clock(st, packets):
    base = Fraction(st["time_base"])
    need(st["codec_name"] == "h264" and st.get("start_pts") == 0 and
         st["duration_ts"] * base == Fraction(FRAMES, FPS) and len(packets) == FRAMES,
         "Wrong video format, start or duration")
    for i, t in enumerate(sorted(p["pts"] for p in packets)):
        need(t * base == Fraction(i, FPS), f"Incorrect presentation time at frame {i}")
    return dict(frames=len(packets), fps=FPS, time_base=st["time_base"])


def packet_clock(packets):
    """Verify FFmpeg's AAC-LC priming and every timestamp, including the short last packet."""
    need(len(packets) == 1 + (SAMPLES + AAC - 1) // AAC, "Unexpected AAC packet count")
    digest = hashlib.sha256()
    for i, p in enumerate(packets):
        start = (i - 1) * AAC
        need(p.get("pts") == p.get("dts") == start and
             p.get("duration") == min(AAC, SAMPLES - start), f"AAC clock at packet {i}")
        skip = [(d["skip_samples"], d["discard_padding"]) for d in p.get("side_data_list", [])
                if d.get("side_data_type") == "Skip Samples"]
        need(skip == ([(AAC, 0)] if i == 0 else []), f"AAC trim at packet {i}")
        need("C" not in p["flags"] and (i == 0 or "D" not in p["flags"]),
             f"Corrupt or discarded AAC packet {i}")
        digest.update(bytes.fromhex(p["data_hash"].removeprefix("SHA256:")))
    return dict(packets=len(packets), priming_pairs=AAC, final_pairs=packets[-1]["duration"],
                pairs=SAMPLES, rate=RATE, packets_sha256=digest.hexdigest(),
                matches_control=digest.hexdigest() == PACKETS_SHA)


def audio_clock(path, streams):
    st = stream(streams, "audio")
    check_audio(st, "aac")
    need(Fraction(st["time_base"]) == Fraction(1, RATE) and st["profile"] == "LC" and
         st["channel_layout"] == "stereo", "Unexpected AAC profile, stereo layout or clock")
    data = probe(path, "-select_streams", "a:0", "-show_packets", "-show_entries",
                 "packet=pts,dts,duration,flags,side_data_list,data_hash", "-show_data_hash", "SHA256")
    return packet_clock(data["packets"])


def decode(path):
    # The demuxer applies skip_samples. Trim only the end padding, before the meter.
    p = run([*FFMPEG, "-i", str(path.resolve()), "-map", "0:a:0", "-af",
             f"atrim=end_sample={SAMPLES},ebur128=peak=true", "-threads:a", "1",
             "-c:a", "pcm_f32le", "-f", "f32le", "-"])
    need(len(p.stdout) == SAMPLES * 8, "Short decoded stereo programme")
    x = np.frombuffer(p.stdout, dtype="<f4").reshape(SAMPLES, 2)
    need(np.isfinite(x).all(), "Nonfinite decoded programme")
    summary = p.stderr.decode(errors="replace").split("Summary:")[-1]
    levels = {}
    for name, field in [("integrated_LUFS", "I"), ("range_LU", "LRA"), ("peak_dBTP", "Peak")]:
        match = re.search(r"\b" + field + r":\s*(-?\d+(?:\.\d+)?)", summary)
        need(match, f"Missing or nonfinite EBU R128 reading for {field}")
        levels[name] = float(match[1])
    return x, levels


def db(power):
    # Finite floor for silence in JSON.
    return 10 * np.log10(np.maximum(1e-18, power))


def energy(x, y):
    return np.einsum("...tc,...tc->...c", x, y, dtype=np.float64)


def fidelity(x, y):
    r, q, z = energy(x, x), energy(y, y), energy(x, y)
    gain = db(q) - db(r)
    snr = db(r) - db(r + q - 2 * z)
    cosine = z / np.sqrt(np.maximum(r * q, 1e-36))
    return dict(gain_dB=gain.tolist(), snr_dB=snr.tolist(), cosine=cosine.tolist())


def continuity(x, y):
    """5 ms RMS and error checks per channel, every 2.5 ms, including the final pair."""
    starts = np.arange(0, len(x) - BLOCK + 1, BLOCK // 2)
    if starts[-1] != len(x) - BLOCK:
        starts = np.append(starts, len(x) - BLOCK)

    def products(a, b):
        # Sum adjacent half windows, without copying overlapping stereo arrays.
        stride = BLOCK // 2
        n = len(a) // stride * stride
        half = energy(a[:n].reshape(-1, stride, 2), b[:n].reshape(-1, stride, 2))
        sums = half[:-1] + half[1:]
        if n != len(a):
            sums = np.vstack([sums, energy(a[-BLOCK:], b[-BLOCK:])])
        return sums / BLOCK

    r, q, z = products(x, x), products(y, y), products(x, y)
    gain, snr = db(q) - db(r), db(r) - db(r + q - 2 * z)
    active = db(r) >= LIMITS["active_dBFS"]
    masks = {
        "hole": active & (gain <= LIMITS["hole_gain_dB"]),
        "level": active & (np.abs(gain) > LIMITS["block_gain_dB"]),
        "residual": active & (snr < LIMITS["block_snr_dB"]),
        "intrusion": ~active & (db(q) > LIMITS["quiet_output_dBFS"]),
    }

    def at(i, c):
        return dict(pair=int(starts[i]), channel="LR"[c], reference_dBFS=float(db(r[i, c])),
                    gain_dB=float(gain[i, c]), snr_dB=float(snr[i, c]))

    failures = {}
    for reason, mask in masks.items():
        i, c = np.where(mask)
        if len(i):
            failures[reason] = dict(count=len(i), first=at(i[0], c[0]), last=at(i[-1], c[-1]))
    report = dict(width=BLOCK, stride=BLOCK // 2, windows=len(starts),
                  active_per_channel=active.sum(axis=0).tolist(), failures=failures)
    if active.any():
        for key, series in [("lowest_snr", snr), ("lowest_gain", gain), ("highest_gain", -gain)]:
            j = np.argmin(np.where(active, series, np.inf))
            report[key] = at(*np.unravel_index(j, active.shape))
    return report


def local_lag(ref, region, radius=RADIUS):
    """Cosine similarity over equal support. Positive lag means film audio arrives late."""
    width = len(ref)
    need(len(region) == width + 2 * radius, "Invalid correlation region")
    n = 1 << (len(region) - 1).bit_length()
    # Valid lags have i + width <= len(region), so no circular wrap contributes.
    a = np.fft.rfft(ref.T.astype(np.float64), n=n)
    b = np.fft.rfft(region.T.astype(np.float64), n=n)
    cross = np.fft.irfft(np.sum(b * a.conj(), axis=0), n=n)[:2*radius+1]
    cumulative = np.empty(len(region) + 1)
    cumulative[0] = 0
    np.cumsum(np.einsum("tc,tc->t", region, region, dtype=np.float64), out=cumulative[1:])
    power = cumulative[width:] - cumulative[:-width]
    reference_power = energy(ref, ref).sum()
    score = cross / np.sqrt(np.maximum(1e-36, reference_power * power))
    j = int(np.argmax(score))
    return dict(lag=j - radius, zero=float(score[radius]), best=float(score[j]))


def synchronization(x, y, cuts):
    last = len(x) - WIDTH - RADIUS
    starts = set(range(RADIUS, last + 1, HOP)) | {last}
    centered = {a - WIDTH // 2: name for name, a, _ in cuts[1:]}
    starts.update(centered)
    rows, joins, failed = [], {}, []
    disputes = weak = 0
    for i in sorted(starts):
        ref = x[i:i+WIDTH]
        if db(energy(ref, ref).sum() / ref.size) < LIMITS["active_dBFS"]:
            continue
        row = dict(pair=i, **local_lag(ref, y[i-RADIUS:i+WIDTH+RADIUS]))
        rows.append(row)
        if i in centered:
            joins[centered[i]] = row
        displaced = (abs(row["lag"]) > LIMITS["lag_tolerance_pairs"] and
                     row["best"] - row["zero"] > LIMITS["lag_advantage"])
        weak_zero = row["zero"] < LIMITS["sync_cosine"]
        disputes += int(displaced)
        weak += int(weak_zero)
        if displaced or weak_zero:
            failed.append(row)
    need(rows, "No usable audio for synchronization")
    return dict(width=WIDTH, stride=HOP, radius=RADIUS, windows=len(starts), active=len(rows),
                joins=joins, lowest_zero=min(rows, key=lambda r: r["zero"]),
                largest_advantage=max(rows, key=lambda r: r["best"] - r["zero"]),
                nonzero_maxima=sum(r["lag"] != 0 for r in rows),
                failed=len(failed), disputed_lags=disputes, weak_zero=weak, examples=failed[:5])


def compare(x, y, shots, levels):
    issues = []
    if (levels["peak_dBTP"] >= LIMITS["peak_ceiling_exclusive_dBTP"] or
            abs(levels["integrated_LUFS"] - LIMITS["target_LUFS"]) > LIMITS["tolerance_LU"]):
        issues.append("loudness_or_peak")
    channels = fidelity(x, y)
    if (min(channels["snr_dB"]) < LIMITS["channel_snr_dB"] or
            max(map(abs, channels["gain_dB"])) > LIMITS["channel_gain_dB"]):
        issues.append("channel_fidelity")
    blocks = continuity(x, y)
    issues.extend(blocks["failures"])
    sync = synchronization(x, y, shots)
    if sync["disputed_lags"]:
        issues.append("sync")
    if sync["weak_zero"]:
        issues.append("correlation")
    return dict(issues=issues, levels=levels, channels=channels, continuity=blocks,
                synchronization=sync, shots=[dict(id=name, start=a, end=b, **fidelity(x[a:b], y[a:b]))
                                             for name, a, b in shots])


def audit(wave, journal, movie, exact=False):
    x, master_levels, shots = reference(wave, journal)
    before = sha(movie)
    streams = probe(movie, "-show_streams")["streams"]
    video = video_clock(stream(streams, "video"),
                        probe(movie, "-select_streams", "v:0", "-show_packets", "-show_entries",
                              "packet=pts")["packets"])
    audio = audio_clock(movie, streams)
    y, levels = decode(movie)
    report = compare(x, y, shots, levels)
    if exact and not audio["matches_control"]:
        report["issues"].append("different_aac_payload")
    need(sha(movie) == before and sha(wave) == WAV_SHA and sha(journal) == JOURNAL_SHA,
         "Input changed during analysis")
    return dict(schema="gyra-audio-qa/1", integrity="rejected" if report["issues"] else "consistent",
                ffmpeg=run(["ffmpeg", "-version"]).stdout.decode().splitlines()[0],
                numpy=np.__version__, script_sha256=sha(Path(__file__)),
                movie_sha256=before, wave_sha256=WAV_SHA, journal_sha256=JOURNAL_SHA,
                master_levels=master_levels, video=video, audio=audio, limits=LIMITS,
                require_exact_aac=exact, control_packets_sha256=PACKETS_SHA, **report)


def save(path, report):
    with path.open("x", encoding="utf-8") as f:
        json.dump(report, f, indent=2, ensure_ascii=False, allow_nan=False)
        f.write("\n")


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("wave", type=Path, help="approved stereo WAV")
    parser.add_argument("movie", type=Path, help="complete MP4")
    parser.add_argument("--journal", type=Path, help="defaults to WAV name with .json suffix")
    parser.add_argument("--report", type=Path, required=True, help="new JSON report")
    parser.add_argument("--exact-aac", action="store_true", help="also require the control packet digest")
    opts = parser.parse_args(args)
    if opts.report.exists() or opts.report.is_symlink() or not opts.report.parent.is_dir():
        parser.error("Choose an unused report path in an existing directory")
    try:
        try:
            report = audit(opts.wave, opts.journal or opts.wave.with_suffix(".json"),
                           opts.movie, opts.exact_aac)
        except (IntegrityError, KeyError, ZeroDivisionError) as e:
            report = dict(schema="gyra-audio-qa/1", integrity="invalid", error=str(e))
        save(opts.report, report)
    except (OSError, ValueError, sp.SubprocessError) as e:
        print(e, file=sys.stderr)
        return 2
    print(json.dumps({k: report[k] for k in ("integrity", "audio", "levels", "issues", "error")
                      if k in report}))
    return int(report["integrity"] != "consistent")


if __name__ == "__main__":
    raise SystemExit(main())
