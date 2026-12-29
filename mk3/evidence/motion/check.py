"""Integrity check for archived simulation summaries. No simulation or network."""
import argparse
import hashlib
import json
from pathlib import Path
from zipfile import ZipFile

HERE = Path(__file__).resolve().parent
DIGEST = "dd501e44ab16def7e9904b494b73a838eaf079170cc3e778cbf8f1d802f6aa36"
ARCHIVES = ("Guide33", "Guide-Inerties", "Guide-Delai", "Guide-Reprise",
            "Guide-Retour", "Guide-Suspension", "Ronde-35686", "Roulage-35686",
            "Freinage-35686", "Escalier-35686", "Equilibre-Transfert")


def pick(row, fields):
    return {key: row[key] for key in fields.split()}


def guide(row):
    return {**pick(row, "seed mass_sha256 seconds achieved expected contacts falls"),
            **pick(row["identity"], "scans fresh wrong ambiguous stale last_s arrival_age_s")}


def select(name, archive):
    def read(member):
        return json.loads(archive.read(member))

    if name in ("Guide33", "Guide-Inerties", "Guide-Delai"):
        prefixes = ["reference-probe/", "probe/", "guard/"] if name == "Guide-Delai" else [""]
        rows = {f"{p}full-{i}": guide(read(f"{p}full-{i}/summary.json")["rows"][0])
                for p in prefixes for i in range(1 if p == "guard/" else 3)}
        if name == "Guide-Delai":
            conflict = read("decision/contradiction.json")
            rows["conflict"] = pick(conflict, "first_veto_s last_accepted_s origin_to_last_m "
                                     "proposed_to_last_m old_sensor_track new_sensor_track")
            rows["conflict"]["observations"] = [pick(x, "t separation_m accepted")
                                                for x in conflict["co_observations"][-7:]]
        return rows
    if name == "Guide-Reprise":
        row = read("bilan.json")
        return {"result": guide(row["result"]),
                "conflict": pick(row["conflict"], "t first_hold_command_s first_hold_application_s"),
                "first_window": pick(row["stop"]["first_window"], "start end v_abs_max_m_s w_abs_max_rad_s")}
    if name == "Guide-Retour":
        return pick(read("bilan.json")["groups"], "straight slant mirror twin loss_after")
    if name == "Guide-Suspension":
        return [pick(x, "seed side wrong unbroken_success success_allowing_suspension")
                for x in read("bilan.json")["paired"] if x["case"] == "straight"]
    if name == "Ronde-35686":
        data = read("rampe.json")
        return {k: {**pick(data[k], "valid median_mm p95_mm peak_mm final_mm"),
                    "runs": [pick(r, "peak_s peak_m_s command_m_s peak_burst_samples")
                             for r in data[k]["descent"]["runs"]]} for k in ("temoin", "faces")}
    if name == "Roulage-35686":
        fields = ("free_steps cruise_mps max_lateral_m brake_command_s brake_farthest_m "
                  "below_0_02_until_end_s last_second_peak_mps")
        return {k: pick(read(k + "/summary.json")["audit"]["motion"], fields)
                for k in ("film", "constant", "actualise")}
    if name == "Freinage-35686":
        row = read("comparaison.json")
        cases = "nominal imu7 imu42 low_grip low_drag high_drag lower_limit upper_limit"
        return {**pick(row, "seed identical_rows identical_through_s excursion_reduction_m"),
                **{k: pick(row[k], "excursion_m brake_time_s reverse_m peak_after_request_mps")
                   for k in ("reference", "service")},
                "sensibilites": {k: pick(read("sensibilites/" + k + ".json"),
                                         "drag_mm last_second_peak_mps failures drive_margin_Nm")
                                 for k in cases.split()}}
    if name == "Escalier-35686":
        return {k: read(k + "/support.json")["steps"] for k in ("film", "etude")}
    if name == "Equilibre-Transfert":
        return {"native_1": [pick(x, "sid h_ms mass_kg release_s front_long_ms gap_mm rear_long_ms "
                                  "min_Fz_N max_roll_deg wheelL_release_N wheelR_release_N zero_normal_ms")
                             for x in read("results.json") if x["branch"] == "native_1"],
                "probe": [pick(x, "branch_s h_us unloaded_ms no_manifold_ms max_wall_N max_depth_mm")
                          for x in read("probe.json")]}
    raise ValueError(name)


def extract(directory):
    data = {}
    for name in ARCHIVES:
        path = directory / f"GYRA-{name}.zip"
        with path.open("rb") as stream:
            digest = hashlib.file_digest(stream, "sha256").hexdigest()
        with ZipFile(path) as archive:
            data[path.name] = {"sha256": digest, "records": select(name, archive)}
    return data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archives", type=Path, help="directory with all original ZIPs")
    args = parser.parse_args()
    raw = (HERE / "records.json").read_bytes()
    if hashlib.sha256(raw).hexdigest() != DIGEST:
        raise SystemExit("Changed records.json")
    data = json.loads(raw)
    if args.archives and extract(args.archives) != data:
        raise SystemExit("Source SHA-256 or extracted data mismatch")
    mass = HERE.parent / "mechanics" / "mass_properties.json"
    if mass.exists():
        expected = data["GYRA-Guide-Inerties.zip"]["records"]["full-0"]["mass_sha256"]
        if hashlib.sha256(mass.read_bytes()).hexdigest() != expected:
            raise SystemExit("CAD mass table mismatch")
    print("Record digest OK. CAD table", "matched." if mass.exists() else "absent.",
          "Sources matched." if args.archives else "Sources unchecked.")


if __name__ == "__main__":
    main()
