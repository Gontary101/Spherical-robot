"""Package the edition-51 sidecars and the reproducibility materials separately."""
import hashlib
from pathlib import Path
import zipfile
from subtitles import HERE, JOURNAL, ROOT, read, require


def archive(name, entries):
    output = HERE / name
    with zipfile.ZipFile(output, 'x') as out:
        for member, path in sorted(entries.items()):
            info = zipfile.ZipInfo(member)
            info.external_attr = 0o100644 << 16
            out.writestr(info, path.read_bytes(), compress_type=zipfile.ZIP_DEFLATED,
                         compresslevel=9)
    with zipfile.ZipFile(output) as created:
        require(created.testzip() is None and created.namelist() == sorted(entries), "bad zip")
        for member,path in entries.items():
            require(created.read(member) == path.read_bytes(), "changed " + member)
    return hashlib.sha256(output.read_bytes()).hexdigest() + "  " + output.name + "\n"


if __name__ == "__main__":
    stats = read(HERE / 'checks/ffmpeg.json')
    require(stats["journal"] == JOURNAL and stats["cues_per_language"] == 33, "wrong tracks")
    files = {"LIRE.txt": HERE/"LIRE.txt"}
    for lang in ("fr","en"):
        for suffix in ("vtt","srt","txt"):
            name = f"{ROOT}.{lang}.{suffix}"
            path = HERE / "tracks" / name
            info = stats["languages"][lang]["verified"][suffix]
            require(hashlib.sha256(path.read_bytes()).hexdigest()==info["sha256"], name)
            if suffix != "txt":
                require(info["ffmpeg_identical_cues"] == 33, "import " + name)
            files[name] = path
    sums = archive("GYRA-Sous-titres.zip", files)
    materials = {p.name:p for p in HERE.glob("*.py")}
    for name in ("README.md","cues.json","LIRE.txt"):
        materials[name] = HERE / name
    for folder in ("checks", "tracks"):
        for p in (HERE/folder).iterdir():
            if p.is_file():
                materials[p.relative_to(HERE).as_posix()] = p
    sums += archive("GYRA-Sous-titres-sources.zip", materials)
    (HERE/"SHA256SUMS").write_text(sums)
