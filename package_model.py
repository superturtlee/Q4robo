"""Package the current deliverable without virtualenv, logs, or archived versions."""
from pathlib import Path
from zipfile import ZipFile,ZIP_DEFLATED
ROOT=Path(__file__).resolve().parent
out=ROOT/'Q4_quadruped_CAD.zip'
with ZipFile(out,'w',ZIP_DEFLATED) as archive:
    for p in sorted(ROOT.rglob('*')):
        rel=p.relative_to(ROOT)
        if not p.is_file() or any(x in rel.parts for x in ['.venv','__pycache__','history','runs']):continue
        if p.suffix in ['.zip','.log']:continue
        archive.write(p,Path('Q4_quadruped_CAD')/rel)
with ZipFile(out) as archive:
    assert archive.testzip() is None
    print(f'{out}: {len(archive.namelist())} files, {out.stat().st_size} bytes')
