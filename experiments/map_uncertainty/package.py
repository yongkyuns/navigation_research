"""Seal replay evidence as deterministic XZ, retaining logical JSON trace bytes."""
import argparse
import gzip
import hashlib
import io
import json
from pathlib import Path
import tarfile


def package(source, output):
    source, output = Path(source), Path(output)
    if output.exists():
        raise FileExistsError(output)
    entries = sorted(source.rglob('*'))
    if any(path.is_symlink() for path in entries):
        raise ValueError('Evidence must not contain symbolic links')
    files = {path.relative_to(source).as_posix(): path for path in entries if path.is_file()}
    original_manifest = json.loads(files['SHA256SUMS.json'].read_bytes())
    if set(original_manifest) != set(files) - {'SHA256SUMS.json'}:
        raise ValueError('Run inventory differs from SHA256SUMS.json')
    checksum = lambda data: hashlib.sha256(data).hexdigest()
    original_hashes = {name: checksum(path.read_bytes()) for name, path in files.items()}
    if any(original_hashes[name] != expected for name, expected in original_manifest.items()):
        raise ValueError('Run checksum verification failed')
    names = {name: name[:-3] if name.endswith('.json.gz') else name for name in files}
    if len(set(names.values())) != len(names) or 'ARCHIVE_SHA256SUMS.json' in names.values():
        raise ValueError('Logical archive names collide')
    output.parent.mkdir(parents=True, exist_ok=True)
    original_bytes = logical_bytes = 0
    archived_hashes = {}
    # Exclusive creation protects prior evidence, including a concurrent create.
    stream = output.open('xb')
    try:
        with stream, tarfile.open(fileobj=stream, mode='w:xz', format=tarfile.PAX_FORMAT, preset=6) as archive:
            def add(name, data):
                entry = tarfile.TarInfo(name)
                entry.size, entry.mode, entry.mtime = len(data), 0o644, 0
                entry.uid = entry.gid = 0
                entry.uname = entry.gname = ''
                archive.addfile(entry, io.BytesIO(data))
                archived_hashes[name] = checksum(data)
            for name, path in files.items():
                data = path.read_bytes()
                if checksum(data) != original_hashes[name]:
                    raise ValueError(f'Input changed during packaging: {name}')
                original_bytes += len(data)
                if name.endswith('.json.gz'):
                    data = gzip.decompress(data)
                logical_bytes += len(data)
                add(names[name], data)
            manifest = json.dumps(archived_hashes, sort_keys=True, separators=(',', ':')).encode() + b'\n'
            add('ARCHIVE_SHA256SUMS.json', manifest)
        with tarfile.open(output, 'r:xz') as archive:
            members = archive.getmembers()
            if [member.name for member in members] != list(archived_hashes):
                raise ValueError('Archive readback inventory differs')
            for member in members:
                if not member.isfile() or checksum(archive.extractfile(member).read()) != archived_hashes[member.name]:
                    raise ValueError(f'Archive readback failed: {member.name}')
        record = dict(original_file_count=len(files), original_bytes=original_bytes,
                      logical_payload_bytes=logical_bytes, archive_bytes=output.stat().st_size,
                      archive_sha256=checksum(output.read_bytes()), readback_count=len(members))
    except BaseException:
        output.unlink(missing_ok=True)
        raise
    print(json.dumps(record, sort_keys=True))
    return record


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    package(args.input, args.output)
