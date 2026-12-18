"""Resolve an install in memory and report its storage costs without changing APT."""

from pathlib import Path
import shutil
import sys


def gib(size):
    return f"{size / 2**30:.2f} GiB ({size:,} bytes)"


def main(packages):
    try:
        import apt
        import apt_pkg
    except ImportError as error:
        raise SystemExit("The APT size check needs Ubuntu's python3-apt package.") from error

    apt_pkg.init()
    apt_pkg.config.set("APT::Install-Recommends", "false")
    cache = apt.Cache(memonly=True)
    try:
        for name in packages:
            cache[name].mark_install()
    except (KeyError, apt_pkg.Error) as error:
        raise SystemExit(f"APT could not resolve the installation: {error}") from error

    changes = cache.get_changes()
    removals = sorted(package.name for package in changes if package.marked_delete)
    if cache.broken_count or removals:
        raise SystemExit(f"APT preflight rejected broken dependencies or removals: {removals}")

    download = cache.required_download
    growth = cache.required_space
    print(f"APT packages changed: {len(changes)}")
    print(f"APT download needed: {gib(download)}")
    print(f"APT additional installed space: {gib(growth)}")

    # Ubuntu commonly shares one SSD filesystem for these directories. If split,
    # conservatively allow the full installed growth on each package filesystem.
    filesystems = {}
    for path in (Path("/"), Path("/usr"), Path("/opt"), Path("/var")):
        if path.exists():
            filesystems.setdefault(path.stat().st_dev, (path, max(growth, 0)))
    archive = Path(apt_pkg.config.find_dir("Dir::Cache::Archives"))
    while not archive.exists():
        archive = archive.parent
    device = archive.stat().st_dev
    path, required = filesystems.get(device, (archive, 0))
    filesystems[device] = (path, required + download)

    enough_space = True
    for path, required in filesystems.values():
        free = shutil.disk_usage(path).free
        print(f"{path}: free {gib(free)}; projected free during install {gib(free - required)}")
        enough_space &= free >= required

    if not enough_space:
        raise SystemExit("Insufficient free space for the APT transaction.")
    print("Allow additional SSD headroom for updates and workspace builds.")


if __name__ == "__main__":
    if len(sys.argv) < 2:
        raise SystemExit(f"Usage: {sys.argv[0]} PACKAGE [PACKAGE ...]")
    main(sys.argv[1:])
