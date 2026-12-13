#!/usr/bin/env python3
"""Keep Robot Detection building against the newest WPILib and PhotonLib.

Run by .github/workflows/dependency-sync.yml:

    python3 tools/dependency_sync.py update

It moves wpilibVersion and photonVersion in build.gradle to the newest stable releases:

- In the same FRC year, to the newest release of that year. Teams' projects pick their own
  versions, so this only checks that Robot Detection still works with them: no new release.
- To a new FRC year once BOTH WPILib and PhotonLib have a stable release for it. That needs a
  Robot Detection release marked for the new year, so this adds a changelog entry for the next
  version.

Results go to $GITHUB_OUTPUT: result = none / updated / new-year, version (for new-year).
"""

import argparse
import os
import re
import subprocess
import sys
import urllib.request

ROOT = subprocess.run(
    ["git", "rev-parse", "--show-toplevel"], capture_output=True, text=True, check=True
).stdout.strip()
WPILIB_METADATA = (
    "https://frcmaven.wpi.edu/artifactory/release/edu/wpi/first/wpilibj/wpilibj-java/maven-metadata.xml"
)
PHOTON_METADATA = "https://maven.photonvision.org/releases/org/photonvision/photonlib-java/maven-metadata.xml"
BOT_NAME = "github-actions[bot]"
BOT_EMAIL = "41898282+github-actions[bot]@users.noreply.github.com"
STABLE = re.compile(r"^v?(\d{4})\.(0|[1-9]\d*)\.(0|[1-9]\d*)$")


def output(name, value):
    print(f"{name}={value}")
    path = os.environ.get("GITHUB_OUTPUT")
    if path:
        with open(path, "a", encoding="utf-8") as f:
            f.write(f"{name}={value}\n")


def read(path):
    with open(os.path.join(ROOT, path), encoding="utf-8") as f:
        return f.read()


def write(path, text):
    with open(os.path.join(ROOT, path), "w", encoding="utf-8", newline="") as f:
        f.write(text)


def key(version):
    return tuple(int(x) for x in STABLE.match(version).groups())


def stable_versions(url):
    """The stable versions in a maven-metadata.xml, oldest first."""
    with urllib.request.urlopen(url, timeout=60) as response:
        xml = response.read().decode()
    versions = [v for v in re.findall(r"<version>([^<]+)</version>", xml) if STABLE.match(v)]
    return sorted(set(versions), key=key)


def newest_in_year(versions, year):
    in_year = [v for v in versions if key(v)[0] == year]
    return in_year[-1] if in_year else None


def gradle_version(name):
    match = re.search(rf"^def {name} = '([^']*)'", read("build.gradle"), re.MULTILINE)
    return match.group(1)


def set_gradle_version(name, value):
    text = read("build.gradle")
    new_text, count = re.subn(rf"^def {name} = '[^']*'", f"def {name} = '{value}'", text, flags=re.MULTILINE)
    if count != 1:
        raise RuntimeError(f"build.gradle: didn't find def {name}")
    write("build.gradle", new_text)


def plan(wpilib_versions, photon_versions, current_wpilib, current_photon):
    """@return (wpilib, photon, new_year) to move to, or None if nothing to do"""
    year = key(current_wpilib)[0]
    newest_year = key(wpilib_versions[-1])[0] if wpilib_versions else year
    for candidate in range(newest_year, year, -1):
        wpilib = newest_in_year(wpilib_versions, candidate)
        photon = newest_in_year(photon_versions, candidate)
        if wpilib and photon:
            return wpilib, photon, True
    wpilib = newest_in_year(wpilib_versions, year) or current_wpilib
    photon = newest_in_year(photon_versions, year) or current_photon
    if key(wpilib) > key(current_wpilib) or key(photon) > key(current_photon):
        return max(wpilib, current_wpilib, key=key), max(photon, current_photon, key=key), False
    return None


def top_changelog_version():
    return re.search(r"^## (\d+\.\d+\.\d+)\s*$", read("CHANGELOG.md"), re.MULTILINE).group(1)


def next_version():
    major, minor, patch = (int(x) for x in top_changelog_version().split("."))
    return f"{major}.{minor}.{patch + 1}"


def update(args):
    if subprocess.run(["git", "status", "--porcelain"], cwd=ROOT, capture_output=True, text=True).stdout.strip():
        sys.exit("The working tree has changes: start from a clean checkout")
    current_wpilib, current_photon = gradle_version("wpilibVersion"), gradle_version("photonVersion")
    try:
        wpilib_versions = stable_versions(WPILIB_METADATA)
        photon_versions = stable_versions(PHOTON_METADATA)
    except OSError as e:
        print(f"Couldn't read the version lists ({e}). Trying again next time.")
        output("result", "none")
        return

    move = plan(wpilib_versions, photon_versions, current_wpilib, current_photon)
    if move is None:
        print(f"Up to date: WPILib {current_wpilib}, PhotonLib {current_photon}.")
        output("result", "none")
        return
    wpilib, photon, new_year = move
    set_gradle_version("wpilibVersion", wpilib)
    set_gradle_version("photonVersion", photon)
    print(f"WPILib {current_wpilib} -> {wpilib}, PhotonLib {current_photon} -> {photon}")

    if new_year:
        tag = f"v{top_changelog_version()}"
        if subprocess.run(["git", "rev-parse", "-q", "--verify", f"refs/tags/{tag}"], cwd=ROOT).returncode != 0:
            sys.exit(f"CHANGELOG.md starts with {tag[1:]}, which has no {tag} tag yet: release it first")
        version = next_version()
        year = key(wpilib)[0]
        text = read("CHANGELOG.md")
        first = re.search(r"^## ", text, re.MULTILINE)
        section = (f"## {version}\n\n- For the {year} season: built and tested with WPILib {wpilib} and "
                   f"PhotonLib {photon}. Install it in {year} robot projects.\n\n")
        write("CHANGELOG.md", text[: first.start()] + section + text[first.start():])
        message = f"{version}: for the {year} season (WPILib {wpilib}, PhotonLib {photon})"
        output("version", version)
        output("result", "new-year")
    else:
        message = f"Test against WPILib {wpilib} and PhotonLib {photon}"
        output("result", "updated")

    subprocess.run(["git", "add", "-A"], cwd=ROOT, check=True)
    subprocess.run(["git", "-c", f"user.name={BOT_NAME}", "-c", f"user.email={BOT_EMAIL}",
                    "commit", "-q", "-m", message], cwd=ROOT, check=True)
    output("summary", message)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("update", help="Move to the newest WPILib and PhotonLib")
    args = parser.parse_args()
    {"update": update}[args.command](args)


if __name__ == "__main__":
    main()
