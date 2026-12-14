"""Privacy guard: tracked files carry no home paths, private addresses, keys or binaries."""

import re
import subprocess

from tests.support import ROOT

PRIVATE_PATTERNS = {
    "home directory path": re.compile("/" + "Users/"),
    "private IPv4 address": re.compile(
        r"\b(?:10\.\d{1,3}\.\d{1,3}\.\d{1,3}|192\.168\.\d{1,3}\.\d{1,3}|172\.(?:1[6-9]|2\d|3[01])\.\d{1,3}\.\d{1,3})\b"
    ),
    "MAC address": re.compile(r"\b(?:[a-fA-F0-9]{2}:){5}[a-fA-F0-9]{2}\b"),
    "private key": re.compile(r"-----BEGIN [A-Z ]*PRIVATE KEY-----"),
}
FORBIDDEN_SUFFIXES = {
    ".bin",
    ".elf",
    ".mstr",
    ".rprc",
    ".wav",
    ".mkv",
    ".mp4",
    ".pcap",
    ".pcapng",
}
IMAGE_SUFFIXES = {".png", ".jpg", ".webp", ".ico"}
SKIPPED_DIRECTORIES = {".git", ".tools", "node_modules", "__pycache__", ".pytest_cache"}


def published_files():
    """Files git would publish; without git, every file outside build directories."""
    listing = subprocess.run(
        ["git", "ls-files", "--cached", "--others", "--exclude-standard", "-z"],
        cwd=ROOT,
        capture_output=True,
        text=True,
    )
    if listing.returncode == 0:
        return [
            ROOT / name
            for name in listing.stdout.split("\0")
            if name and (ROOT / name).is_file()
        ]
    return [
        path
        for path in ROOT.rglob("*")
        if path.is_file()
        and not SKIPPED_DIRECTORIES.intersection(path.relative_to(ROOT).parts)
    ]


def test_no_private_material_in_published_files():
    problems = []
    for path in published_files():
        name = path.relative_to(ROOT).as_posix()
        if path.is_symlink():
            problems.append(f"{name}: symlink")
        elif path.suffix in FORBIDDEN_SUFFIXES or path.name == "secrets.yaml":
            problems.append(f"{name}: private or generated artifact")
        elif path.suffix not in IMAGE_SUFFIXES:
            try:
                text = path.read_text()
            except UnicodeDecodeError:
                problems.append(f"{name}: unexpected binary file")
                continue
            problems += [
                f"{name}: {label}"
                for label, pattern in PRIVATE_PATTERNS.items()
                if pattern.search(text)
            ]
    assert not problems, "\n".join(problems)
