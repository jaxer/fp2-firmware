"""Pinned downloads and offline verification, confined to ignored .tools/."""

import hashlib
import os
from pathlib import Path
import platform
import shutil
import subprocess
import tarfile
import urllib.request
from .build import ROOT, CONTAINER, locked, run

ARM_VERSION = "13.3.rel1"
ARM_SHA = {
    "darwin-arm64": "fb6921db95d345dc7e5e487dd43b745e3a5b4d5c0c7ca4f707347148760317b4",
    "darwin-x86_64": "1ab00742d1ed0926e6f227df39d767f8efab46f5250505c29cb81f548222d794",
    "x86_64": "95c011cee430e64dd6087c75c800f04b9c49832cc1000127a92a97f9c8d83af4",
    "aarch64": "c8824bffd057afce2259f7618254e840715f33523a3d4e4294f471208f976764",
}
ARM_BASE = "https://armkeil.blob.core.windows.net/developer/Files/downloads/gnu/13.3.rel1/binrel/"
TI_VERSION = "8.3.13"
TI_INSTALLER_SHA = "436d9cda768e042e61fd6ab1293d008eb23cc167b2a9a7db49766cd94d8f6bcd"
TI_PAYLOAD_SHA = "98d3ac544c0c392a2c302c15a7e382164be4e2688f3f1057d1c62bcc3d1c095f"
TI_PAGE = "https://www.ti.com/tool/download/C6000-CGT/8.3.13"
ARM = ROOT / ".tools/toolchains/arm"
TI = ROOT / ".tools/ti-cgt/ti-cgt-c6000_8.3.13"


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def ti_payload(root):
    h = hashlib.sha256()
    for folder in ("bin", "include", "lib"):
        for path in sorted((root / folder).rglob("*")):
            if path.is_file():
                h.update(
                    str(path.relative_to(root)).encode()
                    + b"\0"
                    + hashlib.sha256(path.read_bytes()).digest()
                )
    return h.hexdigest()


def verify_ti(root):
    root = Path(root)
    if not (root / "bin/cl6x").is_file() or any(
        not (root / name).is_dir() for name in ("bin", "include", "lib")
    ):
        raise ValueError(
            "TI 8.3.13 is missing or incomplete. Obtain "
            "ti_cgt_c6000_8.3.13_linux-x64_installer.bin from "
            + TI_PAGE
            + "; run python3 project.py toolchains acquire --ti-installer "
            ".tools/downloads/ti_cgt_c6000_8.3.13_linux-x64_installer.bin --accept-ti-license"
        )
    if ti_payload(root) != TI_PAYLOAD_SHA:
        raise ValueError(
            "TI bin/include/lib digest differs from locked 8.3.13; payload exists but changed"
        )


def download(url, output, expected):
    output.parent.mkdir(parents=True, exist_ok=True)
    if not output.exists():
        temporary = output.with_suffix(".download")
        try:
            urllib.request.urlretrieve(url, temporary)
            if digest(temporary) != expected:
                raise ValueError("download digest mismatch: " + url)
            temporary.replace(output)
        finally:
            temporary.unlink(missing_ok=True)
    if digest(output) != expected:
        raise ValueError("cached download digest mismatch: " + str(output))


def acquire(ti_installer=None, accept_ti=False, adopt_ti=None):
    if not ti_installer and not adopt_ti:
        verify_ti(Path(os.environ.get("FP2_TI_CGT", TI)).resolve())
    host = (
        "darwin-" if platform.system() == "Darwin" else ""
    ) + platform.machine().lower().replace("amd64", "x86_64")
    if host == "arm64":
        host = "aarch64"
    if host not in ARM_SHA:
        raise ValueError("unsupported ARM toolchain host: " + host)
    with locked(ROOT / ".tools/toolchains"):
        archive = (
            ROOT
            / ".tools/toolchains/downloads"
            / f"arm-gnu-toolchain-{ARM_VERSION}-{host}-arm-none-eabi.tar.xz"
        )
        download(ARM_BASE + archive.name, archive, ARM_SHA[host])
        if not ARM.exists():
            staging = ROOT / ".tools/toolchains/extract"
            staging.mkdir(exist_ok=True)
            with tarfile.open(archive) as package:
                package.extractall(staging, filter="data")
            (staging / archive.name.removesuffix(".tar.xz")).rename(ARM)
            staging.rmdir()
        if adopt_ti:
            source = Path(adopt_ti).resolve()
            verify_ti(source)
            if not TI.exists():
                shutil.copytree(source, TI)
        elif ti_installer:
            if not accept_ti:
                raise ValueError(
                    "review TI terms at "
                    + TI_PAGE
                    + "; installation requires --accept-ti-license"
                )
            source = Path(ti_installer).resolve()
            if digest(source) != TI_INSTALLER_SHA:
                raise ValueError("TI installer digest mismatch")
            TI.parent.mkdir(parents=True, exist_ok=True)
            run(
                [
                    os.environ.get(
                        "DOCKER",
                        shutil.which("docker") or str(Path.home() / ".rd/bin/docker"),
                    ),
                    "run",
                    "--rm",
                    "--platform",
                    "linux/amd64",
                    "-v",
                    str(source) + ":/installer:ro",
                    "-v",
                    str(TI.parent) + ":/w",
                    CONTAINER,
                    "sh",
                    "-ec",
                    "cp /installer /tmp/install; chmod +x /tmp/install; /tmp/install --mode unattended --prefix /w",
                ]
            )
        else:
            print(
                "TI installer is owner-supplied; download Linux x64 8.3.13 from "
                + TI_PAGE
            )
        run(
            [
                "python3",
                "-m",
                "tools.build.fetch_radar_gtrack",
                "--output",
                ".tools/radar-gtrack",
                *(["--check"] if (ROOT / ".tools/radar-gtrack").is_dir() else []),
            ]
        )
    verify()


def verify():
    from .build import prefix

    arm = prefix("arm") + "gcc"
    version = subprocess.check_output([arm, "--version"], text=True).splitlines()[0]
    if "13.3.1" not in version or "13.3.Rel1" not in version:
        raise ValueError("requires Arm GNU Toolchain 13.3.Rel1: " + version)
    print("ARM: " + version)
    host = (
        "darwin-" if platform.system() == "Darwin" else ""
    ) + platform.machine().lower().replace("amd64", "x86_64")
    if host == "arm64":
        host = "aarch64"
    archive = (
        ROOT
        / ".tools/toolchains/downloads"
        / f"arm-gnu-toolchain-{ARM_VERSION}-{host}-arm-none-eabi.tar.xz"
    )
    if not archive.is_file() or digest(archive) != ARM_SHA[host]:
        raise ValueError(
            "verified Arm archive missing or changed; run project.py toolchains acquire"
        )
    # Compare the selected compiler/linker to the independently pinned archive,
    # including explicit ARM_PREFIX overrides rather than trusting a version string.
    with tarfile.open(archive) as package:
        top = archive.name.removesuffix(".tar.xz")
        for name in ("gcc", "as", "ld"):
            member = package.extractfile(top + "/bin/arm-none-eabi-" + name)
            if member is None:
                raise ValueError("missing Arm archive tool " + name)
            executable = shutil.which(prefix("arm") + name)
            if not executable or hashlib.sha256(member.read()).hexdigest() != digest(
                executable
            ):
                raise ValueError(
                    "selected Arm " + name + " differs from locked archive"
                )
    print("ARM archive SHA-256 " + ARM_SHA[host])
    cgt = Path(os.environ.get("FP2_TI_CGT", TI)).resolve()
    verify_ti(cgt)
    print("TI: 8.3.13 bin/include/lib SHA-256 " + TI_PAYLOAD_SHA)
    run(
        [
            "python3",
            "-m",
            "tools.build.fetch_radar_gtrack",
            "--output",
            ".tools/radar-gtrack",
            "--check",
        ]
    )
    print("TI Linux/amd64 container: " + CONTAINER)
    print(
        "GNU C6X portability build is optional; set DSS_PREFIX to tic6x-none-elf- GCC 15.2.0 (not used by shipped images)."
    )
    return dict(
        arm_version=version,
        arm_archive_sha256=ARM_SHA[host],
        ti_version=TI_VERSION,
        ti_payload_sha256=TI_PAYLOAD_SHA,
        container=CONTAINER,
    )


def acquire_c6x(jobs=4):
    """Optional portability compiler. Pinned upstream prereqs supply GMP/MPFR/MPC."""
    root = ROOT / ".tools/dss-toolchain"
    with locked(root):
        for name, url, checksum in (
            (
                "gcc-15.2.0",
                "https://ftp.gnu.org/gnu/gcc/gcc-15.2.0/gcc-15.2.0.tar.xz",
                "438fd996826b0c82485a29da03a72d71d6e3541a83ec702df4271f6fe025d24e",
            ),
            (
                "binutils-2.44",
                "https://ftp.gnu.org/gnu/binutils/binutils-2.44.tar.xz",
                "ce2017e059d63e67ddb9240e9d4ec49c2893605035cd60e92ad53177f4377237",
            ),
        ):
            archive = root / (name + ".tar.xz")
            download(url, archive, checksum)
            if not (root / name).exists():
                with tarfile.open(archive) as package:
                    package.extractall(root, filter="data")
        source = root / "gcc-15.2.0"
        # The script/checksums are covered by the pinned GCC tarball. Use HTTPS.
        script = (
            (source / "contrib/download_prerequisites")
            .read_text()
            .replace("http://gcc.gnu.org/", "https://gcc.gnu.org/")
        )
        run(
            ["sh", "-c", script, "download_prerequisites", "--no-isl", "--verify"],
            cwd=source,
        )
        installed = root / "prefix"
        env = dict(
            os.environ,
            PATH=str(installed / "bin") + os.pathsep + os.environ.get("PATH", ""),
        )
        common = [
            "--target=tic6x-none-elf",
            "--prefix=" + str(installed),
            "--disable-nls",
        ]
        configs = [
            (
                "binutils-2.44",
                "binutils-build",
                common
                + [
                    "--disable-gdb",
                    "--disable-gdbserver",
                    "--disable-gold",
                    "--disable-gprof",
                    "--disable-gprofng",
                    "--disable-sim",
                    "--disable-werror",
                    "--disable-libctf",
                    "--without-zstd",
                    "--without-debuginfod",
                ],
            ),
            (
                "gcc-15.2.0",
                "gcc-build",
                common
                + [
                    "--with-gnu-as",
                    "--with-gnu-ld",
                    "--disable-bootstrap",
                    "--disable-multilib",
                    "--disable-libssp",
                    "--disable-libquadmath",
                    "--disable-libatomic",
                    "--disable-threads",
                    "--without-headers",
                    "--disable-shared",
                    "--disable-libgomp",
                    "--without-isl",
                    "--with-system-zlib",
                    "--enable-languages=c,lto",
                ],
            ),
        ]
        for source_name, build_name, flags in configs:
            directory = root / build_name
            directory.mkdir(exist_ok=True)
            run([root / source_name / "configure", *flags], cwd=directory, env=env)
            targets = (
                ["all-gcc", "all-target-libgcc"]
                if source_name.startswith("gcc")
                else []
            )
            run(["make", "-j" + str(jobs), *targets], cwd=directory, env=env)
            targets = (
                ["install-gcc", "install-target-libgcc"] if targets else ["install"]
            )
            run(["make", *targets], cwd=directory, env=env)
    print(
        subprocess.check_output(
            [installed / "bin/tic6x-none-elf-gcc", "--version"], text=True
        ).splitlines()[0]
    )
