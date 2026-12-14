"""Include boundaries between the firmware layers.

`radar/dsp` may include only DSP and `contracts`, directly or transitively;
perception may add DSP; platform and apps sit on top; the loader stands alone.
Headers under an `internal/` directory belong to exactly one source file.
"""

from collections import defaultdict
import posixpath
from pathlib import Path
import re
import subprocess

import pytest

from tests.support import CC, C_FLAGS, FW, ROOT

ALLOWED = {
    "dsp": {"dsp", "contracts"},
    "perception": {"perception", "dsp", "contracts"},
    "platform": {"platform", "dsp", "perception", "contracts", "loader"},
    "apps": {"apps", "platform", "dsp", "perception", "contracts", "loader"},
    "contracts": {"contracts"},
    "loader": {"loader", "contracts"},
}
PRIVATE_OWNERS = {
    "radar/perception/tracking/internal": "radar/perception/tracking/radar.c",
    "radar/dsp/capon/internal": "radar/dsp/capon/dss_angle.c",
}
SOURCE_SUFFIXES = (".c", ".h", ".inc", ".S")
INCLUDE = re.compile(r"^\s*#\s*include\b\s*([^\n]+)", re.M)
EXTERNAL = {
    "assert.h",
    "algorithm",
    "array",
    "c6x.h",
    "c6x_intrinsics.h",
    "float.h",
    "math.h",
    "stdbool.h",
    "stddef.h",
    "stdint.h",
    "stdio.h",
    "stdlib.h",
    "string.h",
    "ti/alg/gtrack/gtrack.h",
}


def directives(text):
    """(name, is_angle_bracket) per #include; is_angle_bracket is None for a macro include."""
    text = re.sub(
        r"/\*.*?\*/|//[^\n]*", lambda m: "\n" * m[0].count("\n"), text, flags=re.S
    )
    result = []
    for value in INCLUDE.findall(text):
        match = re.fullmatch(r'([<"])([^>"\n]+)[>"]\s*', value)
        result.append((match[2], match[1] == "<") if match else (value, None))
    return result


def layer(name):
    parts = Path(name).parts
    if parts[0] == "radar" and len(parts) > 2:
        return parts[1]
    return parts[0]


def graph_for(files):
    """Resolve every include of {path: text} to a path; return (graph, errors)."""
    names = defaultdict(list)
    for name in files:
        if Path(name).suffix in (".h", ".inc"):
            names[Path(name).name].append(name)
    graph, errors = {}, []
    for name, text in files.items():
        if (
            not name.startswith(("radar/", "contracts/", "loader/"))
            or Path(name).suffix not in SOURCE_SUFFIXES
        ):
            continue
        edges = []
        for include, external in directives(text):
            if external is None:
                errors.append(
                    f"{name}: non-literal include must be reviewed: {include}"
                )
                continue
            local = posixpath.normpath((Path(name).parent / include).as_posix())
            candidates = (
                [local]
                if local in files
                else [include]
                if include in files
                else names[include]
            )
            if external and not candidates and include in EXTERNAL:
                continue
            if len(candidates) != 1:
                errors.append(f"{name}: unresolved/ambiguous include {include!r}")
            else:
                edges.append(candidates[0])
        graph[name] = edges
    return graph, errors


def violations(graph, private_owners=None):
    errors = []
    for source, targets in graph.items():
        for target in targets:
            for prefix, owner in (private_owners or {}).items():
                if target.startswith(prefix + "/") and source != owner:
                    errors.append(
                        f"private implementation dependency: {source} -> {target}; owner is {owner}"
                    )
            permitted = ALLOWED.get(layer(source), set())
            if source.startswith("loader/platform/"):
                permitted = permitted | {"platform"}
            if layer(target) not in permitted:
                errors.append(f"forbidden dependency: {source} -> {target}")
        if source.startswith("radar/dsp/"):
            todo, seen = [(source, [source])], set()
            while todo:
                node, route = todo.pop()
                for target in graph.get(node, []):
                    if target in seen:
                        continue
                    seen.add(target)
                    if layer(target) not in {"dsp", "contracts"}:
                        errors.append(
                            "DSP transitive dependency: "
                            + " -> ".join(route + [target])
                        )
                    else:
                        todo.append((target, route + [target]))
    return errors


def firmware_files():
    files = {}
    for layer_root in ("radar", "contracts", "loader"):
        for path in (ROOT / layer_root).rglob("*"):
            if path.is_file() and path.suffix in SOURCE_SUFFIXES:
                files[path.relative_to(ROOT).as_posix()] = path.read_text()
    return files


def test_firmware_tree_respects_the_layer_boundaries():
    graph, errors = graph_for(firmware_files())
    errors += violations(graph, PRIVATE_OWNERS)
    assert not errors, "\n".join(errors)


def test_comments_and_conditionals_are_parsed():
    text = '/* #include "wrong.h" */\n#if OPTIONAL\n #include "real.h"\n#endif\n// #include "wrong.h"'
    assert [name for name, _ in directives(text)] == ["real.h"]


def test_direct_and_transitive_dsp_edges_are_reported():
    assert violations({"radar/dsp/a.h": ["radar/apps/b.h"]})
    graph = {
        "radar/dsp/a.h": ["contracts/b.h"],
        "contracts/b.h": ["radar/platform/c.h"],
    }
    assert any("transitive" in error for error in violations(graph))
    assert violations({"radar/dsp/a.h": ["contracts/b.h"]}) == []


def test_unknown_and_ambiguous_headers_are_errors():
    _, errors = graph_for({"radar/dsp/a.c": '#include "missing.h"'})
    assert errors
    files = {"radar/dsp/a.c": '#include "b.h"', "radar/apps/b.h": "", "loader/b.h": ""}
    assert graph_for(files)[1]
    files["radar/dsp/b.h"] = ""
    assert graph_for(files)[0]["radar/dsp/a.c"] == ["radar/dsp/b.h"]


def test_angle_brackets_and_macros_cannot_bypass_the_boundary():
    for include in ("#include <bad.h>", "#include<bad.h>"):
        graph, errors = graph_for(
            {"radar/dsp/a.h": include, "radar/platform/bad.h": ""}
        )
        assert not errors
        assert violations(graph)
    assert graph_for({"radar/dsp/a.h": "#include CHOSEN_HEADER"})[1]
    assert graph_for({"radar/dsp/a.h": "#include <unlisted_library.h>"})[1]
    for header in ("stdint.h", "stdlib.h"):
        assert graph_for({"radar/dsp/a.h": "#include <" + header + ">"})[1] == []


@pytest.mark.parametrize("include", ["../platform/b.h", "radar/platform/b.h"])
def test_relative_and_root_paths_resolve_to_the_same_layer(include):
    graph, errors = graph_for(
        {"radar/dsp/a.h": f'#include "{include}"', "radar/platform/b.h": ""}
    )
    assert not errors
    assert violations(graph)


def test_only_the_owner_may_include_a_private_implementation():
    owner = "radar/perception/tracking/radar.c"
    target = "radar/perception/tracking/internal/radar_points_impl.h"
    rule = {"radar/perception/tracking/internal": owner}
    assert violations({owner: [target]}, rule) == []
    for source in ("radar/perception/tracking/radar.h", "radar/apps/normal/mss_app.c"):
        assert any(
            "private implementation" in error
            for error in violations({source: [target]}, rule)
        )


def compiles_alone(header, *flags):
    command = [CC, *C_FLAGS, "-fsyntax-only", "-x", "c", "-", *flags]
    return subprocess.run(
        command,
        input=f'#include "{header}"\n',
        text=True,
        capture_output=True,
        cwd=ROOT,
    )


@pytest.mark.parametrize(
    "header",
    [
        "radar_points.h",
        "radar_estimation.h",
        "radar_tracks.h",
        "radar_frame.h",
    ],
)
def test_public_tracker_headers_are_self_contained(header):
    result = compiles_alone(header, *FW.include_flags())
    assert result.returncode == 0, result.stderr


@pytest.mark.parametrize(
    "header", ["radar_core.h", "sleep_dpm_wire.h", "radar_sleep_result.h"]
)
def test_sleep_wire_headers_need_only_the_ipc_contract(header):
    result = compiles_alone(header, "-Icontracts/radar_ipc")
    assert result.returncode == 0, result.stderr
