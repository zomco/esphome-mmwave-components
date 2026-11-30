"""Regression tests for mmwave_host MWCP_GIT_SHA source resolution."""
from __future__ import annotations

import asyncio
import importlib.util
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import types
import unittest
from unittest.mock import patch


ROOT = Path(__file__).resolve().parents[1]
MODULE_PATH = ROOT / "components" / "mmwave_host" / "__init__.py"


class _Invalid(Exception):
    pass


def _install_esphome_stubs():
    """Provide minimal in-memory esphome stubs only when esphome is absent."""
    flags: list[str] = []
    defines: list[str] = []
    sdkconfig: list[tuple[str, bool]] = []

    class _Var:
        def set_radar(self, _v):
            return None

    class _Proxy:
        Component = object()

        @property
        def esphome_ns(self):
            return self

        def namespace(self, _name):
            return self

        def class_(self, _name, *_bases):
            return self

        def new_Pvariable(self, _id):
            return _Var()

        async def register_component(self, _var, _config):
            return None

        async def get_variable(self, _id):
            return _Var()

        def add(self, _expr):
            return None

        def add_define(self, name):
            defines.append(name)

        def add_cxx_build_flag(self, flag):
            flags.append(flag)

    def _string(val):
        if not isinstance(val, str):
            raise _Invalid("expected string")
        return val

    def _int_range(min=None, max=None):
        def check(val):
            return val
        return check

    def _one_of(*_choices, **_kwargs):
        def check(val):
            return val
        return check

    def _length(**_kwargs):
        def check(val):
            return val
        return check

    class _Schema:
        def __init__(self, schema):
            self.schema = schema

        def extend(self, _other):
            return self

    class _Marker:
        def __init__(self, key):
            self.key = key

        def __hash__(self):
            return hash(self.key)

        def __eq__(self, other):
            return isinstance(other, _Marker) and self.key == other.key

    cg = _Proxy()
    cv = types.SimpleNamespace(
        Invalid=_Invalid,
        Schema=_Schema,
        COMPONENT_SCHEMA=object(),
        GenerateID=lambda: _Marker("id"),
        declare_id=lambda cls: cls,
        use_id=lambda cls: cls,
        Required=lambda k: _Marker(k),
        Optional=lambda k, default=None: _Marker(k),
        All=lambda *fns: fns[0],
        int_range=_int_range,
        one_of=_one_of,
        Length=_length,
        string=_string,
        boolean=bool,
    )
    wifi = types.SimpleNamespace(
        request_wifi_scan_completion_listener=lambda: None,
        request_wifi_scan_results=lambda: None,
        enable_runtime_roaming_suppression=lambda: None,
    )
    esp32 = types.SimpleNamespace(add_idf_sdkconfig_option=lambda k, v: sdkconfig.append((k, v)))
    const = types.SimpleNamespace(CONF_ID="id")

    class _CoroPriority:
        FINAL = -1000

    core = types.SimpleNamespace(
        CoroPriority=_CoroPriority,
        coroutine_with_priority=lambda _p: (lambda fn: fn),
        CORE=types.SimpleNamespace(config={"esphome": {"project": {"version": "v0.0.0-local.20261130"}}}),
    )
    esphome = types.ModuleType("esphome")
    comp_pkg = types.ModuleType("esphome.components")
    comp_pkg.wifi = wifi
    comp_pkg.esp32 = esp32

    modules = {
        "esphome": esphome,
        "esphome.codegen": cg,
        "esphome.config_validation": cv,
        "esphome.components": comp_pkg,
        "esphome.components.wifi": wifi,
        "esphome.components.esp32": esp32,
        "esphome.const": const,
        "esphome.core": core,
    }
    return modules, flags


def _load_mmwave_host():
    saved = {name: sys.modules.get(name) for name in list(sys.modules) if name == "esphome" or name.startswith("esphome.")}
    stubbed_names: list[str] = []
    flags_sink = None
    try:
        try:
            import esphome.codegen as cg  # type: ignore  # noqa: F401
            import esphome.config_validation as cv  # type: ignore  # noqa: F401
            using_real = True
        except ModuleNotFoundError:
            using_real = False
            stubs, flags_sink = _install_esphome_stubs()
            stubbed_names = list(stubs)
            sys.modules.update(stubs)

        spec = importlib.util.spec_from_file_location("test_mmwave_host_mod", MODULE_PATH)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module, using_real, flags_sink, (stubs if not using_real else {})
    finally:
        for name in stubbed_names:
            if name in saved and saved[name] is not None:
                sys.modules[name] = saved[name]
            else:
                sys.modules.pop(name, None)


def _git_init_commit(repo: Path, filename: str, content: str, message: str) -> str:
    repo.mkdir(parents=True, exist_ok=True)
    env = os.environ.copy()
    env["GIT_CEILING_DIRECTORIES"] = str(repo.parent.resolve())
    subprocess.check_call(["git", "init", "-q"], cwd=repo, env=env)
    subprocess.check_call(["git", "config", "user.email", "test@example.com"], cwd=repo, env=env)
    subprocess.check_call(["git", "config", "user.name", "Test"], cwd=repo, env=env)
    (repo / filename).write_text(content, encoding="utf-8")
    subprocess.check_call(["git", "add", filename], cwd=repo, env=env)
    subprocess.check_call(["git", "commit", "-q", "-m", message], cwd=repo, env=env)
    return subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=repo, env=env, text=True).strip().lower()


class MmwaveHostIdentityTest(unittest.TestCase):
    def setUp(self):
        self.mod, self.using_real, self.stub_flags, self.stubs = _load_mmwave_host()

    def test_independent_component_git_repo_uses_component_head(self):
        with tempfile.TemporaryDirectory() as tmp:
            base = Path(tmp)
            outer = base / "workspace"
            outer_sha = _git_init_commit(outer, "ws.txt", "ws\n", "workspace commit")
            inner = outer / "submodules" / "component"
            inner_sha = _git_init_commit(inner, "comp.txt", "comp\n", "component commit")
            self.assertNotEqual(outer_sha, inner_sha)
            self.assertEqual(self.mod.resolve_git_sha(inner), inner_sha)

    def test_snapshot_nested_inside_parent_git_repo_does_not_borrow_parent_sha(self):
        with tempfile.TemporaryDirectory() as tmp:
            outer = Path(tmp) / "workspace"
            outer_sha = _git_init_commit(outer, "ws.txt", "ws\n", "workspace commit")
            snapshot = outer / "tmp" / "snap-component"
            (snapshot / "components" / "mmwave_host").mkdir(parents=True)
            (snapshot / "components" / "mmwave_host" / "__init__.py").write_text("# snap\n", encoding="utf-8")
            self.assertEqual(self.mod._git_repo_head(snapshot), "")
            self.assertEqual(self.mod.resolve_git_sha(snapshot), "")
            self.assertNotEqual(self.mod.resolve_git_sha(snapshot), outer_sha)

    def test_explicit_snapshot_and_unknown_identities(self):
        explicit = "a" * 40
        patched = "a" * 12 + "+patch-" + "b" * 12
        with tempfile.TemporaryDirectory() as tmp:
            outer = Path(tmp) / "workspace"
            outer_sha = _git_init_commit(outer, "ws.txt", "ws\n", "workspace commit")
            snapshot = outer / "tmp" / "snap"
            snapshot.mkdir(parents=True)
            self.assertEqual(self.mod.resolve_git_sha(snapshot, explicit), explicit)
            self.assertEqual(self.mod.resolve_git_sha(snapshot, patched), patched)
            self.assertEqual(self.mod.resolve_git_sha(snapshot, "unknown"), "")
            self.assertNotEqual(self.mod.resolve_git_sha(snapshot, explicit), outer_sha)

    def test_mismatched_and_invalid_git_sha_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            repo = Path(tmp) / "comp"
            real_sha = _git_init_commit(repo, "f.txt", "1\n", "init")
            wrong_sha = ("0" if real_sha[0] != "0" else "1") * 40
            wrong_patched = f"{wrong_sha[:12]}+patch-{'c' * 12}"
            with self.assertRaises(self.mod.cv.Invalid):
                self.mod.resolve_git_sha(repo, wrong_sha)
            with self.assertRaises(self.mod.cv.Invalid):
                self.mod.resolve_git_sha(repo, wrong_patched)
            for bad in ("", "dev", "A" * 40, "a" * 41, f"{'a' * 12}+patch-{'b' * 30}", 'bad"quote'):
                with self.subTest(bad=bad), self.assertRaises(self.mod.cv.Invalid):
                    self.mod.validate_git_sha(bad)

    def test_to_code_emits_expected_cxx_build_flag_and_omits_snapshot_unknown(self):
        recorded: list[str] = [] if self.using_real else self.stub_flags

        def run_to_code(repo: Path, configured_sha: str | None) -> list[str]:
            recorded.clear()
            cfg = {
                "id": "host_link",
                self.mod.CONF_RADAR_ID: "radar",
                self.mod.CONF_FIRMWARE_VERSION: "v0.0.0-local.20261130",
                self.mod.CONF_RELEASE_CHANNEL: "development",
                self.mod.CONF_BUILD_PROFILE: "ld2410c-local-candidate",
                self.mod.CONF_LOG_PRESSURE_HZ: 0,
            }
            if configured_sha is not None:
                cfg[self.mod.CONF_GIT_SHA] = configured_sha
            with patch.object(self.mod, "_repo_root", return_value=repo):
                if self.using_real:
                    from esphome.core import CORE
                    fake_var = types.SimpleNamespace(set_radar=lambda _v: None)

                    async def _reg(*_args, **_kwargs):
                        return None

                    async def _get_var(*_args, **_kwargs):
                        return fake_var

                    with (
                        patch.object(self.mod.cg, "add_cxx_build_flag", side_effect=lambda f: recorded.append(f)),
                        patch.object(self.mod.cg, "new_Pvariable", return_value=fake_var),
                        patch.object(self.mod.cg, "register_component", side_effect=_reg),
                        patch.object(self.mod.cg, "get_variable", side_effect=_get_var),
                        patch.object(self.mod.cg, "add", return_value=None),
                        patch.object(self.mod.cg, "add_define", return_value=None),
                        patch.object(self.mod.wifi, "request_wifi_scan_completion_listener", create=True),
                        patch.object(self.mod.wifi, "request_wifi_scan_results", create=True),
                        patch.object(self.mod.wifi, "enable_runtime_roaming_suppression", create=True),
                        patch.object(self.mod, "add_idf_sdkconfig_option"),
                        patch.object(CORE, "config", {"esphome": {"project": {"version": "v0.0.0-local.20261130"}}}),
                    ):
                        asyncio.run(self.mod.to_code(cfg))
                else:
                    with patch.dict(sys.modules, self.stubs):
                        asyncio.run(self.mod.to_code(cfg))
            return list(recorded)

        with tempfile.TemporaryDirectory() as tmp:
            outer = Path(tmp) / "workspace"
            outer_sha = _git_init_commit(outer, "ws.txt", "ws\n", "workspace commit")
            snapshot = outer / "tmp" / "snap"
            (snapshot / "components" / "mmwave_host").mkdir(parents=True)

            # 1) Unconfigured snapshot nested inside parent repo MUST NOT emit parent SHA
            flags_unconfigured = run_to_code(snapshot, None)
            self.assertFalse(any("MWCP_GIT_SHA" in f for f in flags_unconfigured), flags_unconfigured)
            self.assertNotIn(outer_sha, "\n".join(flags_unconfigured))

            # 2) Explicit verified identity DOES enter C++ build flags
            patched_sha = "2169be7cba6e+patch-0123456789ab"
            flags_explicit = run_to_code(snapshot, patched_sha)
            self.assertIn(f'-DMWCP_GIT_SHA=\\"{patched_sha}\\"', flags_explicit)

            # 3) Explicit 'unknown' omits MWCP_GIT_SHA even on an actual git repo
            flags_unknown = run_to_code(outer, "unknown")
            self.assertFalse(any("MWCP_GIT_SHA" in f for f in flags_unknown), flags_unknown)


if __name__ == "__main__":
    unittest.main()
