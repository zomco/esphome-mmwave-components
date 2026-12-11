"""No network, GitHub writes or hardware required."""
import importlib.util
import json
import shutil
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import zipfile

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('releases', ROOT / 'scripts/releases.py')
r = importlib.util.module_from_spec(spec)
spec.loader.exec_module(r)

ALPHA = 'v0.0.0-alpha.999'
LD2450_FACTORY = 'tests/ld2450-esp32c3.factory.yaml'
LD2450_CORE = 'tests/ld2450-esp32c3.yaml'
LD2410B_FACTORY = 'tests/ld2410b-esp32c3.factory.yaml'
LD2410B_CORE = 'tests/ld2410b-esp32c3.yaml'
LD2410C_FACTORY = 'tests/ld2410c-esp32c3.factory.yaml'
LD2410C_CORE = 'tests/ld2410c-esp32c3.yaml'
LD2420_FACTORY = 'tests/ld2420-esp32c3.factory.yaml'
LD2420_CORE = 'tests/ld2420-esp32c3.yaml'
LD2452_FACTORY = 'tests/ld2452-esp32c3.factory.yaml'
LD2452_CORE = 'tests/ld2452-esp32c3.yaml'
R60_FACTORY = 'tests/r60abd1-esp32c3.factory.yaml'


class Ld2450FactoryStampTest(unittest.TestCase):
    """The LD2450 factory carries the host channel override the publisher stamps.

    The factory body holds an mmwave_host: release_channel placeholder because
    the LD2450 host configuration lives in the included core file; without it
    a stamped Alpha project would keep a development channel and to_code()
    rejects that combination during code generation.
    """

    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        root = Path(self.temp.name)
        (root / LD2450_FACTORY).parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(ROOT / LD2450_FACTORY, root / LD2450_FACTORY)
        saved = r.ROOT
        r.ROOT = root
        self.addCleanup(setattr, r, 'ROOT', saved)
        self.root = root

    def test_stamp_writes_alpha_channel_next_to_the_version(self):
        stamped = (self.root / LD2450_FACTORY).read_text(encoding='utf-8')
        self.assertIn('version: dev', stamped)
        self.assertRegex(stamped, r'(?m)^\s*release_channel:\s*development\s*$')
        r.stamp(LD2450_FACTORY, ALPHA)
        stamped = (self.root / LD2450_FACTORY).read_text(encoding='utf-8')
        self.assertIn(f'version: "{ALPHA}"', stamped)
        self.assertIn('release_channel: alpha', stamped)
        self.assertNotRegex(stamped, r'(?m)^\s*release_channel:\s*development\s*$')
        self.assertIn('mmwave_host:', stamped)

    def test_unstamped_factory_and_core_stay_development(self):
        factory = (ROOT / LD2450_FACTORY).read_text(encoding='utf-8')
        core = (ROOT / LD2450_CORE).read_text(encoding='utf-8')
        self.assertIn('version: dev', factory)
        self.assertRegex(factory, r'(?m)^\s*release_channel:\s*development\s*$')
        self.assertRegex(core, r'(?m)^\s*release_channel:\s*development\s*$')
        self.assertIn('firmware_version: dev', core)
        self.assertNotIn(ALPHA, factory)


class _Factory1dStampMixin:
    """Shared stamp -> !include -> host release_channel check for 1D factory configs."""

    MODEL: str
    FACTORY_PATH: str
    CORE_PATH: str

    def _copy_model_tree(self, root: Path) -> None:
        for rel in (
            self.FACTORY_PATH,
            self.CORE_PATH,
            f'tests/common/{self.MODEL}.yaml',
            'tests/common/_device.yaml',
            'tests/common/_areas_1d.yaml',
        ):
            dest = root / rel
            dest.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(ROOT / rel, dest)
        shutil.copytree(ROOT / 'components', root / 'components')

    def _merge_simple(self, factory_path: Path) -> tuple[str | None, str | None]:
        """Minimal package merge of project.version and mmwave_host.release_channel."""
        import re as _re
        factory_text = factory_path.read_text(encoding='utf-8')
        core_match = _re.search(r'^\s*core:\s*!include\s+(\S+)\s*$', factory_text, _re.M)
        self.assertIsNotNone(core_match)
        core_text = (factory_path.parent / core_match.group(1)).read_text(encoding='utf-8')
        proj_ver = None
        host_ch = None
        for text in (core_text, factory_text):
            m_ver = _re.search(r'(?m)^esphome:\s*(?:\n[ \t]+.*)*?\n[ \t]+project:\s*(?:\n[ \t]+.*)*?\n[ \t]+version:\s*["\']?([^"\'\s#]+)', text)
            if m_ver:
                proj_ver = m_ver.group(1)
            m_ch = _re.search(r'(?m)^mmwave_host:\s*(?:\n[ \t]+.*)*?\n[ \t]+release_channel:\s*["\']?([^"\'\s#]+)', text)
            if m_ch:
                host_ch = m_ch.group(1)
        return proj_ver, host_ch

    def _expected_ota_url(self) -> str:
        return f'https://zomco.github.io/mmwave-flasher/{self.MODEL}-ESP32-C3/manifest.json'

    def test_unstamped_factory_and_core_stay_development(self):
        factory = (ROOT / self.FACTORY_PATH).read_text(encoding='utf-8')
        core = (ROOT / self.CORE_PATH).read_text(encoding='utf-8')
        self.assertIn('version: dev', factory)
        self.assertRegex(factory, r'(?m)^\s*release_channel:\s*development\s*$')
        self.assertRegex(core, r'(?m)^\s*release_channel:\s*development\s*$')
        self.assertIn('firmware_version: dev', core)
        self.assertIn(self._expected_ota_url(), factory)
        self.assertNotIn('https://zomco.github.io/mmwave-component/', factory)
        self.assertNotIn('improv_serial:', factory)
        self.assertNotIn(ALPHA, factory)

    def test_stamp_updates_project_and_channel_and_rejects_invalid(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self._copy_model_tree(root)
            factory_path = root / self.FACTORY_PATH
            with patch.object(r, 'ROOT', root):
                # Beta / local tags must be rejected without modifying the file
                before = factory_path.read_bytes()
                for bad in ('v0.1.0-beta.1', 'v0.0.0-local.20261130'):
                    with self.subTest(bad=bad), self.assertRaises(ValueError):
                        r.stamp(self.FACTORY_PATH, bad)
                    self.assertEqual(factory_path.read_bytes(), before)

                # Valid drill Alpha stamps both version and release_channel
                r.stamp(self.FACTORY_PATH, ALPHA)
                proj_ver, host_ch = self._merge_simple(factory_path)
                self.assertEqual(proj_ver, ALPHA)
                self.assertEqual(host_ch, 'alpha')
                stamped = factory_path.read_text(encoding='utf-8')
                self.assertNotRegex(stamped, r'(?m)^\s*release_channel:\s*development\s*$')
                self.assertIn(self._expected_ota_url(), stamped)

                # Re-stamping an already-stamped file must fail cleanly
                with self.assertRaises(ValueError):
                    r.stamp(self.FACTORY_PATH, ALPHA)

    def test_missing_host_placeholder_rejected_and_esphome_config_if_available(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self._copy_model_tree(root)
            factory_path = root / self.FACTORY_PATH
            # Removing the mmwave_host block mimics the pre-C16 template defect:
            # stamp only sets project.version, leaving merged release_channel=development.
            original_lines = factory_path.read_text(encoding='utf-8').splitlines(keepends=True)
            stripped = []
            skip = False
            for line in original_lines:
                if line.startswith('mmwave_host:'):
                    skip = True
                    continue
                if skip and (line.startswith(' ') or line.strip() == ''):
                    continue
                skip = False
                stripped.append(line)
            factory_path.write_text(''.join(stripped), encoding='utf-8')
            with patch.object(r, 'ROOT', root):
                r.stamp(self.FACTORY_PATH, ALPHA)
            proj_ver, host_ch = self._merge_simple(factory_path)
            self.assertEqual(proj_ver, ALPHA)
            self.assertEqual(host_ch, 'development')

        # When ESPHome is present (e.g. .venv-esphome), run real config merge &
        # to_code() channel enforcement on isolated copies of both valid & broken configs.
        try:
            import asyncio
            from esphome import config as esphome_config
            from esphome.core import CORE
        except ModuleNotFoundError:
            return

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self._copy_model_tree(root)
            with patch.object(r, 'ROOT', root):
                r.stamp(self.FACTORY_PATH, ALPHA)
            factory_path = root / self.FACTORY_PATH
            CORE.reset()
            CORE.config_path = factory_path
            CORE.dashboard = None
            raw = esphome_config.load_config(command_line_substitutions={})
            self.assertEqual(raw['esphome']['project']['version'], ALPHA)
            self.assertEqual(raw['mmwave_host']['release_channel'], 'alpha')
            self.assertEqual(raw['update'][0]['source'], self._expected_ota_url())
            validated = esphome_config.validate_config(raw, {})
            self.assertEqual(validated['esphome']['project']['version'], ALPHA)
            self.assertEqual(validated['mmwave_host']['release_channel'], 'alpha')

            mm_spec = importlib.util.spec_from_file_location(
                'test_real_mmwave_host', root / 'components' / 'mmwave_host' / '__init__.py'
            )
            mm_mod = importlib.util.module_from_spec(mm_spec)
            mm_spec.loader.exec_module(mm_mod)
            fake_var = type('V', (), {'set_radar': lambda *_: None})()

            async def _noop_async(*_args, **_kwargs):
                return None

            flags_ok: list[str] = []
            with (
                patch.object(CORE, 'config', validated),
                patch.object(mm_mod.cg, 'new_Pvariable', return_value=fake_var),
                patch.object(mm_mod.cg, 'register_component', side_effect=_noop_async),
                patch.object(mm_mod.cg, 'get_variable', side_effect=_noop_async),
                patch.object(mm_mod.cg, 'add', return_value=None),
                patch.object(mm_mod.cg, 'add_cxx_build_flag', side_effect=lambda f: flags_ok.append(f)),
                patch.object(mm_mod.cg, 'add_define', return_value=None),
                patch.object(mm_mod.wifi, 'request_wifi_scan_completion_listener', create=True),
                patch.object(mm_mod.wifi, 'request_wifi_scan_results', create=True),
                patch.object(mm_mod.wifi, 'enable_runtime_roaming_suppression', create=True),
                patch.object(mm_mod, 'add_idf_sdkconfig_option'),
            ):
                asyncio.run(mm_mod.to_code(dict(validated['mmwave_host'])))
            self.assertIn('-DMWCP_RELEASE_CHANNEL=\\"alpha\\"', flags_ok)

            # Negative merged control: force host release_channel back to development
            # with Alpha project version; real mmwave_host.to_code MUST reject it.
            bad_host_cfg = dict(validated['mmwave_host'])
            bad_host_cfg['release_channel'] = 'development'
            with (
                patch.object(CORE, 'config', validated),
                patch.object(mm_mod.cg, 'new_Pvariable', return_value=fake_var),
                patch.object(mm_mod.cg, 'register_component', side_effect=_noop_async),
                patch.object(mm_mod.cg, 'get_variable', side_effect=_noop_async),
                patch.object(mm_mod.cg, 'add', return_value=None),
                patch.object(mm_mod.cg, 'add_cxx_build_flag', return_value=None),
                patch.object(mm_mod.wifi, 'request_wifi_scan_completion_listener', create=True),
                patch.object(mm_mod.wifi, 'request_wifi_scan_results', create=True),
                patch.object(mm_mod.wifi, 'enable_runtime_roaming_suppression', create=True),
                self.assertRaises(mm_mod.cv.Invalid),
            ):
                asyncio.run(mm_mod.to_code(bad_host_cfg))


class Ld2410cFactoryStampTest(_Factory1dStampMixin, unittest.TestCase):
    """LD2410C factory stamps both project.version and mmwave_host.release_channel."""

    MODEL = 'ld2410c'
    FACTORY_PATH = LD2410C_FACTORY
    CORE_PATH = LD2410C_CORE


class Ld2410bFactoryStampTest(_Factory1dStampMixin, unittest.TestCase):
    """LD2410B factory stamps both project.version and mmwave_host.release_channel."""

    MODEL = 'ld2410b'
    FACTORY_PATH = LD2410B_FACTORY
    CORE_PATH = LD2410B_CORE


class Ld2420FactoryStampTest(_Factory1dStampMixin, unittest.TestCase):
    """LD2420 factory stamps both project.version and mmwave_host.release_channel."""

    MODEL = 'ld2420'
    FACTORY_PATH = LD2420_FACTORY
    CORE_PATH = LD2420_CORE


class R60FactoryStampTest(unittest.TestCase):
    def test_r60_factory_stamps_alpha(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / R60_FACTORY).parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(ROOT / R60_FACTORY, root / R60_FACTORY)
            saved = r.ROOT
            r.ROOT = root
            try:
                r.stamp(R60_FACTORY, ALPHA)
                stamped = (root / R60_FACTORY).read_text(encoding='utf-8')
                self.assertIn(f'version: "{ALPHA}"', stamped)
                self.assertIn('release_channel: alpha', stamped)
            finally:
                r.ROOT = saved


class ChannelVersionMismatchTest(unittest.TestCase):
    def test_beta_version_is_rejected_by_stamp(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / LD2450_FACTORY).parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(ROOT / LD2450_FACTORY, root / LD2450_FACTORY)
            saved = r.ROOT
            r.ROOT = root
            try:
                with self.assertRaises(ValueError):
                    r.stamp(LD2450_FACTORY, 'v0.0.0-beta.1')
                stamped = (root / LD2450_FACTORY).read_text(encoding='utf-8')
                self.assertIn('version: dev', stamped)
                self.assertIn('release_channel: development', stamped)
            finally:
                r.ROOT = saved

    def test_malformed_version_is_rejected(self):
        with self.assertRaises(ValueError):
            r.channel('v0.0.0-local.20261129')
        with self.assertRaises(ValueError):
            r.channel('not-a-version')


class BetaPromotionTest(unittest.TestCase):
    """Beta promotes tested Alpha bytes: same bundle content, new metadata."""

    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.alpha_dir = Path(self.temp.name) / 'alpha'
        self.alpha_dir.mkdir()

    def _write(self, rel, data):
        path = self.alpha_dir / rel
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)

    def _build_alpha_bundle(self):
        app = b'synthetic alpha app bytes'
        ota = b'synthetic alpha ota bytes'
        manifest = {
            'name': 'LD2450 local candidate',
            'version': ALPHA,
            'builds': [{
                'chipFamily': 'ESP32-C3',
                'parts': [{'path': 'ld2450.factory.bin', 'offset': 0,
                           'sha256': r.hashlib.sha256(app).hexdigest()}],
                'ota': {'path': 'ld2450.ota.bin', 'sha256': r.hashlib.sha256(ota).hexdigest()},
            }],
        }
        manifest_bytes = (json.dumps(manifest, indent=2) + '\n').encode()
        self._write('ld2450-ESP32-C3/manifest.json', manifest_bytes)
        self._write('ld2450-ESP32-C3/ld2450.factory.bin', app)
        self._write('ld2450-ESP32-C3/ld2450.ota.bin', ota)
        files = {
            'ld2450-ESP32-C3/manifest.json': r.sha(manifest_bytes),
            'ld2450-ESP32-C3/ld2450.factory.bin': r.sha(app),
            'ld2450-ESP32-C3/ld2450.ota.bin': r.sha(ota),
        }
        meta = {
            'schemaVersion': 1,
            'id': ALPHA,
            'version': ALPHA,
            'channel': 'alpha',
            'binaryVersion': ALPHA,
            'sourceCommit': 'a' * 40,
            'esphomeVersion': '2026.9.1',
            'publishedAt': '2026-11-29T00:00:00+00:00',
            'firmware': [{
                'radarId': 'ld2450',
                'chipFamily': 'ESP32-C3',
                'boardIds': ['esp32-c3-supermini'],
                'manifest': f'firmware/{ALPHA}/ld2450-ESP32-C3/manifest.json',
                'manifestSha256': files['ld2450-ESP32-C3/manifest.json'],
            }],
            'files': files,
        }
        bundle_path = self.alpha_dir / 'firmware-bundle.zip'
        with zipfile.ZipFile(bundle_path, 'w', zipfile.ZIP_DEFLATED) as bundle:
            for name, content in files.items():
                bundle.writestr(name, self.alpha_dir.joinpath(*name.split('/')).read_bytes())
        meta['bundleSha256'] = r.sha(bundle_path.read_bytes())
        r.write(self.alpha_dir / 'release.json', meta)
        return meta

    def test_promote_keeps_alpha_bytes_and_records_provenance(self):
        meta = self._build_alpha_bundle()
        output = Path(self.temp.name) / 'beta'
        r.promote(self.alpha_dir, output, 'v0.0.0-beta.1', 'MM-C8 device window evidence')
        promoted = json.loads((output / 'release.json').read_text(encoding='utf-8'))
        self.assertEqual(promoted['channel'], 'beta')
        self.assertEqual(promoted['promotedFrom'], ALPHA)
        self.assertEqual(promoted['binaryVersion'], ALPHA)
        self.assertEqual(promoted['files'], meta['files'])
        # Promotion copies the tested Alpha bundle bytes; nothing is rebuilt.
        self.assertEqual(
            (output / 'firmware-bundle.zip').read_bytes(),
            (self.alpha_dir / 'firmware-bundle.zip').read_bytes(),
        )
        r.validate_bundle(promoted, output / 'firmware-bundle.zip')

    def test_promote_rejects_untested_evidence(self):
        meta = self._build_alpha_bundle()
        output = Path(self.temp.name) / 'beta'
        with self.assertRaises(ValueError):
            r.promote(self.alpha_dir, output, 'v0.0.0-beta.1', '  ')
        with self.assertRaises(ValueError):
            r.promote(self.alpha_dir, output, 'v1.0.0-beta.1', 'evidence')  # different X.Y.Z


class ReleaseTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.build = self.root / 'build/r60abd1-ESP32-C3'
        self.ld2450_build = self.root / 'build/ld2450-ESP32-C3'
        self.ld2410c_build = self.root / 'build/ld2410c-ESP32-C3'
        self.ld2410b_build = self.root / 'build/ld2410b-ESP32-C3'
        self.ld2420_build = self.root / 'build/ld2420-ESP32-C3'
        self.ld2452_build = self.root / 'build/ld2452-ESP32-C3'
        self.ld2453_build = self.root / 'build/ld2453-ESP32-C3'
        self.ld2454_build = self.root / 'build/ld2454-ESP32-C3'
        self.ld2411s_build = self.root / 'build/ld2411s-ESP32-C3'
        self.rd03e_build = self.root / 'build/rd03e-ESP32-C3'
        self.ld2412_build = self.root / 'build/ld2412-ESP32-C3'
        self.build.mkdir(parents=True)
        self.ld2450_build.mkdir(parents=True)
        self.ld2410c_build.mkdir(parents=True)
        self.ld2410b_build.mkdir(parents=True)
        self.ld2420_build.mkdir(parents=True)
        self.ld2452_build.mkdir(parents=True)
        self.ld2453_build.mkdir(parents=True)
        self.ld2454_build.mkdir(parents=True)
        self.ld2411s_build.mkdir(parents=True)
        self.rd03e_build.mkdir(parents=True)
        self.ld2412_build.mkdir(parents=True)
        self.version = 'v1.0.0-alpha.1'
        self.manifest = {'name': 'R60ABD1', 'version': self.version, 'builds': [{'chipFamily': 'ESP32-C3', 'parts': [{'path': 'factory.bin', 'offset': 0}], 'ota': {'path': 'ota.bin', 'md5': r.hashlib.md5(b'ota').hexdigest()}}]}
        r.write(self.build / 'manifest.json', self.manifest)
        (self.build / 'factory.bin').write_bytes(b'factory')
        (self.build / 'ota.bin').write_bytes(b'ota')
        for build_dir, model_id in (
            (self.ld2450_build, 'ld2450'),
            (self.ld2410c_build, 'ld2410c'),
            (self.ld2410b_build, 'ld2410b'),
            (self.ld2420_build, 'ld2420'),
            (self.ld2452_build, 'ld2452'),
            (self.ld2453_build, 'ld2453'),
            (self.ld2454_build, 'ld2454'),
            (self.ld2411s_build, 'ld2411s'),
            (self.rd03e_build, 'rd03e'),
            (self.ld2412_build, 'ld2412'),
        ):
            ota_bytes = f'{model_id}-ota'.encode('ascii')
            model_manifest = {
                'name': f'mmwave.{model_id}',
                'version': self.version,
                'builds': [{
                    'chipFamily': 'ESP32-C3',
                    'parts': [{'path': 'factory.bin', 'offset': 0}],
                    'ota': {'path': 'ota.bin', 'md5': r.hashlib.md5(ota_bytes).hexdigest()},
                }],
            }
            r.write(build_dir / 'manifest.json', model_manifest)
            (build_dir / 'factory.bin').write_bytes(f'{model_id}-factory'.encode('ascii'))
            (build_dir / 'ota.bin').write_bytes(ota_bytes)

    def package(self):
        dest = self.root / 'alpha'
        r.package(self.root / 'build', dest, self.version, 'a' * 40, '2026.9.0')
        return dest

    def test_catalog_agrees_with_readme_and_uart(self):
        models, boards = r.catalog()
        self.assertEqual([m['id'] for m in models], ['r60abd1', 'ld2450', 'ld2410c', 'ld2410b', 'ld2420', 'ld2452', 'ld2453', 'ld2454', 'ld2411s', 'rd03e', 'ld2412'])
        self.assertTrue(all(b['uart'] == {'tx': 21, 'rx': 20} for b in boards))

    def test_version_validation(self):
        for value in ('dev', 'latest', 'v1.0.0', 'v1.0.0-nightly.1', '../alpha', 'v1.0.0-alpha.1;echo hi'):
            with self.subTest(value=value), self.assertRaises(ValueError): r.channel(value)

    def test_all_shared_radar_configs_use_the_same_c3_uart(self):
        for core in (ROOT / 'tests/common').glob('*.yaml'):
            if core.name.startswith('_'):
                continue  # Reusable helpers are not radar UART configurations.
            content = core.read_text(encoding='utf-8')
            with self.subTest(model=core.stem):
                self.assertRegex(content, r'(?m)^\s+tx_pin:\s+GPIO21\b')
                self.assertRegex(content, r'(?m)^\s+rx_pin:\s+GPIO20\b')

    def test_package_checks_factory_and_ota(self):
        dest = self.package()
        meta = r.read(dest / 'release.json')
        self.assertEqual(meta['channel'], 'alpha')
        # Eleven models after the LD2412 catalog entry: three files each.
        self.assertEqual([item['radarId'] for item in meta['firmware']], ['r60abd1', 'ld2450', 'ld2410c', 'ld2410b', 'ld2420', 'ld2452', 'ld2453', 'ld2454', 'ld2411s', 'rd03e', 'ld2412'])
        self.assertEqual(len(meta['files']), 33)
        r.validate_bundle(meta, dest / 'firmware-bundle.zip')
        with zipfile.ZipFile(dest / 'firmware-bundle.zip') as bundle:
            self.assertEqual(bundle.read('ld2410b-ESP32-C3/factory.bin'), b'ld2410b-factory')
            self.assertEqual(bundle.read('ld2410b-ESP32-C3/ota.bin'), b'ld2410b-ota')
            self.assertEqual(r.json.loads(bundle.read('ld2410b-ESP32-C3/manifest.json'))['name'], 'mmwave.ld2410b')
            self.assertEqual(bundle.read('ld2420-ESP32-C3/factory.bin'), b'ld2420-factory')
            self.assertEqual(bundle.read('ld2420-ESP32-C3/ota.bin'), b'ld2420-ota')
            self.assertEqual(r.json.loads(bundle.read('ld2420-ESP32-C3/manifest.json'))['name'], 'mmwave.ld2420')
            self.assertEqual(bundle.read('ld2452-ESP32-C3/factory.bin'), b'ld2452-factory')
            self.assertEqual(bundle.read('ld2452-ESP32-C3/ota.bin'), b'ld2452-ota')
            self.assertEqual(r.json.loads(bundle.read('ld2452-ESP32-C3/manifest.json'))['name'], 'mmwave.ld2452')
            self.assertEqual(bundle.read('ld2454-ESP32-C3/factory.bin'), b'ld2454-factory')
            self.assertEqual(bundle.read('ld2454-ESP32-C3/ota.bin'), b'ld2454-ota')
            self.assertEqual(r.json.loads(bundle.read('ld2454-ESP32-C3/manifest.json'))['name'], 'mmwave.ld2454')

    def test_missing_or_corrupt_ld2410b_artifact_is_rejected(self):
        missing = self.root / 'missing-ld2410b'
        r.shutil.copytree(self.build, missing / 'r60abd1-ESP32-C3')
        r.shutil.copytree(self.ld2450_build, missing / 'ld2450-ESP32-C3')
        r.shutil.copytree(self.ld2410c_build, missing / 'ld2410c-ESP32-C3')
        r.shutil.copytree(self.ld2420_build, missing / 'ld2420-ESP32-C3')
        r.shutil.copytree(self.ld2452_build, missing / 'ld2452-ESP32-C3')
        r.shutil.copytree(self.ld2453_build, missing / 'ld2453-ESP32-C3')
        r.shutil.copytree(self.ld2454_build, missing / 'ld2454-ESP32-C3')
        with self.assertRaisesRegex(ValueError, 'Expected one manifest'):
            r.package(missing, self.root / 'missing-out', self.version, 'a' * 40, '2026.9.0')

        (self.ld2410b_build / 'ota.bin').write_bytes(b'corrupt-ld2410b-ota')
        with self.assertRaisesRegex(ValueError, 'checksum'):
            self.package()

        (self.ld2410b_build / 'ota.bin').write_bytes(b'ld2410b-ota')
        b_manifest = r.read(self.ld2410b_build / 'manifest.json')
        b_manifest['builds'][0]['parts'][0]['sha256'] = '0' * 64
        r.write(self.ld2410b_build / 'manifest.json', b_manifest)
        with self.assertRaisesRegex(ValueError, 'checksum'):
            self.package()

    def test_missing_or_corrupt_ld2420_artifact_is_rejected(self):
        missing = self.root / 'missing-ld2420'
        r.shutil.copytree(self.build, missing / 'r60abd1-ESP32-C3')
        r.shutil.copytree(self.ld2450_build, missing / 'ld2450-ESP32-C3')
        r.shutil.copytree(self.ld2410c_build, missing / 'ld2410c-ESP32-C3')
        r.shutil.copytree(self.ld2410b_build, missing / 'ld2410b-ESP32-C3')
        r.shutil.copytree(self.ld2452_build, missing / 'ld2452-ESP32-C3')
        r.shutil.copytree(self.ld2453_build, missing / 'ld2453-ESP32-C3')
        r.shutil.copytree(self.ld2454_build, missing / 'ld2454-ESP32-C3')
        with self.assertRaisesRegex(ValueError, 'Expected one manifest'):
            r.package(missing, self.root / 'missing-ld2420-out', self.version, 'a' * 40, '2026.9.0')

        (self.ld2420_build / 'ota.bin').write_bytes(b'corrupt-ld2420-ota')
        with self.assertRaisesRegex(ValueError, 'checksum'):
            self.package()

        (self.ld2420_build / 'ota.bin').write_bytes(b'ld2420-ota')
        d_manifest = r.read(self.ld2420_build / 'manifest.json')
        d_manifest['builds'][0]['parts'][0]['sha256'] = '0' * 64
        r.write(self.ld2420_build / 'manifest.json', d_manifest)
        with self.assertRaisesRegex(ValueError, 'checksum'):
            self.package()

    def test_missing_or_corrupt_ld2452_artifact_is_rejected(self):
        missing = self.root / 'missing-ld2452'
        r.shutil.copytree(self.build, missing / 'r60abd1-ESP32-C3')
        r.shutil.copytree(self.ld2450_build, missing / 'ld2450-ESP32-C3')
        r.shutil.copytree(self.ld2410c_build, missing / 'ld2410c-ESP32-C3')
        r.shutil.copytree(self.ld2410b_build, missing / 'ld2410b-ESP32-C3')
        r.shutil.copytree(self.ld2420_build, missing / 'ld2420-ESP32-C3')
        r.shutil.copytree(self.ld2453_build, missing / 'ld2453-ESP32-C3')
        r.shutil.copytree(self.ld2454_build, missing / 'ld2454-ESP32-C3')
        with self.assertRaisesRegex(ValueError, 'Expected one manifest'):
            r.package(missing, self.root / 'missing-ld2452-out', self.version, 'a' * 40, '2026.9.0')

        (self.ld2452_build / 'ota.bin').write_bytes(b'corrupt-ld2452-ota')
        with self.assertRaisesRegex(ValueError, 'checksum'):
            self.package()

        (self.ld2452_build / 'ota.bin').write_bytes(b'ld2452-ota')
        f_manifest = r.read(self.ld2452_build / 'manifest.json')
        f_manifest['builds'][0]['parts'][0]['sha256'] = '0' * 64
        r.write(self.ld2452_build / 'manifest.json', f_manifest)
        with self.assertRaisesRegex(ValueError, 'checksum'):
            self.package()

    def test_missing_or_corrupt_ld2454_artifact_is_rejected(self):
        missing = self.root / 'missing-ld2454'
        r.shutil.copytree(self.build, missing / 'r60abd1-ESP32-C3')
        r.shutil.copytree(self.ld2450_build, missing / 'ld2450-ESP32-C3')
        r.shutil.copytree(self.ld2410c_build, missing / 'ld2410c-ESP32-C3')
        r.shutil.copytree(self.ld2410b_build, missing / 'ld2410b-ESP32-C3')
        r.shutil.copytree(self.ld2420_build, missing / 'ld2420-ESP32-C3')
        r.shutil.copytree(self.ld2452_build, missing / 'ld2452-ESP32-C3')
        r.shutil.copytree(self.ld2453_build, missing / 'ld2453-ESP32-C3')
        with self.assertRaisesRegex(ValueError, 'Expected one manifest'):
            r.package(missing, self.root / 'missing-ld2454-out', self.version, 'a' * 40, '2026.9.0')

        (self.ld2454_build / 'ota.bin').write_bytes(b'corrupt-ld2454-ota')
        with self.assertRaisesRegex(ValueError, 'checksum'):
            self.package()

        (self.ld2454_build / 'ota.bin').write_bytes(b'ld2454-ota')
        g_manifest = r.read(self.ld2454_build / 'manifest.json')
        g_manifest['builds'][0]['parts'][0]['sha256'] = '0' * 64
        r.write(self.ld2454_build / 'manifest.json', g_manifest)
        with self.assertRaisesRegex(ValueError, 'checksum'):
            self.package()

    def test_missing_or_corrupt_ld2453_artifact_is_rejected(self):
        missing = self.root / 'missing-ld2453'
        r.shutil.copytree(self.build, missing / 'r60abd1-ESP32-C3')
        r.shutil.copytree(self.ld2450_build, missing / 'ld2450-ESP32-C3')
        r.shutil.copytree(self.ld2410c_build, missing / 'ld2410c-ESP32-C3')
        r.shutil.copytree(self.ld2410b_build, missing / 'ld2410b-ESP32-C3')
        r.shutil.copytree(self.ld2420_build, missing / 'ld2420-ESP32-C3')
        r.shutil.copytree(self.ld2452_build, missing / 'ld2452-ESP32-C3')
        r.shutil.copytree(self.ld2454_build, missing / 'ld2454-ESP32-C3')
        with self.assertRaisesRegex(ValueError, 'Expected one manifest'):
            r.package(missing, self.root / 'missing-ld2453-out', self.version, 'a' * 40, '2026.9.0')

        (self.ld2453_build / 'ota.bin').write_bytes(b'corrupt-ld2453-ota')
        with self.assertRaisesRegex(ValueError, 'checksum'):
            self.package()

        (self.ld2453_build / 'ota.bin').write_bytes(b'ld2453-ota')
        h_manifest = r.read(self.ld2453_build / 'manifest.json')
        h_manifest['builds'][0]['parts'][0]['sha256'] = '0' * 64
        r.write(self.ld2453_build / 'manifest.json', h_manifest)
        with self.assertRaisesRegex(ValueError, 'checksum'):
            self.package()

    def test_build_action_v7_lowercase_download_layouts(self):
        for folder in ('r60abd1-esp32c3', 'firmware-r60abd1-esp32c3',
                       'firmware-r60abd1-esp32c3/r60abd1-esp32c3'):
            with self.subTest(folder=folder), tempfile.TemporaryDirectory() as temp:
                build = Path(temp) / 'build'
                r.shutil.copytree(self.build, build / folder)
                r.shutil.copytree(self.ld2450_build, build / 'ld2450-ESP32-C3')
                r.shutil.copytree(self.ld2410c_build, build / 'ld2410c-ESP32-C3')
                r.shutil.copytree(self.ld2410b_build, build / 'ld2410b-ESP32-C3')
                r.shutil.copytree(self.ld2420_build, build / 'ld2420-ESP32-C3')
                r.shutil.copytree(self.ld2452_build, build / 'ld2452-ESP32-C3')
                r.shutil.copytree(self.ld2453_build, build / 'ld2453-ESP32-C3')
                r.shutil.copytree(self.ld2454_build, build / 'ld2454-ESP32-C3')
                r.shutil.copytree(self.ld2411s_build, build / 'ld2411s-ESP32-C3')
                r.shutil.copytree(self.rd03e_build, build / 'rd03e-ESP32-C3')
                r.shutil.copytree(self.ld2412_build, build / 'ld2412-ESP32-C3')
                manifest = r.read(build / folder / 'manifest.json')
                for entry, old in ((manifest['builds'][0]['parts'][0], 'factory.bin'),
                                   (manifest['builds'][0]['ota'], 'ota.bin')):
                    entry['path'] = f'r60abd1-esp32c3.{old}'
                    (build / folder / old).rename(build / folder / entry['path'])
                r.write(build / folder / 'manifest.json', manifest)
                dest = Path(temp) / 'release'
                r.package(build, dest, self.version, 'a' * 40, '2026.9.0')
                meta = r.read(dest / 'release.json')
                self.assertIn('/r60abd1-ESP32-C3/manifest.json', meta['firmware'][0]['manifest'])
                self.assertIn('r60abd1-ESP32-C3/r60abd1-esp32c3.factory.bin', meta['files'])

    def test_manifest_factory_checksum_must_match_packaged_bytes(self):
        self.manifest['builds'][0]['parts'][0]['sha256'] = '0' * 64
        r.write(self.build / 'manifest.json', self.manifest)
        with self.assertRaisesRegex(ValueError, 'checksum'): self.package()

    def test_single_download_artifact_at_root_uses_project_identity(self):
        flat = self.root / 'flat'
        r.shutil.copytree(self.build, flat)
        r.shutil.copytree(self.ld2450_build, flat / 'ld2450-ESP32-C3')
        r.shutil.copytree(self.ld2410c_build, flat / 'ld2410c-ESP32-C3')
        r.shutil.copytree(self.ld2410b_build, flat / 'ld2410b-ESP32-C3')
        r.shutil.copytree(self.ld2420_build, flat / 'ld2420-ESP32-C3')
        r.shutil.copytree(self.ld2452_build, flat / 'ld2452-ESP32-C3')
        r.shutil.copytree(self.ld2453_build, flat / 'ld2453-ESP32-C3')
        r.shutil.copytree(self.ld2454_build, flat / 'ld2454-ESP32-C3')
        r.shutil.copytree(self.ld2411s_build, flat / 'ld2411s-ESP32-C3')
        r.shutil.copytree(self.rd03e_build, flat / 'rd03e-ESP32-C3')
        r.shutil.copytree(self.ld2412_build, flat / 'ld2412-ESP32-C3')
        manifest = {**self.manifest, 'name': 'mmwave.r60abd1'}
        r.write(flat / 'manifest.json', manifest)
        dest = self.root / 'flat-release'
        r.package(flat, dest, self.version, 'a' * 40, '2026.9.1')
        r.validate_bundle(r.read(dest / 'release.json'), dest / 'firmware-bundle.zip')
        with zipfile.ZipFile(dest / 'firmware-bundle.zip') as bundle:
            self.assertEqual(bundle.read('r60abd1-ESP32-C3/factory.bin'), b'factory')
        # A root manifest must never satisfy a different model's lookup: with
        # only the r60 root manifest present, the ld2450 lookup fails.
        flat_ld2450_only = self.root / 'flat-ld2450'
        r.shutil.copytree(self.ld2450_build, flat_ld2450_only)
        r.write(flat_ld2450_only / 'manifest.json', {**self.manifest, 'name': 'mmwave.r60abd1'})
        with self.assertRaisesRegex(ValueError, 'Expected one manifest'):
            r.find_build_manifest(flat_ld2450_only, 'ld2450')
        for name in ('mmwave.ld2450', 'R60ABD1', ''):
            r.write(flat / 'manifest.json', {**manifest, 'name': name})
            with self.subTest(name=name), self.assertRaisesRegex(ValueError, 'Expected one manifest'):
                r.package(flat, self.root / 'bad-flat', self.version, 'a' * 40, '2026.9.1')

    def test_flat_and_nested_duplicate_is_ambiguous(self):
        r.write(self.root / 'build/manifest.json', {**self.manifest, 'name': 'mmwave.r60abd1'})
        with self.assertRaisesRegex(ValueError, 'Expected one manifest'):
            self.package()

    def test_flat_artifact_still_checks_ota_bytes(self):
        flat = self.root / 'flat'
        r.shutil.copytree(self.build, flat)
        r.write(flat / 'manifest.json', {**self.manifest, 'name': 'mmwave.r60abd1'})
        (flat / 'ota.bin').write_bytes(b'corrupt')
        with self.assertRaisesRegex(ValueError, 'checksum'):
            r.package(flat, self.root / 'bad-flat', self.version, 'a' * 40, '2026.9.1')

    def test_duplicate_build_manifests_are_rejected(self):
        r.shutil.copytree(self.build, self.root / 'build/firmware-r60abd1-esp32c3')
        with self.assertRaisesRegex(ValueError, 'Expected one manifest'): self.package()

    def test_build_action_hashes_validate_both_binary_kinds(self):
        build = self.manifest['builds'][0]
        build['parts'][0].update(md5=r.hashlib.md5(b'factory').hexdigest(), sha256=r.sha(b'factory'))
        build['ota']['sha256'] = r.sha(b'ota')
        r.write(self.build / 'manifest.json', self.manifest)
        self.package()
        build['ota']['sha256'] = '0' * 64
        r.write(self.build / 'manifest.json', self.manifest)
        with self.assertRaisesRegex(ValueError, 'checksum'): self.package()

    def test_beta_preserves_every_tested_byte_and_source(self):
        alpha = self.package()
        beta = self.root / 'beta'
        r.promote(alpha, beta, 'v1.0.0-beta.1', 'R60ABD1 + C3: USB, HA, card walk test passed')
        self.assertEqual((alpha / 'firmware-bundle.zip').read_bytes(), (beta / 'firmware-bundle.zip').read_bytes())
        a, b = r.read(alpha / 'release.json'), r.read(beta / 'release.json')
        self.assertEqual(b['binaryVersion'], self.version)
        self.assertEqual(b['files'], a['files'])
        self.assertEqual(b['sourceCommit'], a['sourceCommit'])
        self.assertIn('/v1.0.0-beta.1/', b['firmware'][0]['manifest'])

    def test_promotion_rejects_missing_evidence_or_wrong_version(self):
        alpha = self.package()
        for version, evidence in [('v1.0.0-beta.1', ''), ('v2.0.0-beta.1', 'passed'), ('v1.0.0-alpha.2', 'passed')]:
            with self.subTest(version=version), self.assertRaises(ValueError): r.promote(alpha, self.root / 'bad', version, evidence)

    def test_corrupt_bundle_rejected(self):
        alpha = self.package()
        meta = r.read(alpha / 'release.json')
        with (alpha / 'firmware-bundle.zip').open('ab') as f: f.write(b'corrupt')
        with self.assertRaisesRegex(ValueError, 'checksum'): r.validate_bundle(meta, alpha / 'firmware-bundle.zip')

    def test_path_traversal_rejected(self):
        for path in ('../a.bin', '/a.bin', 'https://x/a', 'a/./b', 'a//b', 'a\\b'):
            with self.subTest(path=path), self.assertRaises(ValueError): r.safe_path(path)

    def test_missing_ota_rejected(self):
        del self.manifest['builds'][0]['ota']
        r.write(self.build / 'manifest.json', self.manifest)
        with self.assertRaises(ValueError): self.package()

    def test_wrong_build_version_rejected(self):
        self.manifest['version'] = 'dev'
        r.write(self.build / 'manifest.json', self.manifest)
        with self.assertRaises(ValueError): self.package()




    def test_stamp_updates_project_version_and_release_channel(self):
        config = self.root / 'factory.yaml'
        config.write_text('esphome:\n  project:\n    version: dev # release\n\nmmwave_host:\n  release_channel: dev\n', encoding='utf-8')
        with patch.object(r, 'ROOT', self.root):
            r.stamp('factory.yaml', self.version)
            content = config.read_text()
            self.assertIn(f'version: "{self.version}" # release', content)
            self.assertIn('release_channel: alpha', content)
            self.assertNotIn('release_channel: dev', content)
            # Re-stamping already stamped config must fail
            with self.assertRaises(ValueError): r.stamp('factory.yaml', self.version)
            # Stamping with beta tag must fail
            with self.assertRaises(ValueError): r.stamp('factory.yaml', 'v1.0.0-beta.1')
            # Stamping with nightly or invalid tag must fail
            with self.assertRaises(ValueError): r.stamp('factory.yaml', 'v1.0.0-nightly.1')


    def test_stamp_rejects_host_without_a_dev_channel_placeholder(self):
        # A factory without mmwave_host is covered by the version-only test;
        # both host variants here must be refused instead of guessing.
        for suffix in ('mmwave_host:\n  id: host_link\n', 'mmwave_host:\n  release_channel: beta\n'):
            config = self.root / 'host.yaml'
            original = 'esphome:\n  project:\n    version: dev\n' + suffix
            config.write_text(original, encoding='utf-8')
            with self.subTest(suffix=suffix.splitlines()[-1:]):
                with patch.object(r, 'ROOT', self.root), self.assertRaises(ValueError):
                    r.stamp('host.yaml', self.version)
                self.assertEqual(config.read_text(encoding='utf-8'), original,
                                 'a refused stamp must keep the file byte-identical')

    def test_stamp_leaves_factories_without_mmwave_host_alone(self):
        config = self.root / 'plain.yaml'
        config.write_text('esphome:\n  project:\n    version: dev\n', encoding='utf-8')
        with patch.object(r, 'ROOT', self.root):
            r.stamp('plain.yaml', self.version)
        self.assertEqual(
            config.read_text(encoding='utf-8'),
            'esphome:\n  project:\n    version: "v1.0.0-alpha.1"\n',
            'a non-MWCP factory only takes the project version, no host block',
        )

    def test_beta_requires_acceptance_and_alpha_provenance(self):
        alpha = self.package()
        beta = self.root / 'beta'
        r.promote(alpha, beta, 'v1.0.0-beta.1', 'hardware passed')
        meta = r.read(beta / 'release.json')
        for field in ('promotedFrom', 'hardwareTestEvidence'):
            invalid = {**meta, field: ''}
            with self.subTest(field=field), self.assertRaises(ValueError):
                r.validate_bundle(invalid, beta / 'firmware-bundle.zip')




class Ld2420OtaUrlTest(unittest.TestCase):
    """LD2420 factory points to migrated mmwave-flasher Pages as part of the five Completed targets."""

    def test_ld2420_factory_uses_migrated_flasher_ota_url(self):
        text = (ROOT / 'tests/ld2420-esp32c3.factory.yaml').read_text(encoding='utf-8')
        expected = 'https://zomco.github.io/mmwave-flasher/ld2420-ESP32-C3/manifest.json'
        self.assertIn(expected, text)
        self.assertNotIn('https://zomco.github.io/mmwave-component/', text)
        models, _boards = r.catalog()
        self.assertEqual([m['id'] for m in models], ['r60abd1', 'ld2450', 'ld2410c', 'ld2410b', 'ld2420', 'ld2452', 'ld2453', 'ld2454', 'ld2411s', 'rd03e', 'ld2412'])
        try:
            from esphome import config as esphome_config
            from esphome.core import CORE
        except ModuleNotFoundError:
            return
        CORE.reset()
        CORE.config_path = ROOT / 'tests/ld2420-esp32c3.factory.yaml'
        CORE.dashboard = None
        raw = esphome_config.load_config(command_line_substitutions={})
        self.assertEqual(raw['update'][0]['source'], expected)
        self.assertEqual(raw['mmwave_host']['release_channel'], 'development')


class Ld2452FactoryStampTest(unittest.TestCase):
    """LD2452 factory points to mmwave-flasher Pages and stamps mmwave_host.release_channel."""

    def _copy_ld2452_tree(self, root: Path) -> None:
        import shutil

        (root / 'tests/common').mkdir(parents=True, exist_ok=True)
        for rel in (
            'tests/ld2452-esp32c3.yaml',
            'tests/ld2452-esp32c3.factory.yaml',
            'tests/common/ld2452.yaml',
            'tests/common/_device.yaml',
            'tests/common/_areas_host.yaml',
        ):
            dst = root / rel
            dst.write_text((ROOT / rel).read_text(encoding='utf-8'), encoding='utf-8')
        shutil.copytree(ROOT / 'components', root / 'components')

    def test_ld2452_factory_uses_migrated_flasher_ota_url_and_channel_placeholder(self):
        text = (ROOT / 'tests/ld2452-esp32c3.factory.yaml').read_text(encoding='utf-8')
        expected = 'https://zomco.github.io/mmwave-flasher/ld2452-ESP32-C3/manifest.json'
        self.assertIn(f'source: {expected}', text)
        self.assertNotIn('mmwave-component/ld2452', text)
        self.assertRegex(text, r'(?m)^mmwave_host:\s*\n\s+release_channel:\s*development\s*$')
        models, _boards = r.catalog()
        self.assertEqual([m['id'] for m in models], ['r60abd1', 'ld2450', 'ld2410c', 'ld2410b', 'ld2420', 'ld2452', 'ld2453', 'ld2454', 'ld2411s', 'rd03e', 'ld2412'])
        try:
            from esphome import config as esphome_config
            from esphome.core import CORE
        except ModuleNotFoundError:
            return
        CORE.reset()
        CORE.config_path = ROOT / 'tests/ld2452-esp32c3.factory.yaml'
        CORE.dashboard = None
        raw = esphome_config.load_config(command_line_substitutions={})
        self.assertEqual(raw['update'][0]['source'], expected)
        self.assertEqual(raw['mmwave_host']['release_channel'], 'development')

    def test_ld2452_factory_stamp_sets_alpha_version_and_channel(self):
        import tempfile

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self._copy_ld2452_tree(root)
            factory_rel = 'tests/ld2452-esp32c3.factory.yaml'
            orig_root = r.ROOT
            r.ROOT = root
            try:
                r.stamp(factory_rel, 'v0.1.0-alpha.8')
            finally:
                r.ROOT = orig_root

            stamped = (root / factory_rel).read_text(encoding='utf-8')
            self.assertIn('version: "v0.1.0-alpha.8"', stamped)
            self.assertIn('release_channel: alpha', stamped)
            self.assertNotIn('release_channel: development', stamped)

    def test_ld2452_stamp_refuses_mmwave_host_without_placeholder(self):
        import re
        import tempfile

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self._copy_ld2452_tree(root)
            factory = root / 'tests/ld2452-esp32c3.factory.yaml'
            broken = re.sub(
                r'(?m)^\s*release_channel:\s*development\s*\n?',
                '  port_count: 1\n',
                factory.read_text(encoding='utf-8'),
            )
            factory.write_text(broken, encoding='utf-8')
            orig_root = r.ROOT
            r.ROOT = root
            try:
                with self.assertRaisesRegex(ValueError, 'release_channel'):
                    r.stamp('tests/ld2452-esp32c3.factory.yaml', 'v0.1.0-alpha.8')
            finally:
                r.ROOT = orig_root


class Ld2454FactoryStampTest(unittest.TestCase):
    """LD2454 factory points to mmwave-flasher Pages and stamps mmwave_host.release_channel as the seventh Completed target."""

    def _copy_ld2454_tree(self, root: Path) -> None:
        import shutil

        (root / 'tests/common').mkdir(parents=True, exist_ok=True)
        for rel in (
            'tests/ld2454-esp32c3.yaml',
            'tests/ld2454-esp32c3.factory.yaml',
            'tests/common/ld2454.yaml',
            'tests/common/_device.yaml',
            'tests/common/_areas_host.yaml',
        ):
            dst = root / rel
            dst.write_text((ROOT / rel).read_text(encoding='utf-8'), encoding='utf-8')
        shutil.copytree(ROOT / 'components', root / 'components')

    def test_ld2411s_factory_uses_migrated_flasher_ota_url_and_channel_placeholder(self):
        text = (ROOT / 'tests/ld2411s-esp32c3.factory.yaml').read_text(encoding='utf-8')
        expected = 'https://zomco.github.io/mmwave-flasher/ld2411s-ESP32-C3/manifest.json'
        self.assertIn(f'source: {expected}', text)
        self.assertNotIn('mmwave-component/ld2411s', text)
        core = (ROOT / 'tests/ld2411s-esp32c3.yaml').read_text(encoding='utf-8')
        # The stamp replaces release_channel on publish, so it must stay a placeholder.
        self.assertRegex(core, r'(?m)^mmwave_host:\n\s+id: host_link\n\s+radar_id: radar\n\s+release_channel: development\n')

    def test_ld2411s_factory_has_no_ble_improv_provisioning(self):
        """BLE Improv is absent on this model (MM-C59-R2); the README says so too."""
        factory = (ROOT / 'tests/ld2411s-esp32c3.factory.yaml').read_text(encoding='utf-8')
        # Only comments may mention it; no active key may enable it.
        active = [line for line in factory.splitlines() if not line.lstrip().startswith('#')]
        self.assertNotIn('esp32_improv', '\n'.join(active))
        readme = (ROOT / 'README.md').read_text(encoding='utf-8')
        self.assertIn('BLE Improv provisioning is not available', readme)

    def test_ld2411s_core_keeps_radar_uart_pins_free_of_the_console_driver(self):
        """UART0 shares GPIO21/GPIO20 with the radar; the logger must not drive it."""
        core = (ROOT / 'tests/ld2411s-esp32c3.yaml').read_text(encoding='utf-8')
        self.assertRegex(core, r'(?m)^\s+baud_rate:\s*0\s*$')
        self.assertIn('CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG: n', core)
        radar = (ROOT / 'tests/common/ld2411s.yaml').read_text(encoding='utf-8')
        self.assertRegex(radar, r'(?m)^\s+tx_pin:\s+GPIO21\b')
        self.assertRegex(radar, r'(?m)^\s+rx_pin:\s+GPIO20\b')

    def test_ld2454_factory_uses_migrated_flasher_ota_url_and_channel_placeholder(self):
        text = (ROOT / 'tests/ld2454-esp32c3.factory.yaml').read_text(encoding='utf-8')
        expected = 'https://zomco.github.io/mmwave-flasher/ld2454-ESP32-C3/manifest.json'
        self.assertIn(f'source: {expected}', text)
        self.assertNotIn('mmwave-component/ld2454', text)
        self.assertRegex(text, r'(?m)^mmwave_host:\s*\n\s+release_channel:\s*development\s*$')
        models, _boards = r.catalog()
        self.assertEqual([m['id'] for m in models], ['r60abd1', 'ld2450', 'ld2410c', 'ld2410b', 'ld2420', 'ld2452', 'ld2453', 'ld2454', 'ld2411s', 'rd03e', 'ld2412'])
        try:
            from esphome import config as esphome_config
            from esphome.core import CORE
        except ModuleNotFoundError:
            return
        CORE.reset()
        CORE.config_path = ROOT / 'tests/ld2454-esp32c3.factory.yaml'
        CORE.dashboard = None
        raw = esphome_config.load_config(command_line_substitutions={})
        self.assertEqual(raw['update'][0]['source'], expected)
        self.assertEqual(raw['mmwave_host']['release_channel'], 'development')

    def test_ld2454_factory_stamp_sets_alpha_version_and_channel(self):
        import tempfile

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self._copy_ld2454_tree(root)
            factory_rel = 'tests/ld2454-esp32c3.factory.yaml'
            orig_root = r.ROOT
            r.ROOT = root
            try:
                r.stamp(factory_rel, 'v0.1.0-alpha.9')
            finally:
                r.ROOT = orig_root

            stamped = (root / factory_rel).read_text(encoding='utf-8')
            self.assertIn('version: "v0.1.0-alpha.9"', stamped)
            self.assertIn('release_channel: alpha', stamped)
            self.assertNotIn('release_channel: development', stamped)

    def test_ld2454_stamp_refuses_mmwave_host_without_placeholder(self):
        import re
        import tempfile

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self._copy_ld2454_tree(root)
            factory = root / 'tests/ld2454-esp32c3.factory.yaml'
            broken = re.sub(
                r'(?m)^\s*release_channel:\s*development\s*\n?',
                '  port_count: 1\n',
                factory.read_text(encoding='utf-8'),
            )
            factory.write_text(broken, encoding='utf-8')
            orig_root = r.ROOT
            r.ROOT = root
            try:
                with self.assertRaisesRegex(ValueError, 'release_channel'):
                    r.stamp('tests/ld2454-esp32c3.factory.yaml', 'v0.1.0-alpha.9')
            finally:
                r.ROOT = orig_root


class Ld2411sFactoryStampTest(unittest.TestCase):
    """The LD2411S factory must stamp a channel that matches its stamped version.

    The factory includes the core config, which holds release_channel: development.
    Without an override in the factory itself, scripts/releases.py stamp() only
    rewrites esphome.project.version and the merged config keeps development,
    which components/mmwave_host/__init__.py to_code rejects against an Alpha
    version. These tests call the real stamp and read the real merged result.
    """

    FACTORY_REL = 'tests/ld2411s-esp32c3.factory.yaml'
    VERSION = 'v0.1.0-alpha.11'

    def _copy_tree(self, root: Path) -> None:
        for rel in (
            'tests/ld2411s-esp32c3.factory.yaml',
            'tests/ld2411s-esp32c3.yaml',
            'tests/common/ld2411s.yaml',
            'tests/common/_device.yaml',
            'tests/common/_areas_1d.yaml',
        ):
            src = ROOT / rel
            if src.exists():
                dst = root / rel
                dst.parent.mkdir(parents=True, exist_ok=True)
                dst.write_text(src.read_text(encoding='utf-8'), encoding='utf-8')
        if (ROOT / 'components').is_dir():
            shutil.copytree(ROOT / 'components', root / 'components')

    def test_factory_declares_a_stampable_channel_placeholder(self):
        text = (ROOT / self.FACTORY_REL).read_text(encoding='utf-8')
        self.assertRegex(text, r'(?m)^mmwave_host:\s*\n(?:.*\n)*?\s+release_channel:\s*development\s*$')

    def test_stamp_sets_alpha_version_and_channel_together(self):
        import tempfile

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self._copy_tree(root)
            orig_root = r.ROOT
            r.ROOT = root
            try:
                r.stamp(self.FACTORY_REL, self.VERSION)
            finally:
                r.ROOT = orig_root

            stamped = (root / self.FACTORY_REL).read_text(encoding='utf-8')
            self.assertIn(f'version: "{self.VERSION}"', stamped)
            # Assert the active key, not the word: comments may still mention development.
            self.assertRegex(stamped, r'(?m)^\s+release_channel:\s*alpha\s*$')
            self.assertNotRegex(stamped, r'(?m)^\s+release_channel:\s*development\s*$')

    def test_stamped_factory_merges_to_matching_version_and_channel(self):
        """The merged include/package result must agree, not just the factory text."""
        import tempfile

        try:
            from esphome import config as esphome_config
            from esphome.core import CORE
        except ModuleNotFoundError:
            self.skipTest('esphome is not importable in this environment')

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self._copy_tree(root)
            orig_root = r.ROOT
            r.ROOT = root
            try:
                r.stamp(self.FACTORY_REL, self.VERSION)
            finally:
                r.ROOT = orig_root

            CORE.reset()
            CORE.config_path = root / self.FACTORY_REL
            CORE.dashboard = None
            merged = esphome_config.load_config(command_line_substitutions={})

            self.assertEqual(merged['esphome']['project']['version'], self.VERSION)
            self.assertEqual(merged['mmwave_host']['release_channel'], 'alpha')

    def test_stamp_refuses_mmwave_host_without_placeholder(self):
        import re
        import tempfile

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self._copy_tree(root)
            factory = root / self.FACTORY_REL
            broken = re.sub(
                r'(?m)^\s*release_channel:\s*development\s*\n?',
                '  port_count: 1\n',
                factory.read_text(encoding='utf-8'),
            )
            factory.write_text(broken, encoding='utf-8')
            orig_root = r.ROOT
            r.ROOT = root
            try:
                with self.assertRaisesRegex(ValueError, 'release_channel'):
                    r.stamp(self.FACTORY_REL, self.VERSION)
            finally:
                r.ROOT = orig_root



class Rd03eFactoryStampTest(unittest.TestCase):
    """The RD03E factory must stamp a channel that matches its stamped version.

    scripts/releases.py stamp() rewrites only the factory file. The included
    core keeps release_channel: development, so the factory itself must carry
    the placeholder. These tests call the real stamp and the real ESPHome
    merge, then generate code from a temporary copy.
    """

    FACTORY_REL = 'tests/rd03e-esp32c3.factory.yaml'
    VERSION = 'v0.1.0-alpha.999'
    OTA = 'https://zomco.github.io/mmwave-flasher/rd03e-ESP32-C3/manifest.json'

    def _copy_tree(self, root: Path) -> None:
        for rel in (
            self.FACTORY_REL,
            'tests/rd03e-esp32c3.yaml',
            'tests/common/rd03e.yaml',
            'tests/common/_device.yaml',
            'tests/common/_areas_1d.yaml',
        ):
            src = ROOT / rel
            dst = root / rel
            dst.parent.mkdir(parents=True, exist_ok=True)
            dst.write_text(src.read_text(encoding='utf-8'), encoding='utf-8')
        shutil.copytree(ROOT / 'components', root / 'components')

    def test_factory_declares_channel_placeholder_and_flasher_ota_url(self):
        text = (ROOT / self.FACTORY_REL).read_text(encoding='utf-8')
        self.assertRegex(text, r'(?m)^mmwave_host:\s*\n(?:.*\n)*?\s+release_channel:\s*development\s*$')
        self.assertIn(self.OTA, text)
        self.assertNotIn('mmwave-component/rd03e', text)
        self.assertNotIn('esp32_improv:', text)

    def test_unstamped_factory_merges_to_development(self):
        try:
            from esphome import config as esphome_config
            from esphome.core import CORE
        except ModuleNotFoundError:
            self.skipTest('esphome is not importable in this environment')
        CORE.reset()
        CORE.config_path = ROOT / self.FACTORY_REL
        CORE.dashboard = None
        merged = esphome_config.load_config(command_line_substitutions={})
        self.assertEqual(merged['esphome']['project']['version'], 'dev')
        self.assertEqual(merged['esphome']['project']['name'], 'mmwave-radar.rd03e')
        self.assertEqual(merged['mmwave_host']['release_channel'], 'development')
        self.assertEqual(merged['update'][0]['source'], self.OTA)

    def test_stamp_sets_alpha_version_and_channel_together(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self._copy_tree(root)
            orig_root = r.ROOT
            r.ROOT = root
            try:
                r.stamp(self.FACTORY_REL, self.VERSION)
            finally:
                r.ROOT = orig_root
            stamped = (root / self.FACTORY_REL).read_text(encoding='utf-8')
            self.assertIn(f'version: "{self.VERSION}"', stamped)
            self.assertRegex(stamped, r'(?m)^\s+release_channel:\s*alpha\s*$')
            self.assertNotRegex(stamped, r'(?m)^\s+release_channel:\s*development\s*$')
            self.assertIn('version: dev', (ROOT / self.FACTORY_REL).read_text(encoding='utf-8'))

    def test_stamped_factory_merges_and_generates(self):
        """Merged config and codegen must both accept the stamped Alpha channel."""
        import subprocess
        import sys

        try:
            from esphome import config as esphome_config
            from esphome.core import CORE
        except ModuleNotFoundError:
            self.skipTest('esphome is not importable in this environment')

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self._copy_tree(root)
            orig_root = r.ROOT
            r.ROOT = root
            try:
                r.stamp(self.FACTORY_REL, self.VERSION)
            finally:
                r.ROOT = orig_root

            CORE.reset()
            CORE.config_path = root / self.FACTORY_REL
            CORE.dashboard = None
            merged = esphome_config.load_config(command_line_substitutions={})
            self.assertEqual(merged['esphome']['project']['version'], self.VERSION)
            self.assertEqual(merged['mmwave_host']['release_channel'], 'alpha')

            proc = subprocess.run(
                [sys.executable, '-m', 'esphome', 'compile', str(root / self.FACTORY_REL), '--only-generate'],
                cwd=root,
                capture_output=True,
                text=True,
                timeout=600,
            )
            self.assertEqual(proc.returncode, 0, proc.stdout[-2000:] + proc.stderr[-2000:])
            self.assertNotIn("must be 'alpha'", proc.stderr + proc.stdout)

    def test_stamp_refuses_mmwave_host_without_placeholder(self):
        import re

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self._copy_tree(root)
            factory = root / self.FACTORY_REL
            factory.write_text(
                re.sub(r'(?m)^\s*release_channel:\s*development\s*\n?', '', factory.read_text(encoding='utf-8')),
                encoding='utf-8',
            )
            orig_root = r.ROOT
            r.ROOT = root
            try:
                with self.assertRaisesRegex(ValueError, 'release_channel'):
                    r.stamp(self.FACTORY_REL, self.VERSION)
            finally:
                r.ROOT = orig_root


class Ld2412FactoryStampTest(unittest.TestCase):
    """LD2412 factory stamps its own channel, and its catalog entry is the eleventh Completed target."""

    FACTORY_REL = 'tests/ld2412-esp32c3.factory.yaml'
    VERSION = 'v0.0.0-alpha.999'
    OTA = 'https://zomco.github.io/mmwave-flasher/ld2412-ESP32-C3/manifest.json'

    def _copy_tree(self, root: Path) -> None:
        for rel in (
            self.FACTORY_REL,
            'tests/ld2412-esp32c3.yaml',
            'tests/common/ld2412.yaml',
            'tests/common/_device.yaml',
            'tests/common/_areas_1d.yaml',
        ):
            src = ROOT / rel
            dst = root / rel
            dst.parent.mkdir(parents=True, exist_ok=True)
            dst.write_text(src.read_text(encoding='utf-8'), encoding='utf-8')
        shutil.copytree(ROOT / 'components', root / 'components')

    def test_factory_declares_channel_placeholder_and_flasher_ota_url(self):
        text = (ROOT / self.FACTORY_REL).read_text(encoding='utf-8')
        self.assertRegex(text, r'(?m)^mmwave_host:\s*\n(?:.*\n)*?\s+release_channel:\s*development\s*$')
        self.assertIn(self.OTA, text)
        self.assertNotIn('mmwave-component/ld2412', text)
        self.assertIn('version: dev', text)

    def test_unstamped_factory_merges_to_development(self):
        try:
            from esphome import config as esphome_config
            from esphome.core import CORE
        except ModuleNotFoundError:
            self.skipTest('esphome is not importable in this environment')
        CORE.reset()
        CORE.config_path = ROOT / self.FACTORY_REL
        CORE.dashboard = None
        merged = esphome_config.load_config(command_line_substitutions={})
        self.assertEqual(merged['esphome']['project']['version'], 'dev')
        self.assertEqual(merged['esphome']['project']['name'], 'mmwave.ld2412')
        self.assertEqual(merged['mmwave_host']['release_channel'], 'development')
        self.assertEqual(merged['update'][0]['source'], self.OTA)

    def test_stamp_sets_alpha_version_and_channel_together(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self._copy_tree(root)
            orig_root = r.ROOT
            r.ROOT = root
            try:
                r.stamp(self.FACTORY_REL, self.VERSION)
            finally:
                r.ROOT = orig_root
            stamped = (root / self.FACTORY_REL).read_text(encoding='utf-8')
            self.assertIn(f'version: "{self.VERSION}"', stamped)
            self.assertRegex(stamped, r'(?m)^\s+release_channel:\s*alpha\s*$')
            self.assertNotRegex(stamped, r'(?m)^\s+release_channel:\s*development\s*$')
            self.assertIn('version: dev', (ROOT / self.FACTORY_REL).read_text(encoding='utf-8'))

    def test_stamped_factory_merges_and_generates(self):
        import subprocess
        import sys

        try:
            from esphome import config as esphome_config
            from esphome.core import CORE
        except ModuleNotFoundError:
            self.skipTest('esphome is not importable in this environment')

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self._copy_tree(root)
            orig_root = r.ROOT
            r.ROOT = root
            try:
                r.stamp(self.FACTORY_REL, self.VERSION)
            finally:
                r.ROOT = orig_root

            CORE.reset()
            CORE.config_path = root / self.FACTORY_REL
            CORE.dashboard = None
            merged = esphome_config.load_config(command_line_substitutions={})
            self.assertEqual(merged['esphome']['project']['version'], self.VERSION)
            self.assertEqual(merged['mmwave_host']['release_channel'], 'alpha')

            proc = subprocess.run(
                [sys.executable, '-m', 'esphome', 'compile', str(root / self.FACTORY_REL), '--only-generate'],
                cwd=root,
                capture_output=True,
                text=True,
                timeout=600,
            )
            self.assertEqual(proc.returncode, 0, proc.stdout[-2000:] + proc.stderr[-2000:])
            self.assertNotIn("must be 'alpha'", proc.stderr + proc.stdout)

    def test_generated_image_reserves_a_log_listener_slot_for_the_host(self):
        """The host forwards ESPHome logs on MWCP. api and web_server register
        first, so the generated listener vector must hold at least three."""
        import re
        import subprocess
        import sys

        if importlib.util.find_spec('esphome') is None:
            self.skipTest('esphome is not importable in this environment')
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self._copy_tree(root)
            proc = subprocess.run(
                [sys.executable, '-m', 'esphome', 'compile', str(root / self.FACTORY_REL), '--only-generate'],
                cwd=root,
                capture_output=True,
                text=True,
                timeout=600,
            )
            self.assertEqual(proc.returncode, 0, proc.stdout[-2000:] + proc.stderr[-2000:])
            defines = list((root / 'tests' / '.esphome' / 'build').rglob('defines.h'))
            self.assertTrue(defines, 'no defines.h was generated')
            text = defines[0].read_text(encoding='utf-8')
            match = re.search(r'(?m)^#define ESPHOME_LOG_MAX_LISTENERS (\d+)$', text)
            self.assertIsNotNone(match, 'ESPHOME_LOG_MAX_LISTENERS is not defined')
            self.assertGreaterEqual(int(match.group(1)), 3)

    def test_default_factory_declares_no_diagnostic_entities(self):
        """Gate energies and the light value only exist in engineering mode, so
        the default build must not carry 29 entities that can never publish.
        They also pushed the device web server into a JSON overflow."""
        import subprocess
        import sys

        if importlib.util.find_spec('esphome') is None:
            self.skipTest('esphome is not importable in this environment')
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self._copy_tree(root)
            proc = subprocess.run(
                [sys.executable, '-m', 'esphome', 'compile', str(root / self.FACTORY_REL), '--only-generate'],
                cwd=root,
                capture_output=True,
                text=True,
                timeout=600,
            )
            self.assertEqual(proc.returncode, 0, proc.stdout[-2000:] + proc.stderr[-2000:])
            main = list((root / 'tests' / '.esphome' / 'build').rglob('main.cpp'))
            self.assertTrue(main, 'no main.cpp was generated')
            text = main[0].read_text(encoding='utf-8')
            self.assertNotIn('set_gate_move_sensor', text)
            self.assertNotIn('set_gate_still_sensor', text)
            self.assertNotIn('set_light_sensor', text)
            self.assertIn('set_engineering_mode(false)', text)

    def test_stamp_refuses_mmwave_host_without_placeholder(self):
        import re

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self._copy_tree(root)
            factory = root / self.FACTORY_REL
            factory.write_text(
                re.sub(r'(?m)^\s*release_channel:\s*development\s*\n?', '', factory.read_text(encoding='utf-8')),
                encoding='utf-8',
            )
            orig_root = r.ROOT
            r.ROOT = root
            try:
                with self.assertRaisesRegex(ValueError, 'release_channel'):
                    r.stamp(self.FACTORY_REL, self.VERSION)
            finally:
                r.ROOT = orig_root

    def test_catalog_entry_is_the_eleventh_completed_target(self):
        data = r.read(ROOT / 'release-targets.json')
        entry = next(item for item in data['radars'] if item['id'] == 'ld2412')
        self.assertEqual(entry['status'], 'Completed')
        self.assertEqual(entry['dimension'], '1D')
        self.assertEqual(entry['chipFamily'], 'ESP32-C3')
        self.assertEqual(entry['config'], self.FACTORY_REL)
        models, _boards = r.catalog()
        self.assertEqual([m['id'] for m in models][-1], 'ld2412')
        readme = (ROOT / 'README.md').read_text(encoding='utf-8')
        self.assertRegex(readme, r'(?mi)^\|\s*LD2412\s*\|[^\n]*\|\s*Completed\s*\|\s*$')

    def test_factory_has_no_ble_improv(self):
        text = (ROOT / self.FACTORY_REL).read_text(encoding='utf-8')
        self.assertNotIn('esp32_improv:', text)
        self.assertNotIn('improv_serial:', text)


class Ld2453FactoryStampTest(unittest.TestCase):
    """LD2453 factory points to mmwave-flasher Pages and stamps mmwave_host.release_channel as the proposed eighth catalog target. Public Completed status still needs maintainer approval."""

    def _copy_ld2453_tree(self, root: Path) -> None:
        import shutil

        (root / 'tests/common').mkdir(parents=True, exist_ok=True)
        for rel in (
            'tests/ld2453-esp32c3.yaml',
            'tests/ld2453-esp32c3.factory.yaml',
            'tests/common/ld2453.yaml',
            'tests/common/_device.yaml',
            'tests/common/_areas_host.yaml',
        ):
            dst = root / rel
            dst.write_text((ROOT / rel).read_text(encoding='utf-8'), encoding='utf-8')
        shutil.copytree(ROOT / 'components', root / 'components')

    def test_ld2453_factory_uses_migrated_flasher_ota_url_and_channel_placeholder(self):
        text = (ROOT / 'tests/ld2453-esp32c3.factory.yaml').read_text(encoding='utf-8')
        expected = 'https://zomco.github.io/mmwave-flasher/ld2453-ESP32-C3/manifest.json'
        self.assertIn(f'source: {expected}', text)
        self.assertNotIn('mmwave-component/ld2453', text)
        self.assertRegex(text, r'(?m)^mmwave_host:\s*\n\s+release_channel:\s*development\s*$')
        models, _boards = r.catalog()
        self.assertEqual([m['id'] for m in models], ['r60abd1', 'ld2450', 'ld2410c', 'ld2410b', 'ld2420', 'ld2452', 'ld2453', 'ld2454', 'ld2411s', 'rd03e', 'ld2412'])
        try:
            from esphome import config as esphome_config
            from esphome.core import CORE
        except ModuleNotFoundError:
            return
        CORE.reset()
        CORE.config_path = ROOT / 'tests/ld2453-esp32c3.factory.yaml'
        CORE.dashboard = None
        raw = esphome_config.load_config(command_line_substitutions={})
        self.assertEqual(raw['update'][0]['source'], expected)
        self.assertEqual(raw['mmwave_host']['release_channel'], 'development')

    def test_ld2453_factory_stamp_sets_alpha_version_and_channel(self):
        import tempfile

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self._copy_ld2453_tree(root)
            factory_rel = 'tests/ld2453-esp32c3.factory.yaml'
            orig_root = r.ROOT
            r.ROOT = root
            try:
                r.stamp(factory_rel, 'v0.1.0-alpha.9')
            finally:
                r.ROOT = orig_root

            stamped = (root / factory_rel).read_text(encoding='utf-8')
            self.assertIn('version: "v0.1.0-alpha.9"', stamped)
            self.assertIn('release_channel: alpha', stamped)
            self.assertNotIn('release_channel: development', stamped)

    def test_ld2453_stamp_refuses_mmwave_host_without_placeholder(self):
        import re
        import tempfile

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self._copy_ld2453_tree(root)
            factory = root / 'tests/ld2453-esp32c3.factory.yaml'
            broken = re.sub(
                r'(?m)^\s*release_channel:\s*development\s*\n?',
                '  port_count: 1\n',
                factory.read_text(encoding='utf-8'),
            )
            factory.write_text(broken, encoding='utf-8')
            orig_root = r.ROOT
            r.ROOT = root
            try:
                with self.assertRaisesRegex(ValueError, 'release_channel'):
                    r.stamp('tests/ld2453-esp32c3.factory.yaml', 'v0.1.0-alpha.9')
            finally:
                r.ROOT = orig_root


if __name__ == '__main__':
    unittest.main()
