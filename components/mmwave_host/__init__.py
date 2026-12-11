import os
import re
import subprocess
from pathlib import Path

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import logger, wifi
from esphome.components.esp32 import (
    add_idf_sdkconfig_option,
    is_idf_sdkconfig_option_enabled,
)
from esphome.const import CONF_ID
from esphome.core import CoroPriority, coroutine_with_priority

CODEOWNERS = ["@zomco"]
DEPENDENCIES = ["logger", "wifi"]

mmwave_host_ns = cg.esphome_ns.namespace("mmwave_host")
MwcpRadar = mmwave_host_ns.class_("MwcpRadar")
MwcpHost = mmwave_host_ns.class_("MwcpHost", cg.Component)

CONF_RADAR_ID = "radar_id"
# Diagnostic-only: a synthetic LOG stream for stress soaks (r2 review R2-A).
# 0 (the default) compiles to nothing; production profiles never set it.
CONF_LOG_PRESSURE_HZ = "log_pressure_hz"
CONF_FIRMWARE_VERSION = "firmware_version"
CONF_RELEASE_CHANNEL = "release_channel"
CONF_BUILD_PROFILE = "build_profile"
CONF_GIT_SHA = "git_sha"

_HEX40_RE = re.compile(r"^[0-9a-f]{40}$")
_TAGGED_SHA_RE = re.compile(r"^[0-9a-f]{7,16}(?:\+patch-[0-9a-f]{7,16}|-dirty)$")


def _repo_root() -> Path:
    return Path(__file__).resolve().parents[2]


def _same_path(left: Path, right: Path) -> bool:
    try:
        return os.path.samefile(left, right)
    except OSError:
        return os.path.normcase(os.path.realpath(left)) == os.path.normcase(os.path.realpath(right))


def _git_repo_head(repo: Path) -> str:
    """Return HEAD only when repo itself is the git repository toplevel."""
    try:
        top = subprocess.check_output(
            ["git", "-C", str(repo), "rev-parse", "--show-toplevel"],
            text=True,
            stderr=subprocess.DEVNULL,
        ).strip()
    except (OSError, subprocess.CalledProcessError):
        return ""
    if not top or not _same_path(Path(top), repo):
        return ""
    try:
        sha = subprocess.check_output(
            ["git", "-C", str(repo), "rev-parse", "HEAD"],
            text=True,
            stderr=subprocess.DEVNULL,
        ).strip().lower()
    except (OSError, subprocess.CalledProcessError):
        return ""
    return sha if _HEX40_RE.fullmatch(sha) else ""


def validate_git_sha(value):
    value = cv.string(value).strip()
    if value == "unknown":
        return value
    if len(value.encode("utf-8")) > 40:
        raise cv.Invalid(f"git_sha exceeds 40 UTF-8 bytes: {value!r}")
    if _HEX40_RE.fullmatch(value) or _TAGGED_SHA_RE.fullmatch(value):
        return value
    raise cv.Invalid(
        "git_sha must be a 40-char lowercase hex commit, '<prefix>+patch-<hash>', '<prefix>-dirty', or 'unknown'"
    )


def resolve_git_sha(repo: Path, configured: str | None = None) -> str:
    """Resolve component git SHA without ever walking up to a parent repository."""
    repo_head = _git_repo_head(repo)
    if configured is not None:
        normalized = validate_git_sha(configured)
        if normalized == "unknown":
            return ""
        if repo_head:
            if _HEX40_RE.fullmatch(normalized):
                if normalized != repo_head:
                    raise cv.Invalid(
                        f"mmwave_host git_sha '{normalized}' does not match component git HEAD '{repo_head}'"
                    )
            else:
                prefix = normalized.split("+", 1)[0].split("-", 1)[0]
                if not repo_head.startswith(prefix):
                    raise cv.Invalid(
                        f"mmwave_host git_sha '{normalized}' does not match component git HEAD prefix '{repo_head}'"
                    )
        return normalized
    return repo_head


def _validate_host_config(config):
    if CONF_GIT_SHA in config:
        resolve_git_sha(_repo_root(), config[CONF_GIT_SHA])
    return config


CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(MwcpHost),
            cv.Required(CONF_RADAR_ID): cv.use_id(MwcpRadar),
            cv.Optional(CONF_LOG_PRESSURE_HZ, default=0): cv.int_range(min=0, max=20),
            # Host tests keep the historical identity. A factory build reports
            # ESPHOME_PROJECT_VERSION instead, so a stamped version: line wins.
            cv.Optional(CONF_FIRMWARE_VERSION, default="mwcp-host"): cv.All(cv.string, cv.Length(min=1, max=64)),
            cv.Optional(CONF_RELEASE_CHANNEL, default="development"): cv.one_of(
                "alpha", "beta", "development", "dev", lower=True
            ),
            cv.Optional(CONF_BUILD_PROFILE, default="host-enabled"): cv.All(cv.string, cv.Length(min=1, max=32)),
            cv.Optional(CONF_GIT_SHA): validate_git_sha,
        }
    ).extend(cv.COMPONENT_SCHEMA),
    _validate_host_config,
)


def _cxx_string(name, value):
    escaped = value.replace("\\", "\\\\").replace('"', '\\"')
    cg.add_cxx_build_flag(f'-D{name}=\\"{escaped}\\"')


@coroutine_with_priority(CoroPriority.FINAL)
async def _own_usb_serial_jtag() -> None:
    # Shipped host profiles keep native USB for MWCP. A diagnostic build that
    # already selected the USB Serial/JTAG console is the one exception:
    # forcing NONE removes the VFS driver while logger still calls it.
    if is_idf_sdkconfig_option_enabled("CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG"):
        return
    add_idf_sdkconfig_option("CONFIG_ESP_CONSOLE_NONE", True)
    add_idf_sdkconfig_option("CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG", False)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    # The host forwards ESPHome log lines on the MWCP logs stream, so it needs
    # its own listener slot. Without this request ESPHome sizes the listener
    # vector from api and web_server only; the host registers last and was
    # silently dropped, leaving the logs stream permanently empty.
    logger.request_log_listener()
    # A scan is started only when ESPHome can prove which scan a completion
    # belongs to: the pinned patch adds start_scan_for_component() and a
    # completion listener that echoes the request's generation. On stock ESPHome
    # none of that exists, and wifi.scan fails with UNSUPPORTED rather than
    # guessing which scan finished.
    if hasattr(wifi, "request_wifi_scan_completion_listener"):
        wifi.request_wifi_scan_completion_listener()
        cg.add_define("MWCP_WIFI_SCAN_OWNERSHIP")
    # Keeping the results disables ESPHome's configured-network filter, so the
    # UI sees every AP.
    wifi.request_wifi_scan_results()
    # Pauses ESPHome's post-connect roaming scans while an owned scan is active,
    # so the radio is never handed a second scan mid-request.
    wifi.enable_runtime_roaming_suppression()
    repo = _repo_root()
    cg.add_cxx_build_flag("-I" + (repo / "protocol" / "cpp").as_posix())
    cg.add_cxx_build_flag("-I" + (repo / "components" / "mmwave_host").as_posix())
    cg.add_cxx_build_flag("-I" + (repo / "components" / "r60abd1").as_posix())
    cg.add(var.set_radar(await cg.get_variable(config[CONF_RADAR_ID])))
    sha = resolve_git_sha(repo, config.get(CONF_GIT_SHA))
    if sha:
        # Either repo's own HEAD or an explicitly configured snapshot/patch identity.
        # Non-git snapshots without explicit git_sha omit MWCP_GIT_SHA (nullptr in C++)
        # instead of borrowing a parent git repository's HEAD.
        _cxx_string("MWCP_GIT_SHA", sha)
    rel_channel = config[CONF_RELEASE_CHANNEL]
    if rel_channel == "dev":
        rel_channel = "development"

    from esphome.core import CORE
    proj = CORE.config.get("esphome", {}).get("project", {}) if hasattr(CORE, "config") and CORE.config else {}
    proj_version = proj.get("version")
    if proj_version and proj_version != "dev":
        import re
        if re.search(r"-alpha\.\d+$", proj_version):
            if rel_channel != "alpha":
                raise cv.Invalid(
                    f"mmwave_host release_channel must be 'alpha' for alpha project version '{proj_version}', got '{rel_channel}'"
                )
        elif rel_channel == "alpha":
            raise cv.Invalid(
                f"mmwave_host release_channel cannot be 'alpha' for non-alpha project version '{proj_version}'"
            )
    elif rel_channel == "alpha":
        raise cv.Invalid(
            "mmwave_host release_channel cannot be 'alpha' when project version is 'dev' or unset"
        )

    _cxx_string("MWCP_FIRMWARE_VERSION", config[CONF_FIRMWARE_VERSION])
    _cxx_string("MWCP_RELEASE_CHANNEL", rel_channel)
    _cxx_string("MWCP_BUILD_PROFILE", config[CONF_BUILD_PROFILE])
    pressure_hz = config[CONF_LOG_PRESSURE_HZ]
    if pressure_hz:
        # Diagnostic stress profile only; see CONF_LOG_PRESSURE_HZ above.
        cg.add_cxx_build_flag(f"-DMWCP_LOG_PRESSURE_HZ={int(pressure_hz)}")
    await _own_usb_serial_jtag()
