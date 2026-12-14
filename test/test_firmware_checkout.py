#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import subprocess
import importlib.util

from pathlib import Path


def git(path, *args):
    return subprocess.check_output(["git", "-C", str(path),
        "-c", "user.name=WR test", "-c", "user.email=wr-test@example.invalid",
        "-c", "protocol.file.allow=always", *args], text=True).strip()


def commit(path, message):
    git(path, "add", ".")
    git(path, "commit", "-qm", message)
    return git(path, "rev-parse", "HEAD")


def test_reused_firmware_checkout_restores_pinned_submodule_and_gains(tmp_path, monkeypatch):
    dependency = tmp_path / "ppsi-source"
    dependency.mkdir()
    git(dependency, "init", "-q")
    (dependency / "version").write_text("pinned\n")
    pinned = commit(dependency, "Pinned PPSI")
    (dependency / "version").write_text("different\n")
    newer = commit(dependency, "Different PPSI")

    checkout = tmp_path / "wrpc-sw"
    checkout.mkdir()
    git(checkout, "init", "-q")
    for name in ("Makefile", "arch/risc-v/crt0.S", "arch/risc-v/irq_helper.c",
                 "include/board.h", "dev/sfp.c", "dev/spi_flash.c", "dev/storage-cal.c",
                 "include/irq.h", "lib/task-stats.c", "softpll/spll_helper.c",
                 "softpll/softpll_ng.c", "shell/cmd_pll.c", "shell/cmd_sfp.c"):
        path = checkout / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text("fixture\n")
    gains = checkout / "softpll/spll_main.c"
    gains.parent.mkdir(exist_ok=True)
    original = "#define MPLL_FREQ_PRELOCK_GAIN_BOOST 20\ns->pi.kp = -1100;\ns->pi.ki = -30;\n"
    gains.write_text(original)
    git(checkout, "submodule", "add", "-q", str(dependency), "ppsi")
    git(checkout / "ppsi", "checkout", "-q", pinned)
    parent = commit(checkout, "Pin firmware dependencies")
    git(checkout / "ppsi", "checkout", "-q", newer)

    path = Path(__file__).resolve().parents[1] / "litex_wr_nic/firmware/build.py"
    spec = importlib.util.spec_from_file_location("wr_firmware_build", path)
    build = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(build)
    monkeypatch.setattr(build, "CLONE_DIR", str(checkout))
    monkeypatch.setattr(build, "COMMIT_HASH", parent)

    build.checkout_commit("acorn")
    assert git(checkout / "ppsi", "rev-parse", "HEAD") == pinned
    assert "s->pi.kp = -600;" in gains.read_text()
    assert "s->pi.ki = -16;" in gains.read_text()
    assert "#define MPLL_FREQ_PRELOCK_GAIN_BOOST 5" in gains.read_text()
    build.checkout_commit("spec_a7")
    assert gains.read_text() == original


def test_tang_profile_does_not_leak_into_16bit_firmware(tmp_path, monkeypatch):
    path = Path(__file__).resolve().parents[1] / "litex_wr_nic/firmware/build.py"
    spec = importlib.util.spec_from_file_location("wr_firmware_build", path)
    build = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(build)
    checkout = tmp_path / "wrpc-sw"
    (checkout / "configs").mkdir(parents=True)
    monkeypatch.setattr(build, "CLONE_DIR", str(checkout))
    monkeypatch.setattr(build, "CONFIG_SRC", str(path.parent / "spec_a7_defconfig"))
    config = checkout / "configs/spec_a7_defconfig"

    build.copy_config_file("tang_mega_138k_pro")
    assert "CONFIG_TARGET_GENERIC_PHY_8BIT=y" in config.read_text(encoding="utf-8")
    assert "# CONFIG_TARGET_GENERIC_PHY_16BIT is not set" in config.read_text(encoding="utf-8")
    assert 'CONFIG_INIT_COMMAND="ptp stop;sfp match"' in config.read_text(encoding="utf-8")
    assert "# CONFIG_SFP_DOM is not set" in config.read_text(encoding="utf-8")
    build.copy_config_file("spec_a7")
    assert config.read_bytes() == Path(build.CONFIG_SRC).read_bytes()

    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr(build, "FIRMWARE_SRC", str(checkout / "wrc.bram"))
    monkeypatch.setattr(build, "FIRMWARE_BIN_SRC", str(checkout / "wrc.bin"))
    (checkout / "wrc.bram").write_text("12345678\n", encoding="utf-8")
    (checkout / "wrc.bin").write_bytes(bytes(range(64)))
    Path("spec_a7_wrc.bin").write_bytes(b'16-bit profile')
    build.copy_firmware("urv", "tang_mega_138k_pro")
    assert Path("spec_a7_wrc.bin").read_bytes() == b'16-bit profile'
    assert Path("tang_mega_138k_pro_wrc.bin").read_bytes() == bytes(range(64))


def test_wr_delays_are_built_into_sfp_info_defaults(tmp_path, monkeypatch):
    path = Path(__file__).resolve().parents[1] / "litex_wr_nic/firmware/build.py"
    spec = importlib.util.spec_from_file_location("wr_firmware_build", path)
    build = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(build)
    checkout = tmp_path / "wrpc-sw"
    (checkout / "dev").mkdir(parents=True)
    monkeypatch.setattr(build, "CLONE_DIR", str(checkout))
    source = ("struct sfp_info sfp_info = {\n\t.version = WRC_G_SFP_VERSION,\n\t.sfp_params = {\n"
        "\t\t.alpha = 0, /* default value for alpha */\n\t},\n};\n")
    sfp = checkout / "dev/sfp.c"
    sfp.write_text(source)

    # No delays: the pinned source is untouched.
    build.configure_wr_delays(None)
    assert sfp.read_text() == source

    # Delays start in sfp_info, where a matched module still replaces them.
    build.configure_wr_delays((384000, -1200))
    text = sfp.read_text()
    assert "\t\t.dTx = 384000, /* LiteX-WR-NIC build default (ps) */\n\t\t.dRx = -1200,\n" in text
    assert text.index(".alpha = 0") < text.index(".dTx") < text.index("\t},\n};")

    # A reused checkout (SKIP_WRPC_SW_CHECKOUT): new values replace the old ones, none removes them.
    build.configure_wr_delays((1000, 2000))
    text = sfp.read_text()
    assert text.count(".dTx") == 1 and "\t\t.dTx = 1000," in text and "\t\t.dRx = 2000,\n" in text
    build.configure_wr_delays(None)
    assert sfp.read_text() == source
