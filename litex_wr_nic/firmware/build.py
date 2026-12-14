#!/usr/bin/env python3

#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2024 Warsaw University of Technology
# Copyright (c) 2024 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import os
import re
import sys
import shutil
import tarfile
import argparse
import subprocess
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from litex.build import tools

from litex_wr_nic.gateware.wr_cpu import WR_CPU_PROFILES, wr_cpu_firmware_filename
from litex_wr_nic.wr_boot import write_boot_image

# Toolchain and firmware variables -----------------------------------------------------------------

TOOLCHAIN_URL     = "https://gitlab.com/ohwr/project/wrpc-sw/-/wikis/uploads/9f9224d2249848ed3e854636de9c08dc/riscv-11.2-small.tgz"
TOOLCHAIN_ARCHIVE = "riscv-11.2-small.tgz"
TOOLCHAIN_DIR     = "riscv-11.2-small"

REPO_URL          = "https://gitlab.com/ohwr/project/wrpc-sw.git"
CLONE_DIR         = "wrpc-sw"

COMMIT_HASH       = "13527cd68e1833214a89e4ee8c5b208188ff0e6a"
CONFIG_SRC        = "spec_a7_defconfig"

FIRMWARE_SRC       = os.path.join(CLONE_DIR, "wrc.bram")
FIRMWARE_BIN_SRC   = os.path.join(CLONE_DIR, "wrc.bin")

SDBFS_DEST        = "sdb-wrpc.bin"
SDBFS_SRC         = "sdbfs"

# Build Helpers/Functions --------------------------------------------------------------------------

def run_command(command, cwd=None):
    """Run a shell command."""
    try:
        subprocess.run(command, cwd=cwd, check=True, shell=True)
    except subprocess.CalledProcessError as e:
        print(f"Error: Command '{e.cmd}' failed with exit code {e.returncode}.")
        exit(1)

def init_riscv_toolchain():
    """Download and extract the RISC-V toolchain, and add it to PATH."""
    if not os.path.exists(TOOLCHAIN_DIR):
        print("Downloading RISC-V toolchain...")
        run_command(f"wget {TOOLCHAIN_URL}")
        print("Extracting toolchain...")
        with tarfile.open(TOOLCHAIN_ARCHIVE, "r:gz") as tar:
            tar.extractall()
    toolchain_bin_path = os.path.join(os.getcwd(), TOOLCHAIN_DIR, "bin")
    os.environ["PATH"] = toolchain_bin_path + os.pathsep + os.environ["PATH"]

def check_riscv_toolchain():
    """Check if riscv32-elf-gcc is available."""
    try:
        subprocess.run(["riscv32-elf-gcc", "--version"], check=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    except (subprocess.CalledProcessError, FileNotFoundError):
        print("Error: riscv32-elf-gcc not found in PATH.")
        exit(1)

def clone_repository():
    """Clone the repository if it does not exist."""
    if not os.path.exists(CLONE_DIR):
        run_command(f"git clone {REPO_URL} --recursive")

def checkout_commit(target="spec_a7"):
    """Checkout the specific commit in the repository."""
    # Ensure no kp/ki modifications.
    run_command(f"git checkout softpll/spll_main.c", cwd=CLONE_DIR)
    run_command(f"git checkout {COMMIT_HASH}", cwd=CLONE_DIR)
    # Reused checkouts must also use the submodule revisions pinned by WRPC.
    run_command("git submodule update --init --recursive", cwd=CLONE_DIR)
    # These files receive the project-local CPU-profile overlay below. Restore
    # only those owned files so repeated uRV/VexRiscv builds cannot leak flags.
    run_command(
        f"git checkout {COMMIT_HASH} -- Makefile arch/risc-v/crt0.S arch/risc-v/irq_helper.c "
        "include/board.h include/irq.h dev/sfp.c dev/spi_flash.c dev/storage-cal.c "
        "lib/task-stats.c softpll/spll_helper.c softpll/softpll_ng.c shell/cmd_pll.c "
        "shell/cmd_sfp.c",
        cwd=CLONE_DIR)

    # Acorn's MMCM actuator needs more tracking bandwidth than the old
    # -150/-2 profile: that profile repeatedly crossed PPSI's 120 ps limit.
    # Keep the acquisition proportional gain unchanged (150*20 == 600*5)
    # when increasing the phase-loop gains; the frequency prelock branch
    # must not inherit a fourfold proportional gain increase.
    # HyVision starts with this MMCM profile too; qualify gains on hardware.
    if target in ("acorn", "hyvision"):
        tools.replace_in_file(f"{CLONE_DIR}/softpll/spll_main.c", "s->pi.kp = -1100;", "s->pi.kp = -600;")
        tools.replace_in_file(f"{CLONE_DIR}/softpll/spll_main.c", "s->pi.ki = -30;", "s->pi.ki = -16;")
        tools.replace_in_file(f"{CLONE_DIR}/softpll/spll_main.c",
            "#define MPLL_FREQ_PRELOCK_GAIN_BOOST 20", "#define MPLL_FREQ_PRELOCK_GAIN_BOOST 5")

def copy_config_file(target="spec_a7"):
    """Copy the configuration file to the repository."""
    config_dest = os.path.join(CLONE_DIR, "configs/spec_a7_defconfig")
    if not os.path.exists(CONFIG_SRC):
        print(f"Error: Configuration file {CONFIG_SRC} does not exist.")
        exit(1)
    shutil.copy(CONFIG_SRC, config_dest)
    if target == "tang_mega_138k_pro":
        config = Path(config_dest).read_text(encoding="utf-8")
        config = config.replace("# CONFIG_TARGET_GENERIC_PHY_8BIT is not set", "CONFIG_TARGET_GENERIC_PHY_8BIT=y")
        config = config.replace("CONFIG_TARGET_GENERIC_PHY_16BIT=y", "# CONFIG_TARGET_GENERIC_PHY_16BIT is not set")
        # The gateware serves a copy of the module EEPROM (SFF-8472 A0h); the
        # diagnostics page (A2h) is not copied, so DOM stays disabled.
        config = config.replace("CONFIG_SFP_DOM=y", "# CONFIG_SFP_DOM is not set")
        # Identify the module at start-up; the target has no persistent
        # calibration storage, so the role is selected from the console.
        config = config.replace('CONFIG_INIT_COMMAND="vlan off;ptp stop;sfp match;mode slave;ptp start"',
            'CONFIG_INIT_COMMAND="ptp stop;sfp match"')
        Path(config_dest).write_text(config, encoding="utf-8")

def configure_cpu_profile(cpu_type, peripheral_origin=None):
    """Add the small WRPC CPU abstraction needed by CPUs other than uRV.

    ``cpu_type`` names the CPU the image runs on, as in WR_CPU_PROFILES.
    ``peripheral_origin`` relocates WRPC's peripheral window for a CPU that
    reaches it through a SoC address decoder. WR decodes address bits 15:2,
    so only the base changes.
    """
    makefile   = os.path.join(CLONE_DIR, "Makefile")
    crt0       = os.path.join(CLONE_DIR, "arch/risc-v/crt0.S")
    irq_helper = os.path.join(CLONE_DIR, "arch/risc-v/irq_helper.c")
    if peripheral_origin is not None:
        tools.replace_in_file(
            os.path.join(CLONE_DIR, "include/board.h"),
            "#ifdef CONFIG_ARCH_RISCV\n    #define DEV_BASE\t0x100000",
            f"#ifdef CONFIG_ARCH_RISCV\n    #define DEV_BASE\t{peripheral_origin:#010x}",
        )
    tools.replace_in_file(
        makefile,
        "asflags-y = $(archflags-y)\n",
        "asflags-y = $(archflags-y)\nasflags-y += $(WR_CPU_ASFLAGS)\n",
    )
    tools.replace_in_file(
        makefile,
        "cflags-y += $(archflags-y)\n",
        "cflags-y += $(archflags-y)\ncflags-y += $(WR_CPU_CFLAGS)\n",
    )
    tools.replace_in_file(
        crt0,
        "_entry:\n\n    la     gp, _gp",
        "_entry:\n\n"
        "#if defined(WR_CPU_VEXRISCV) || defined(WR_CPU_AE350)\n"
        "    /* These CPUs do not reset mtvec to the WRPC handler. */\n"
        "    la     t0, _exception_entry\n"
        "    csrw   mtvec, t0\n"
        "#endif\n"
        "#ifdef WR_CPU_AE350\n"
        "    /* AndeStar V5 mcache_ctl: enable the instruction and data\n"
        "       caches, which reset disabled. Fetching WRPC from fabric\n"
        "       memory over the CPU's AHB port is otherwise the bottleneck. */\n"
        "    li     t0, 0x3\n"
        "    csrs   0x7ca, t0\n"
        "#endif\n\n"
        "    la     gp, _gp",
    )
    tools.replace_in_file(
        irq_helper,
        "void enable_irq(void)\n{\n    unsigned long t;\n\n",
        "void enable_irq(void)\n{\n    unsigned long t;\n\n"
        "#ifdef WR_CPU_VEXRISCV\n"
        "    /* LiteX VexRiscv masks its external interrupt array in CSR BC0. */\n"
        "    asm volatile (\"csrw 0xbc0, %0\" : : \"r\"(1));\n"
        "#endif\n"
        "#ifdef WR_CPU_AE350\n"
        "    /* The claimed source of the last interrupt, for diagnostics. */\n"
        "    ae350_plic_source = 0;\n"
        "#endif\n\n",
    )
    if cpu_type == "ae350":
        from litex_wr_nic.gateware.wr_common import _replace_once

        # WRPC's RISC-V interrupt path expects the core to present its
        # external interrupt directly. The AE350 routes the fabric's user
        # interrupts through its own PLIC, which is internal to the hard CPU:
        # a source must be enabled there, and every interrupt claimed and
        # completed or the external interrupt stays asserted.
        tools.replace_in_file(
            irq_helper,
            "#include \"irq.h\"",
            "#include <stdint.h>\n#include \"irq.h\"\n\n"
            "#ifdef WR_CPU_AE350\n"
            "volatile uint32_t ae350_plic_source;\n"
            "#endif",
        )
        _replace_once(os.path.join(CLONE_DIR, "include/irq.h"),
            """#elif defined(CONFIG_ARCH_RISCV)

static inline void clear_irq(void) {
    unsigned long t;
    /* AW: needed? */
    asm volatile ("csrrc %0, mip, %1" : "=r"(t) : "r"(1 << 11));
}

static inline void init_irq(void) {}
""",
            """#elif defined(CONFIG_ARCH_RISCV) && defined(WR_CPU_AE350)

/* AndeStar NCEPLIC100 in the AE350 platform, seen only by this CPU. */
#include <stdint.h>

#define AE350_PLIC_BASE      0xe4000000
#define AE350_PLIC_SOURCES   32
#define AE350_PLIC_PRIORITY  ((volatile uint32_t *)(AE350_PLIC_BASE))
#define AE350_PLIC_ENABLE    ((volatile uint32_t *)(AE350_PLIC_BASE + 0x2000))
#define AE350_PLIC_THRESHOLD (*(volatile uint32_t *)(AE350_PLIC_BASE + 0x200000))
#define AE350_PLIC_CLAIM     (*(volatile uint32_t *)(AE350_PLIC_BASE + 0x200004))

extern volatile uint32_t ae350_plic_source;

static inline void clear_irq(void) {
    /* Claim after draining the core's FIFO: the source is still pending,
       and completing it lets the PLIC assert the next interrupt. */
    uint32_t source = AE350_PLIC_CLAIM;
    if (source) {
        ae350_plic_source = source;
        AE350_PLIC_CLAIM  = source;
    }
}

static inline void init_irq(void) {
    int source;
    /* The fabric's user interrupts (GP_INT) occupy a platform-specific
       source range; enable them all and record which one arrives. */
    for (source = 1; source < AE350_PLIC_SOURCES; source++)
        AE350_PLIC_PRIORITY[source] = 1;
    AE350_PLIC_ENABLE[0] = 0xfffffffe;
    AE350_PLIC_THRESHOLD = 0;
}

#elif defined(CONFIG_ARCH_RISCV)

static inline void clear_irq(void) {
    unsigned long t;
    /* AW: needed? */
    asm volatile ("csrrc %0, mip, %1" : "=r"(t) : "r"(1 << 11));
}

static inline void init_irq(void) {}
""")

def configure_source_fixes(read_only_storage=False):
    """Apply compatibility fixes to the pinned WRPC sources."""
    from litex_wr_nic.gateware.wr_common import _replace_once
    def patch(name, before, after):
        _replace_once(os.path.join(CLONE_DIR, name), before, after)

    # The CPU map differs from the host map (whose wdiag offset is 0x900).
    patch("include/board.h",
        "#define BASE_WDIAGS_PRIV        (DEV_BASE + 0x900)",
        "#define BASE_WDIAGS_PRIV        (DEV_BASE + 0x800)")
    # Slave mode does not imply that the WR extension is active. Its servo
    # pointer is NULL during discovery, fallback to PTP and link loss.
    patch("lib/task-stats.c",
        "if (wrc_ptp_get_mode() == WRC_MODE_SLAVE) {\n#if CONFIG_HAS_EXT_WR",
        "if (wrc_ptp_get_mode() == WRC_MODE_SLAVE && wrh_servo) {\n#if CONFIG_HAS_EXT_WR")
    patch("dev/sfp.c", "int sfp_match(int force)\n{",
        "int sfp_match(int force)\n{\n\tint match;\n")
    patch("dev/sfp.c",
        "if (storage_match_sfp(&sfp_info.sfp_params) == 0) {\n"
        "\t\tsfp_info.sfp_in_db = SFP_NOT_MATCHED;\n\t\treturn -ENXIO;",
        "match = storage_match_sfp(&sfp_info.sfp_params);\n"
        "\tif (match <= 0) {\n\t\tsfp_info.sfp_in_db = SFP_NOT_MATCHED;\n"
        "\t\treturn match < 0 ? match : -ENXIO;")
    # Without calibration storage, matching fails with the storage error
    # instead of -ENXIO. Report every failure as unmatched: the delays and
    # alpha printed otherwise are defaults, not the module's calibration.
    patch("shell/cmd_sfp.c",
        "\t\tif (ret == -ENXIO) {\n\t\t\tpp_printf(\"Could not match to DB\\n\");",
        "\t\tif (ret) {\n\t\t\tpp_printf(\"Could not match to DB\\n\");")

    if read_only_storage:
        # SRAM qualification must not silently save automatic PHY/RX calibration.
        # Keep new calibration in RAM, and reject all SPI flash writes/erases,
        # including commands from an existing startup script.
        patch("dev/storage-cal.c", "return storage_save_calibration();",
            "/* SRAM qualification: the updated calibration remains in RAM. */\n\treturn 0;")
        patch("dev/spi_flash.c", '#include "wrc-debug.h"',
            '#include <errno.h>\n#include "wrc-debug.h"')
        for signature, result in (
            ("int spi_flash_write(struct spi_flash_device *dev, uint32_t addr, uint8_t *buf, int count)", "-EROFS"),
            ("int spi_flash_erase(struct spi_flash_device *dev, uint32_t addr, int count)", "-EROFS"),
            ("void spi_flash_erase_sector(struct spi_flash_device *dev, uint32_t addr)", ""),
        ):
            patch("dev/spi_flash.c", signature + "\n{",
                signature + "\n{\n\t/* SRAM qualification: persistent flash is read-only. */\n"
                + (f"\treturn {result};\n" if result else "\treturn;\n"))


def configure_pll_trace(decimation=0):
    """Emit complete main/helper samples without changing the controller rate."""
    if not decimation:
        return
    if decimation < 1 or decimation > 1024 or decimation & (decimation - 1):
        raise ValueError("PLL trace decimation must be a power of two from 1 to 1024")
    from litex_wr_nic.gateware.wr_common import _replace_once
    main = Path(CLONE_DIR) / "softpll/spll_main.c"
    text = main.read_text()
    start = text.index("\tspll_debug(s->dbg_src_id, SPLL_DBG_SIGNAL_PHASE_CURRENT,")
    end = text.index("\n\n\t/* Wait for both out and ref tags */", start)
    block = text[start:end]
    gated = (f"\tif (spll_trace_burst || (s->sample_n & {decimation - 1}) == 0) {{\n"
        + f"\t\tspll_debug(s->dbg_src_id, 11, spll_trace_burst ? 1 : {decimation}, 0);\n"
        + "\n".join("\t" + line for line in block.replace("s->sample_n++", "s->sample_n").splitlines())
        + "\n\t}\n\tif (spll_trace_burst) spll_trace_burst--;\n\ts->sample_n++;")
    _replace_once(str(main), block, gated)
    _replace_once(str(main), "#undef WITH_SEQUENCING",
        "unsigned spll_trace_burst;\n\n#undef WITH_SEQUENCING")
    helper = Path(CLONE_DIR) / "softpll/spll_helper.c"
    text = helper.read_text()
    start = text.index("\t//spll_debug(SPLL_DBG_SRC_HELPER, SPLL_DBG_SIGNAL_TIME_MS,")
    end = text.index("\n\n\tld_update", start)
    block = text[start:end]
    gated = (f"\tif ((s->sample_n & {decimation - 1}) == 0) {{\n"
        + f"\t\tspll_debug(SPLL_DBG_SRC_HELPER, 11, {decimation}, 0);\n"
        + "\n".join("\t" + line for line in block.replace("//spll_debug", "spll_debug").replace("s->sample_n++", "s->sample_n").splitlines())
        + "\n\t}\n\ts->sample_n++;")
    _replace_once(str(helper), block, gated)
    shutil.copy2(Path(__file__).with_name("pll_trace_step.h"),
        Path(CLONE_DIR) / "softpll/litex_pll_trace_step.h")
    _replace_once(str(Path(CLONE_DIR) / "softpll/softpll_ng.c"),
        "volatile struct softpll_state softpll;",
        'volatile struct softpll_state softpll;\n#include "litex_pll_trace_step.h"')
    shell = str(Path(CLONE_DIR) / "shell/cmd_pll.c")
    _replace_once(shell, '#include "wrc.h"',
        '#include "wrc.h"\n#include "wrpc.h"\nextern int spll_debug_step(int phase_ps);')
    _replace_once(shell, "#define CMD_GAIN 9", "#define CMD_GAIN 9\n#define CMD_STEP 10")
    _replace_once(shell, '\t[CMD_GAIN] = "gain",', '\t[CMD_GAIN] = "gain",\n\t[CMD_STEP] = "step",')
    _replace_once(shell, '\t[CMD_GAIN] = 5,', '\t[CMD_GAIN] = 5,\n\t[CMD_STEP] = 1,')
    _replace_once(shell, '\tcase CMD_GAIN:',
        '\tcase CMD_STEP:\n\t\tif (wrc_ptp_run(-1)) return -EBUSY;\n'
        '\t\treturn spll_debug_step(vals[1]);\n\tcase CMD_GAIN:')


def configure_wr_delays(wr_delays=None):
    """Default WR link delays (dTx, dRx) in ps, for a target without calibration storage.

    WRPC applies sfp_info's delays at each "ptp start". They start from these defaults, and a
    module found in the SFP database still replaces them with its own.
    """
    from litex_wr_nic.gateware.wr_common import _replace_once
    path = os.path.join(CLONE_DIR, "dev/sfp.c")
    # A checkout kept with SKIP_WRPC_SW_CHECKOUT may hold a previous build's defaults: drop them
    # first, so they are neither kept nor overridden by a second initializer.
    with open(path, "r", encoding="utf-8") as f:
        contents = f.read()
    cleaned = re.sub(r"\t\t\.dTx = -?\d+, /\* LiteX-WR-NIC build default \(ps\) \*/\n"
        r"\t\t\.dRx = -?\d+,\n", "", contents)
    if cleaned != contents:
        with open(path, "w", encoding="utf-8") as f:
            f.write(cleaned)
    if wr_delays is None:
        return
    dtx, drx = wr_delays
    _replace_once(path,
        "\t\t.alpha = 0, /* default value for alpha */\n",
        "\t\t.alpha = 0, /* default value for alpha */\n"
        f"\t\t.dTx = {int(dtx)}, /* LiteX-WR-NIC build default (ps) */\n"
        f"\t\t.dRx = {int(drx)},\n")

def build_firmware(cpu_type, read_only_storage=False, pll_trace_decimation=0,
    peripheral_origin=None, wr_delays=None):
    """Build the firmware."""
    configure_cpu_profile(cpu_type, peripheral_origin)
    configure_source_fixes(read_only_storage)
    configure_wr_delays(wr_delays)
    configure_pll_trace(pll_trace_decimation)
    run_command("make clean", cwd=CLONE_DIR)
    run_command("make spec_a7_defconfig", cwd=CLONE_DIR)
    cpu_flags = {
        "vexriscv" : "-DWR_CPU_VEXRISCV",
        "ae350"    : "-DWR_CPU_AE350",
    }.get(cpu_type, "")
    run_command(
        f"make WR_CPU_CFLAGS={cpu_flags} WR_CPU_ASFLAGS={cpu_flags}",
        cwd=CLONE_DIR)

def copy_firmware(cpu_type, target="spec_a7"):
    """Copy the resulting firmware to the destination."""
    # Keep the historical 16-bit PHY filenames; the 8-bit profile is distinct.
    profile = "tang_mega_138k_pro" if target == "tang_mega_138k_pro" else "spec_a7"
    firmware_dest      = wr_cpu_firmware_filename(cpu_type, "bram", profile)
    firmware_bin_dest  = wr_cpu_firmware_filename(cpu_type, "bin", profile)
    firmware_boot_dest = wr_cpu_firmware_filename(cpu_type, "boot", profile)
    if not os.path.exists(FIRMWARE_SRC):
        print(f"Error: Firmware file {FIRMWARE_SRC} does not exist.")
        exit(1)
    shutil.copy(FIRMWARE_SRC, firmware_dest)
    if not os.path.exists(FIRMWARE_BIN_SRC):
        print(f"Error: Firmware file {FIRMWARE_BIN_SRC} does not exist.")
        exit(1)
    shutil.copy(FIRMWARE_BIN_SRC, firmware_bin_dest)
    write_boot_image(firmware_bin_dest, firmware_boot_dest, cpu_type=cpu_type)

def build_sdbfs():
    """Build the SDB filesystem."""
    sdbfs_tool_path = os.path.join(CLONE_DIR, "tools", "gensdbfs")
    sdbfs_src_path = os.path.abspath(SDBFS_SRC)
    sdbfs_dest_path = os.path.abspath(SDBFS_DEST)

    if not os.path.exists(sdbfs_tool_path):
        print(f"Error: SDBFS tool {sdbfs_tool_path} does not exist.")
        exit(1)

    tools_path = os.path.join(CLONE_DIR, "tools")
    os.environ["PATH"] = tools_path + os.pathsep + os.environ["PATH"]

    # Run the command to generate SDB filesystem
    run_command(f"./gensdbfs -b 65536 {sdbfs_src_path} {sdbfs_dest_path}", cwd=tools_path)


# Main ---------------------------------------------------------------------------------------------

def main():
    # Keep all historical relative paths stable when this script is invoked
    # from the repository root (for example by the resource-matrix helper).
    os.chdir(Path(__file__).resolve().parent)
    parser = argparse.ArgumentParser(description="LiteX-WR-NIC on Acorn Baseboard Mini.")
    parser.add_argument("--target", default="spec_a7", help="Target Board.",
        choices=["spec_a7", "acorn", "hyvision", "tang_mega_138k_pro"])
    parser.add_argument("--wr-cpu-type", default="urv", choices=WR_CPU_PROFILES,
        help="WR CPU firmware profile, named after the CPU that runs it (default: urv).")
    parser.add_argument("--read-only-storage", action="store_true",
        help="Retain calibration in RAM and disable firmware SPI flash writes/erases.")
    parser.add_argument("--peripheral-origin", type=lambda v: int(v, 0), default=None,
        help="Base address of WRPC's peripheral window for a SoC-provided CPU.")
    parser.add_argument("--wr-delays", type=int, nargs=2, metavar=("TX_PS", "RX_PS"), default=None,
        help="Default WR link delays dTx/dRx in ps, used unless the SFP database matches the module.")
    parser.add_argument("--pll-trace-decimation", type=int, default=0,
        help="Emit every Nth main/helper PLL sample (power of two, 1..1024; 0 keeps upstream tracing).")
    args = parser.parse_args()

    init_riscv_toolchain()
    check_riscv_toolchain()
    clone_repository()
    if "SKIP_WRPC_SW_CHECKOUT" not in os.environ:
        checkout_commit(args.target)
    copy_config_file(args.target)
    build_firmware(args.wr_cpu_type, args.read_only_storage, args.pll_trace_decimation,
        args.peripheral_origin, args.wr_delays)
    copy_firmware(args.wr_cpu_type, args.target)
    build_sdbfs()
    print("Build process completed successfully.")

if __name__ == "__main__":
    main()
