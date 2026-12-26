#!/usr/bin/env python3
"""Build and run the real HMI LVGL preview, then convert PPM frames to PNG.

Reproduce from a clean tree (CMake/ninja build dirs are recreated as needed):

    python3 tests/hmi_ui_preview/render_previews.py --clean

Default PNG output: /mnt/d/workspace/ai_agent_ws/deepseek_harness/hmi_previews_portrait
(WSL).  Override with --out-dir.  The LVGL heap defaults to 128 KiB; pass
--mem-kb 64 for the low-memory check (CMake cache variable
HMI_PREVIEW_LV_MEM_KB).  This project is standalone and is never part of the
ESP-IDF build.
"""

from __future__ import annotations

import argparse
import os
import shutil
import subprocess
import sys
from pathlib import Path

from PIL import Image

WSL_DEFAULT_OUT = "/mnt/d/workspace/ai_agent_ws/deepseek_harness/hmi_previews_portrait"


def find_cmake() -> str:
    exe = shutil.which("cmake")
    if exe:
        return exe
    home = Path.home()
    candidates = sorted(home.glob(".espressif/tools/cmake/*/bin/cmake"))
    if candidates:
        return str(candidates[-1])
    raise SystemExit("cmake not found (looked in PATH and ~/.espressif/tools/cmake)")


def run(cmd: list[str], cwd: Path | None = None) -> None:
    print("+", " ".join(cmd), flush=True)
    subprocess.run(cmd, cwd=cwd, check=True)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out-dir", default=WSL_DEFAULT_OUT,
                        help="Directory for final PNG previews")
    parser.add_argument("--jobs", type=int, default=max(1, min(8, os.cpu_count() or 4)))
    parser.add_argument("--clean", action="store_true",
                        help="Delete build/ and out/ before configuring")
    parser.add_argument("--mem-kb", type=int, default=128, metavar="KIB",
                        help="LVGL heap size in KiB passed as HMI_PREVIEW_LV_MEM_KB (default: 128)")
    args = parser.parse_args()
    if args.mem_kb < 32:
        parser.error("--mem-kb must be at least 32 (KiB)")

    here = Path(__file__).resolve().parent
    repo = here.parents[1]
    build = here / "build"
    ppm_dir = here / "out"
    png_dir = Path(args.out_dir).expanduser().resolve()

    if args.clean:
        shutil.rmtree(build, ignore_errors=True)
        shutil.rmtree(ppm_dir, ignore_errors=True)
    build.mkdir(parents=True, exist_ok=True)
    ppm_dir.mkdir(parents=True, exist_ok=True)
    png_dir.mkdir(parents=True, exist_ok=True)

    cmake = find_cmake()
    generator: list[str] = []
    if shutil.which("ninja"):
        generator = ["-G", "Ninja"]
    run([
        cmake, "-S", str(here), "-B", str(build), *generator,
        "-DCMAKE_BUILD_TYPE=Release",
        f"-DHMI_PREVIEW_LV_MEM_KB={args.mem_kb}",
    ])
    run([cmake, "--build", str(build), "--parallel", str(args.jobs)])
    exe = build / "hmi_ui_preview"
    run([str(exe), "--out-dir", str(ppm_dir)], cwd=repo)

    produced: list[Path] = []
    for ppm in sorted(ppm_dir.glob("*.ppm")):
        png = png_dir / (ppm.stem + ".png")
        with Image.open(ppm) as im:
            rgb = im.convert("RGB")
            if rgb.size != (240, 320):
                raise SystemExit(f"unexpected frame size {rgb.size} in {ppm}")
            # The theme is strictly ink + paper.  Text/rounded-edge antialiasing
            # may be neutral gray, but no pixel may carry chroma (R==G==B).
            colors = rgb.getcolors(maxcolors=rgb.width * rgb.height)
            total = rgb.width * rgb.height
            black = white = gray = colored = 0
            for count, (r, g, b) in colors or []:
                if r != g or g != b:
                    colored += count
                elif r == 0:
                    black += count
                elif r == 255:
                    white += count
                else:
                    gray += count
            if colored:
                raise SystemExit(f"{ppm.name}: {colored} chromatic pixels found (R!=G or G!=B)")
            rgb.save(png, format="PNG", optimize=True)
        produced.append(png)
        print(f"[png] {ppm.stem}: {png}")
        print(f"[mono] {ppm.stem}: pure_bw={(black + white) * 100.0 / total:.2f}% "
              f"(black={black * 100.0 / total:.2f}%, white={white * 100.0 / total:.2f}%) "
              f"neutral_gray={gray * 100.0 / total:.2f}% colored=0")
    if not produced:
        raise SystemExit("no PPM frames were produced")
    print(f"[OK] {len(produced)} PNG previews in {png_dir} (all pixels R==G==B, strictly ink/paper/neutral AA)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
