"""Compare the same pushing force under different surface friction values."""

from __future__ import annotations

import argparse
import platform
from pathlib import Path

import mujoco

PROJECT_ROOT = Path(__file__).resolve().parents[1]

from touch_before_failure.w1_simulation import run_sliding_block, write_csv, write_json


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=PROJECT_ROOT / "artifacts" / "w01")
    parser.add_argument("--frictions", type=float, nargs="+", default=[0.2, 0.4, 0.8, 1.2])
    args = parser.parse_args()
    output_dir = args.output_dir.resolve()

    results = []
    model_for_metadata = None
    for friction in args.frictions:
        rows, model, _ = run_sliding_block(friction=friction)
        if model_for_metadata is None:
            model_for_metadata = model
        name = f"friction_{friction:g}.csv"
        write_csv(output_dir / name, rows)
        results.append({"friction": friction, "final_x_m": rows[-1]["x_m"], "file": name})

    write_json(
        output_dir / "friction_sweep.json",
        {
            "python_version": platform.python_version(),
            "mujoco_version": mujoco.__version__,
            "block_mass_kg": float(
                model_for_metadata.body_mass[model_for_metadata.body("block").id]
            ),
            "push_force_n": 1.2,
            "push_start_s": 0.2,
            "duration_s": 1.2,
            "timestep_s": float(model_for_metadata.opt.timestep),
            "results": results,
        },
    )
    for result in results:
        print(f"mu={result['friction']:g}: final x={result['final_x_m']:.4f} m")

    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        for result in results:
            rows, _, _ = run_sliding_block(friction=result["friction"])
            plt.plot(
                [row["time_s"] for row in rows],
                [row["x_m"] for row in rows],
                label=f"μ={result['friction']:g}",
            )
        plt.xlabel("Time (s)")
        plt.ylabel("Block x position (m)")
        plt.title("Week 1: effect of friction on sliding")
        plt.legend()
        plt.tight_layout()
        plt.savefig(output_dir / "friction_comparison.png", dpi=160)
        plt.close()
    except ImportError:
        print("matplotlib not installed; skipped plot")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
