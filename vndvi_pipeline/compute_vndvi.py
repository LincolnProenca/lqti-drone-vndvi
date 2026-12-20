"""Compute and compare visible vegetation indices (vNDVI and NDVI Arai) from RGB UAV imagery.

References:
    - Costa et al. (2020), "A new visible band index (vNDVI) for estimating
      NDVI values on RGB images utilizing genetic algorithms",
      Computers and Electronics in Agriculture.
    - Arai et al. (2016), "Method for NIR reflectance estimation with
      visible camera data".
"""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import Tuple

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import BoundaryNorm, ListedColormap
from matplotlib.gridspec import GridSpec
from PIL import Image


EPS = 1e-6


def load_rgb_normalized(image_path: Path) -> Tuple[np.ndarray, Image.Image]:
    """Load an image as RGB and normalize channel intensities to [0, 1]."""
    image = Image.open(image_path).convert("RGB")
    rgb = np.asarray(image, dtype=np.float64) / 255.0
    return rgb, image


def compute_vndvi(rgb: np.ndarray, eps: float = EPS) -> np.ndarray:
    """Compute Costa et al. (2020) visible NDVI (vNDVI) safely.

    Formula:
        vNDVI = 0.5268 * R^(-0.1294) * G^(0.3389) * B^(-0.3118)

    Values above 1.0 are clipped to 1.0 as recommended in Costa et al. (2020).
    Zero-valued pixels are clamped with ``eps`` to avoid division-by-zero NaNs.
    """
    r = np.clip(rgb[:, :, 0], eps, 1.0)
    g = np.clip(rgb[:, :, 1], eps, 1.0)
    b = np.clip(rgb[:, :, 2], eps, 1.0)

    vndvi = 0.5268 * (r ** -0.1294) * (g ** 0.3389) * (b ** -0.3118)
    return np.clip(vndvi, 0.0, 1.0)


def compute_ndvi_arai(rgb: np.ndarray, eps: float = EPS) -> np.ndarray:
    """Compute Arai et al. (2016) RGB-based NDVI approximation (NDVI_Arai).

    Formulas:
        NIR_est   = (360.6 - G) / 1.1941
        NDVI_Arai = (NIR_est - R) / (NIR_est + R)

    The output is min-max normalized to [0, 1] for visual comparison.
    """
    r = rgb[:, :, 0]
    g = rgb[:, :, 1]

    nir_est = (360.6 - g) / 1.1941
    denom = nir_est + r
    ndvi_arai = np.where(np.abs(denom) > eps, (nir_est - r) / denom, np.nan)

    vmin = np.nanmin(ndvi_arai)
    vmax = np.nanmax(ndvi_arai)
    if np.isfinite(vmin) and np.isfinite(vmax) and vmax > vmin:
        ndvi_arai = (ndvi_arai - vmin) / (vmax - vmin)
    return ndvi_arai


def build_colormaps() -> Tuple[ListedColormap, BoundaryNorm, list[float], ListedColormap, BoundaryNorm, list[float]]:
    """Create discrete colormaps matching Souza (vNDVI) and standard NDVI conventions."""
    cmap_vndvi = ListedColormap(
        ["#ffffff", "#ff0000", "#fdab62", "#feffbd", "#aad663", "#1a9837", "#026400"]
    )
    bounds_vndvi = [0.0, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0]
    norm_vndvi = BoundaryNorm(bounds_vndvi, cmap_vndvi.N)

    cmap_arai = ListedColormap(
        [
            "#000000", "#A50026", "#D73027", "#F46D43", "#FDAE61",
            "#FEE08B", "#FFFFBF", "#D9EF8B", "#A6D96A", "#66BD63",
            "#1A9850", "#006837",
        ]
    )
    bounds_arai = [-1.0, -0.2, 0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0]
    norm_arai = BoundaryNorm(bounds_arai, cmap_arai.N)

    return cmap_vndvi, norm_vndvi, bounds_vndvi, cmap_arai, norm_arai, bounds_arai


def save_outputs(
    image: Image.Image,
    vndvi: np.ndarray,
    ndvi_arai: np.ndarray,
    output_dir: Path,
    stem: str,
    save_individual: bool = False,
    show: bool = False,
) -> None:
    """Save side-by-side comparison figure (and optional individual maps)."""
    output_dir.mkdir(parents=True, exist_ok=True)
    cmap_vndvi, norm_vndvi, bounds_vndvi, cmap_arai, norm_arai, bounds_arai = build_colormaps()

    fig = plt.figure(figsize=(18, 6))
    grid = GridSpec(1, 3, figure=fig, wspace=0.12)

    ax1 = fig.add_subplot(grid[0, 0])
    ax1.set_title("Original RGB")
    ax1.imshow(image, aspect="equal")
    ax1.axis("off")

    ax2 = fig.add_subplot(grid[0, 1])
    ax2.set_title("vNDVI (Costa et al., 2020)")
    im1 = ax2.imshow(vndvi, cmap=cmap_vndvi, norm=norm_vndvi, aspect="equal")
    ax2.axis("off")
    cbar1 = fig.colorbar(im1, ax=ax2, ticks=bounds_vndvi, fraction=0.046, pad=0.04, shrink=0.7)
    cbar1.ax.tick_params(labelsize=8)

    ax3 = fig.add_subplot(grid[0, 2])
    ax3.set_title("NDVI Arai (Arai et al., 2016)")
    im2 = ax3.imshow(ndvi_arai, cmap=cmap_arai, norm=norm_arai, aspect="equal")
    ax3.axis("off")
    cbar2 = fig.colorbar(im2, ax=ax3, ticks=bounds_arai, fraction=0.046, pad=0.04, shrink=0.7)
    cbar2.ax.tick_params(labelsize=8)

    comparison_path = output_dir / f"{stem}_comparison.png"
    fig.savefig(comparison_path, dpi=200, bbox_inches="tight")
    print(f"Saved: {comparison_path}")

    if save_individual:
        fig_v = plt.figure(figsize=(8, 6))
        plt.title("vNDVI")
        plt.imshow(vndvi, cmap=cmap_vndvi, norm=norm_vndvi)
        plt.colorbar(ticks=bounds_vndvi, fraction=0.046, pad=0.04, shrink=0.8)
        plt.axis("off")
        v_path = output_dir / f"{stem}_vndvi.png"
        fig_v.savefig(v_path, dpi=200, bbox_inches="tight")
        plt.close(fig_v)
        print(f"Saved: {v_path}")

        fig_a = plt.figure(figsize=(8, 6))
        plt.title("NDVI Arai")
        plt.imshow(ndvi_arai, cmap=cmap_arai, norm=norm_arai)
        plt.colorbar(ticks=bounds_arai, fraction=0.046, pad=0.04, shrink=0.8)
        plt.axis("off")
        a_path = output_dir / f"{stem}_ndvi_arai.png"
        fig_a.savefig(a_path, dpi=200, bbox_inches="tight")
        plt.close(fig_a)
        print(f"Saved: {a_path}")

    if show:
        plt.show()
    plt.close(fig)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Compute vNDVI and NDVI_Arai maps from an RGB UAV image."
    )
    parser.add_argument("image", type=Path, help="Path to input RGB image (PNG/JPG).")
    parser.add_argument(
        "-o",
        "--output-dir",
        type=Path,
        default=Path("outputs"),
        help="Directory where generated maps will be saved (default: outputs).",
    )
    parser.add_argument(
        "--individual",
        action="store_true",
        help="Also save standalone vNDVI and NDVI_Arai images.",
    )
    parser.add_argument(
        "--show",
        action="store_true",
        help="Display figures interactively.",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    if not args.image.exists():
        raise FileNotFoundError(f"Input image not found: {args.image}")

    rgb, image = load_rgb_normalized(args.image)
    vndvi = compute_vndvi(rgb)
    ndvi_arai = compute_ndvi_arai(rgb)

    print(
        f"[{args.image.name}] vNDVI mean={np.nanmean(vndvi):.3f}, "
        f"std={np.nanstd(vndvi):.3f}, min={np.nanmin(vndvi):.3f}, max={np.nanmax(vndvi):.3f}"
    )
    print(
        f"[{args.image.name}] NDVI_Arai (norm) mean={np.nanmean(ndvi_arai):.3f}, "
        f"std={np.nanstd(ndvi_arai):.3f}"
    )

    save_outputs(
        image=image,
        vndvi=vndvi,
        ndvi_arai=ndvi_arai,
        output_dir=args.output_dir,
        stem=args.image.stem,
        save_individual=args.individual,
        show=args.show,
    )


if __name__ == "__main__":
    main()
