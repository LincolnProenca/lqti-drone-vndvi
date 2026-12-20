# RGB vNDVI Vegetation Index Pipeline

## Overview
Low-cost aerial vegetation vigor mapping using standard **RGB camera imagery** instead of expensive multispectral sensors. Implements **vNDVI** (Costa et al., 2020) and benchmarks it side-by-side against **NDVI<sub>Arai</sub>** (Arai et al., 2016) on real vineyard photos from **Fazenda IP Fittipaldi (Petrolina, PE)** and field-test frames from **COPPE/UFRJ**.

## Architecture
- `compute_vndvi.py` — Clean, standalone Python CLI script (NumPy, Pillow, Matplotlib) refactored from `vNDVI.ipynb`.
- `requirements.txt` — Minimal Python dependencies.
- `outputs/` — Generated comparative maps (`img1.png`–`img5.png`, `vNDVI1.png`–`vNDVI5.png`, `NDVIARAI1.png`–`NDVIARAI5.png`).
- `data/sample_images/` & `data/raw_videos/` — Local source frames and multi-GB DJI `.MP4` flight videos (gitignored).
- `vNDVI.ipynb` — Original Google Colab notebook (gitignored due to 12.5 MB embedded base64 outputs).

## Results
Across vineyard rows, bare dirt roads, and grass field-test scenes, **vNDVI** consistently outperforms **NDVI<sub>Arai</sub>** in distinguishing shaded bare soil from active canopy. Costa et al. (2020) report a **6.89% MAPE** for vNDVI relative to multispectral NDVI.

## Technical Challenges
- The power-law vNDVI formula (`R^-0.1294 * G^0.3389 * B^-0.3118`) is unbounded above 1 and blows up on zero-valued dark pixels (`R=0` or `B=0`). Solved via `[eps, 1.0]` clamping and clipping the output to `[0, 1]`.
- Matching discrete colormaps to agronomic conventions (`Souza` scale for vNDVI vs. standard red-yellow-green scale for NDVI<sub>Arai</sub>) for fair visual comparison.

## What I'd do differently
- Add batch directory processing, automated ROI statistics export (CSV/JSON), and optional white-balance / exposure normalization.
- Strip embedded outputs before tracking `.ipynb` notebooks in Git.
- Benchmark against ground-truth multispectral NDVI captures from the same vineyard plot.

## How to run
```bash
pip install -r requirements.txt
python compute_vndvi.py path/to/image.png -o outputs --individual
```
