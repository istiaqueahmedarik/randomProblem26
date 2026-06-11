#!/usr/bin/env python3
"""Generate a 513x513 Mars-like heightmap with hills, ridges, and craters."""
import numpy as np
from PIL import Image
import os

def perlin_octaves(shape, octaves=6, persistence=0.5, seed=42):
    """Simple value-noise octave generator (no external perlin lib needed)."""
    rng = np.random.RandomState(seed)
    result = np.zeros(shape, dtype=np.float64)
    amplitude = 1.0
    for o in range(octaves):
        freq = 2 ** o
        # Generate random grid at this frequency
        grid_h = freq + 1
        grid_w = freq + 1
        grid = rng.rand(grid_h, grid_w)
        # Upsample to full resolution with bicubic-like interpolation
        from scipy.ndimage import zoom
        zoomed = zoom(grid, (shape[0] / grid_h, shape[1] / grid_w), order=3)
        # Crop to exact shape
        zoomed = zoomed[:shape[0], :shape[1]]
        result += zoomed * amplitude
        amplitude *= persistence
    # Normalise to [0, 1]
    result = (result - result.min()) / (result.max() - result.min())
    return result

def add_craters(heightmap, n_craters=25, seed=123):
    """Stamp bowl-shaped craters onto the heightmap."""
    rng = np.random.RandomState(seed)
    h, w = heightmap.shape
    for _ in range(n_craters):
        cx = rng.randint(40, w - 40)
        cy = rng.randint(40, h - 40)
        radius = rng.randint(8, 35)
        depth = rng.uniform(0.04, 0.15)
        rim_height = depth * 0.3
        y, x = np.ogrid[:h, :w]
        dist = np.sqrt((x - cx)**2 + (y - cy)**2)
        mask = dist < radius
        # Bowl shape inside crater
        bowl = depth * (1.0 - (dist / radius)**2)
        bowl = np.clip(bowl, 0, None)
        heightmap[mask] -= bowl[mask]
        # Raised rim
        rim_mask = (dist >= radius) & (dist < radius * 1.4)
        rim = rim_height * (1.0 - (dist - radius) / (radius * 0.4))
        rim = np.clip(rim, 0, None)
        heightmap[rim_mask] += rim[rim_mask]
    return heightmap

def main():
    size = 513
    print("Generating base terrain noise...")
    hmap = perlin_octaves((size, size), octaves=7, persistence=0.55, seed=42)

    # Add more dramatic hills by blending a low-freq layer
    hills = perlin_octaves((size, size), octaves=3, persistence=0.6, seed=99)
    hmap = 0.6 * hmap + 0.4 * hills

    print("Stamping craters...")
    hmap = add_craters(hmap, n_craters=30, seed=77)

    # Re-normalise
    hmap = (hmap - hmap.min()) / (hmap.max() - hmap.min())

    # Convert to 16-bit for better vertical precision
    img = (hmap * 65535).astype(np.uint16)

    out_dir = os.path.join(os.path.dirname(__file__), '..', 'meshes')
    os.makedirs(out_dir, exist_ok=True)
    out_path = os.path.join(out_dir, 'mars_heightmap.png')
    Image.fromarray(img, mode='I;16').save(out_path)
    print(f"Saved heightmap to {out_path}  ({size}x{size}, 16-bit)")

    # Generate dummy diffuse texture
    diffuse = np.zeros((256, 256, 3), dtype=np.uint8)
    diffuse[:, :, 0] = 180  # R
    diffuse[:, :, 1] = 90   # G
    diffuse[:, :, 2] = 40   # B
    diff_path = os.path.join(out_dir, 'mars_diffuse.png')
    Image.fromarray(diffuse).save(diff_path)
    
    # Generate dummy normal map
    normal = np.zeros((256, 256, 3), dtype=np.uint8)
    normal[:, :, 0] = 127
    normal[:, :, 1] = 127
    normal[:, :, 2] = 255
    norm_path = os.path.join(out_dir, 'mars_normal.png')
    Image.fromarray(normal).save(norm_path)
    print("Saved texture maps")


if __name__ == '__main__':
    main()
