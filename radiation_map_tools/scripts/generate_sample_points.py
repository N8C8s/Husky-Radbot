#!/usr/bin/env python3

import yaml
import numpy as np
import cv2
import os

MAP_YAML_PATH = "/home/administrator/catkin_ws/maps/MAP.yaml"
OUTPUT_POINTS_PATH = "/home/administrator/catkin_ws/points/testpoints.yaml"
WALL_BUFFER_METERS = 1.0
POINT_SPACING_METERS = 0.6  # Distance between sample points

def load_map(map_yaml_path):
    with open(map_yaml_path, 'r') as f:
        map_metadata = yaml.safe_load(f)

    map_image_path = os.path.join(os.path.dirname(map_yaml_path), map_metadata['image'])
    image = cv2.imread(map_image_path, cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise FileNotFoundError(f"Could not load map image at {map_image_path}")

    return image, map_metadata

def generate_sample_points(occupancy_map, map_info, spacing, wall_buffer):
    resolution = map_info['resolution']
    origin_x, origin_y, _ = map_info['origin']
    height, width = occupancy_map.shape

    # Threshold to identify free space
    _, binary_map = cv2.threshold(occupancy_map, 250, 255, cv2.THRESH_BINARY)

    # Erode to maintain buffer from obstacles
    erosion_pixels = int(wall_buffer / resolution)
    kernel = np.ones((erosion_pixels, erosion_pixels), dtype=np.uint8)
    eroded = cv2.erode(binary_map, kernel)

    # Automatically find the bounding box of free space
    ys, xs = np.where(eroded == 255)
    if len(xs) == 0 or len(ys) == 0:
        print("[WARN] No free space found after erosion.")
        return []

    min_x, max_x = np.min(xs), np.max(xs)
    min_y, max_y = np.min(ys), np.max(ys)

    spacing_px = int(spacing / resolution)
    points = []

    # Regular grid points
    for y in range(min_y, max_y + 1, spacing_px):
        for x in range(min_x, max_x + 1, spacing_px):
            if eroded[y, x] == 255:
                wx = origin_x + x * resolution
                wy = origin_y + (height - y) * resolution
                points.append({'x': float(wx), 'y': float(wy)})

    #  Add extra dense line of points near the far wall (max_x)
    extra_lines = 1  # How many extra columns to add
    extra_spacing_px = spacing_px // 2

    for i in range(extra_lines):
        x = max_x - i * extra_spacing_px
        if x < min_x:
            break
        for y in range(min_y, max_y + 1, spacing_px):
            if eroded[y, x] == 255:
                wx = origin_x + x * resolution
                wy = origin_y + (height - y) * resolution
                points.append({'x': float(wx), 'y': float(wy)})

    return points


def save_points_to_yaml(points, output_path):
    with open(output_path, 'w') as f:
        yaml.dump({'points': points}, f, default_flow_style=True)

if __name__ == '__main__':
    print("[INFO] Loading map...")
    map_img, map_info = load_map(MAP_YAML_PATH)

    print("[INFO] Generating sample points...")
    points = generate_sample_points(map_img, map_info, POINT_SPACING_METERS, WALL_BUFFER_METERS)

    print(f"[INFO] Generated {len(points)} safe points. Saving to YAML...")
    save_points_to_yaml(points, OUTPUT_POINTS_PATH)
    print(f"[INFO] Points saved to: {OUTPUT_POINTS_PATH}")
