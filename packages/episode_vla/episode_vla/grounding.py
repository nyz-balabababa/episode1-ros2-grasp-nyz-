"""Image-only target prompts for the Episode1 two-color task.

The explicit object-location cue follows MOO (https://robot-moo.github.io/).
The cue here is an outline in the existing front RGB input.
"""
import numpy as np
from .spatial_experiment import PROMPTS

FRONT_TARGET_BOX = "front_color_box_v1"
COLORS_BY_PROMPT = {prompt.casefold(): name for name, prompt in PROMPTS.items()}


def color_pixels(image, color):
    """RGB thresholds shared with the calibrated point-cloud experiment."""
    r, g, b = image.astype(np.int16).transpose(2, 0, 1)
    if color == "red":
        return (r > 65) & (r - g > 35) & (r - b > 28)
    if color == "blue":
        return (b > 65) & (b - r > 35) & (b - g > 26)
    raise ValueError(f"Unsupported target color: {color}")


def target_box(image, prompt):
    """Return the dominant component in pixel coordinates, if visible."""
    import cv2
    color = COLORS_BY_PROMPT.get(prompt.strip().casefold())
    if color is None:
        return None
    n, _, stats, _ = cv2.connectedComponentsWithStats(color_pixels(image, color).astype(np.uint8), connectivity=8)
    if n <= 1:
        return None
    # Same fractional minimum area as the 640x480 RGB-D detector.
    x, y, width, height, area = map(int, stats[1 + np.argmax(stats[1:, cv2.CC_STAT_AREA])])
    min_area = max(6, round(35 * image.shape[0] * image.shape[1] / (640 * 480)))
    if area < min_area:
        return None
    return x, y, width, height


def mark_target(image, prompt):
    """Draw a thin outline around the target, preserving the RGB geometry."""
    import cv2
    box = target_box(image, prompt)
    if box is None:
        return image
    x, y, w, h = box
    marked = image.copy()
    cv2.rectangle(marked, (x - 3, y - 3), (x + w + 2, y + h + 2), (0, 255, 0), thickness=2)
    return marked
