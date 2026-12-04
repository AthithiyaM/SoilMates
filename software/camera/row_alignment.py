"""Preview image-space row alignment on the cilantro camera footage."""

import argparse

import cv2
import numpy as np


# Approximate red guides from the annotated screenshot, in raw-frame fractions.
GUIDE_TOP = np.array([0.40, 0.625])
GUIDE_BOTTOM = np.array([0.22, 0.79])
SAMPLE_HEIGHTS = np.linspace(0.22, 0.85, 9)
NEAR = 0.80
FAR = 0.27
DEADBAND = 0.02
WINDOW = "Cilantro row alignment"


def guides(y):
    return GUIDE_TOP + y * (GUIDE_BOTTOM - GUIDE_TOP)


def vegetation_mask(frame):
    blue, green, red = cv2.split(frame.astype(np.int16))
    mask = ((2 * green - red - blue > 16) & (green - red > 3)).astype(np.uint8)
    return cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))


def row_centers(mask):
    height, width = mask.shape
    centers = []
    for y in SAMPLE_HEIGHTS:
        left, right = guides(y)
        reference = (left + right) / 2
        # Look beyond the guides so a shifted row can still be detected.
        radius = (right - left) * 0.72
        start = round((reference - radius) * width)
        end = round((reference + radius) * width)
        strip = mask[round((y - 0.025) * height):round((y + 0.025) * height), start:end]
        density = strip.mean(axis=0).astype(np.float32)
        smooth = cv2.GaussianBlur(density[None, :], (0, 1), (right - left) * width * 0.055)[0]
        active = smooth > max(0.09, 0.25 * float(smooth.max()))
        edges = np.flatnonzero(np.diff(active.astype(np.int8), prepend=0, append=0))
        candidates = [
            (a, b) for a, b in zip(edges[::2], edges[1::2])
            if a > 0 and b < len(smooth) and b - a >= 0.035 * width
        ]
        if candidates:
            a, b = max(candidates, key=lambda region: smooth[slice(*region)].sum())
            centers.append((y, (start + (a + b - 1) / 2) / width))
    return centers


def preview(frame, *, show_labels=True):
    height, width = frame.shape[:2]
    mask = vegetation_mask(frame)
    view = frame.copy()
    pixels = mask.astype(bool)
    view[pixels] = (0.8 * frame[pixels] + 0.2 * np.array([255, 215, 35])).astype(np.uint8)

    for top, bottom in zip(GUIDE_TOP, GUIDE_BOTTOM):
        cv2.line(view, (round(top * width), 0), (round(bottom * width), height - 1),
                 (35, 45, 245), 2, cv2.LINE_AA)

    def point(x, y):
        return round(x * width), round(y * height)

    cv2.line(view, point(GUIDE_TOP.mean(), 0), point(GUIDE_BOTTOM.mean(), 0.998),
             (255, 220, 70), 2, cv2.LINE_AA)
    centers = row_centers(mask)
    status = "Row uncertain"
    if len(centers) >= 5 and centers[-1][0] - centers[0][0] >= 0.44:
        vx, vy, x0, y0 = cv2.fitLine(
            np.array([(x, y) for y, x in centers], dtype=np.float32),
            cv2.DIST_HUBER, 0, 0.001, 0.001,
        ).ravel()
        if abs(vy) > 0.01:
            slope = vx / vy
            near_error = float(x0 + slope * (NEAR - y0) - guides(NEAR).mean())
            far_error = float(x0 + slope * (FAR - y0) - guides(FAR).mean())
            # Require agreement between the fitted row and the strip measurements.
            residuals = [abs(x - (x0 + slope * (y - y0))) for y, x in centers]
            if np.quantile(residuals, 0.75) <= 0.035:
                cv2.line(view, point(x0 + slope * (FAR - y0), FAR),
                         point(x0 + slope * (NEAR - y0), NEAR), (20, 230, 255), 4, cv2.LINE_AA)
                if max(abs(near_error), abs(far_error)) <= DEADBAND:
                    direction = "Centered in image"
                else:
                    direction = "Row is right" if far_error > DEADBAND else "Row is left"
                    if abs(far_error) <= DEADBAND:
                        direction = "Near row is right" if near_error > 0 else "Near row is left"
                status = f"{direction}  |  Near {near_error:+.1%}  Far {far_error:+.1%} of frame width"

    if show_labels:
        cv2.rectangle(view, (0, 0), (width, 76), (24, 27, 23), -1)
        cv2.putText(view, status, (18, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.77,
                    (250, 250, 250), 2, cv2.LINE_AA)
        cv2.putText(view, "Yellow: estimated row   Cyan: guide midpoint   Red: guides",
                    (18, 59), cv2.FONT_HERSHEY_SIMPLEX, 0.59, (235, 235, 235), 1, cv2.LINE_AA)
    return view, status


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("video")
    args = parser.parse_args()
    capture = cv2.VideoCapture(args.video)
    try:
        if not capture.isOpened():
            parser.exit(1, f"Could not open video: {args.video}\n")
        delay = max(1, round(1000 / (capture.get(cv2.CAP_PROP_FPS) or 24)))
        while True:
            ok, frame = capture.read()
            if not ok:
                break
            view, _ = preview(frame)
            cv2.imshow(WINDOW, view)
            key = cv2.waitKey(delay) & 0xFF
            if key in (ord("q"), 27):
                return
    finally:
        capture.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
