"""Find compact, light-colored moving regions in a stationary camera image."""
import math

import cv2
import numpy as np


class PaperMotion:
    def __init__(self):
        self.background = None
        self.at = None
        self.kernel = np.ones((3, 3), np.uint8)

    def candidates(self, image, at):
        rgb = np.asarray(image)
        dt = at - self.at if self.at is not None else 0
        self.at = at
        if not 0 < dt < .25 or self.background is None or self.background.shape != rgb.shape:
            self.background = rgb.astype(np.float32)
            return []
        old = cv2.convertScaleAbs(self.background)
        gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
        old_gray = cv2.cvtColor(old, cv2.COLOR_RGB2GRAY)
        changed = cv2.absdiff(gray, old_gray)
        if np.count_nonzero(changed > 35) > changed.size * .22:
            self.background = rgb.astype(np.float32)
            return []
        cv2.accumulateWeighted(rgb, self.background, 1 - math.exp(-dt / .25))
        hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
        pale = cv2.inRange(hsv, (0, 0, 152), (179, 68, 255))
        brighter = cv2.subtract(gray, old_gray)
        mask = cv2.bitwise_and(pale, cv2.inRange(brighter, 18, 255))
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.kernel)
        _, _, regions, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
        if len(regions) == 1:
            return []
        difference = cv2.absdiff(rgb, old)
        changed_rgb = cv2.cvtColor(difference, cv2.COLOR_RGB2GRAY)
        foreground = cv2.morphologyEx(cv2.inRange(changed_rgb, 30, 255), cv2.MORPH_CLOSE, self.kernel)
        _, labels, objects, _ = cv2.connectedComponentsWithStats(foreground, connectivity=8)
        boxes = []
        for left, top, width, height, area in regions[1:]:
            if (18 <= area <= .015 * gray.size and 4 <= width <= .17 * image.width
                    and 4 <= height <= .22 * image.height and .35 < width / height < 3
                    and area > .32 * width * height):
                roi = np.s_[top:top + height, left:left + width]
                parts = labels[roi][mask[roi] != 0]
                parts = parts[parts != 0]
                if not len(parts):
                    continue
                # A bright patch attached to a much larger moving arm or sleeve is a poor ball candidate.
                _, _, object_w, object_h, object_area = objects[np.bincount(parts).argmax()]
                if object_area > 2.8 * area or object_w > 2.6 * width or object_h > 2.6 * height:
                    continue
                box = [int(left), int(top), int(left + width), int(top + height)]
                boxes.append((area, box))
        return [box for _, box in sorted(boxes, reverse=True)[:12]]
