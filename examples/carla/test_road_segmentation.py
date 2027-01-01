import unittest

import numpy as np

from road_segmentation import prepare, restore


class RoadSegmentationTransforms(unittest.TestCase):
    def test_landscape_letterbox_and_inverse_mask(self):
        image = np.zeros((360, 640, 3), np.uint8)
        blob, box = prepare(image)
        self.assertEqual(blob.shape, (1, 3, 640, 640))
        self.assertEqual(blob.dtype, np.float32)
        self.assertEqual(box, (0, 140, 640, 360))
        logits = np.zeros((1, 2, 640, 640), np.float32)
        logits[0, 1, :140, :] = 1
        logits[0, 1, 200:220, 40:80] = 1
        mask = restore(logits, box, image.shape)
        self.assertEqual(mask.shape, image.shape[:2])
        self.assertEqual(np.count_nonzero(mask), 800)
        self.assertEqual(mask[60, 40], 255)

    def test_rejects_invalid_input_and_output(self):
        with self.assertRaises(ValueError):
            prepare(np.zeros((10, 10), np.uint8))
        with self.assertRaises(ValueError):
            restore(np.zeros((1, 1, 640, 640)), (0, 0, 640, 640), (640, 640, 3))
